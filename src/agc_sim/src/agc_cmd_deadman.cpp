// agc_cmd_deadman —— GZ 侧末端失效停车守门人（ADR-0010）。
// ADR-0020 的 #execution-port：唯一 ROS 命令者是地面执行中继 ground_drive_relay；本插件**不是** ROS 命令者。

#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

#include <gz/msgs/twist.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include "agc_sim/cmd_deadman_core.hpp"

namespace agc_sim
{
/// \brief 意图→执行 守门人：fresh 转发，stale 归零（全程在仿真时钟域判定）。
class CmdDeadman
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public: void Configure(
      const gz::sim::Entity &/*_entity*/,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &/*_ecm*/,
      gz::sim::EventManager &/*_eventMgr*/) override
  {
    std::string inTopic = "/agc/sim/cmd_intent";
    std::string outTopic = "/model/agc_car/cmd_vel";
    double timeoutS = 0.3;
    double cmdDelayS = 0.0;
    if (_sdf)
    {
      if (_sdf->HasElement("in_topic")) {inTopic = _sdf->Get<std::string>("in_topic");}
      if (_sdf->HasElement("out_topic")) {outTopic = _sdf->Get<std::string>("out_topic");}
      if (_sdf->HasElement("timeout")) {timeoutS = _sdf->Get<double>("timeout");}
      if (_sdf->HasElement("cmd_delay_s")) {cmdDelayS = _sdf->Get<double>("cmd_delay_s");}
    }
    const auto timeoutDur = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(timeoutS));
    const auto delayDur = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(cmdDelayS > 0.0 ? cmdDelayS : 0.0));
    {
      std::lock_guard<std::mutex> lk(this->mtx);
      this->core.setTimeout(timeoutDur);
      this->core.setDelay(delayDur);
    }

    this->pub = this->node.Advertise<gz::msgs::Twist>(outTopic);
    if (!this->node.Subscribe(inTopic, &CmdDeadman::OnIntent, this))
    {
      std::cerr << "[agc_cmd_deadman] 订阅意图话题失败：" << inTopic << std::endl;
    }
    std::cout << "[agc_cmd_deadman] intent='" << inTopic << "' -> cmd_vel='" << outTopic
              << "', timeout=" << timeoutS << " s, cmd_delay=" << (cmdDelayS > 0.0 ? cmdDelayS : 0.0)
              << " s (sim_time)" << std::endl;
  }

  public: void PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &/*_ecm*/) override
  {
    DeadmanStepResult<gz::msgs::Twist> result;
    {
      std::lock_guard<std::mutex> lk(this->mtx);
      result = this->core.step(
        std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime), _info.paused);
    }
    if (!result.should_publish) {return;}
    if (this->wasForwarding && result.expired) {
      // Record the first real zero on the execution topic, with the same sim clock used to stop.
      const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(_info.simTime);
      auto * header = result.cmd.mutable_header();
      header->mutable_stamp()->set_sec(stamp.count() / 1000000000LL);
      header->mutable_stamp()->set_nsec(stamp.count() % 1000000000LL);
      auto * evidence = header->add_data();
      evidence->set_key("deadman_intent_age_ns");
      evidence->add_value(std::to_string(result.intent_age.count()));
    }
    this->wasForwarding = result.forwarded;
    this->pub.Publish(result.cmd);
  }

  private: void OnIntent(const gz::msgs::Twist &_msg)
  {
    // 只缓存意图并置位标志，不读墙钟；由 PreUpdate 在同一仿真时钟域统一盖时间戳。
    std::lock_guard<std::mutex> lk(this->mtx);
    this->core.onIntent(_msg);
  }

  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher pub;
  private: std::mutex mtx;
  private: bool wasForwarding{false};
  private: CmdDeadmanCore<gz::msgs::Twist> core;
};
}  // namespace agc_sim

GZ_ADD_PLUGIN(agc_sim::CmdDeadman,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(agc_sim::CmdDeadman, "agc_sim::CmdDeadman", "agc_cmd_deadman")
