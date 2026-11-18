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

namespace agc_sim
{
/// \brief 意图→执行 守门人：fresh 转发，stale 归零。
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
    if (_sdf)
    {
      if (_sdf->HasElement("in_topic")) {inTopic = _sdf->Get<std::string>("in_topic");}
      if (_sdf->HasElement("out_topic")) {outTopic = _sdf->Get<std::string>("out_topic");}
      if (_sdf->HasElement("timeout")) {timeoutS = _sdf->Get<double>("timeout");}
    }
    this->timeout = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(timeoutS));
    this->lastRx = std::chrono::steady_clock::now();

    this->pub = this->node.Advertise<gz::msgs::Twist>(outTopic);
    if (!this->node.Subscribe(inTopic, &CmdDeadman::OnIntent, this))
    {
      std::cerr << "[agc_cmd_deadman] 订阅意图话题失败：" << inTopic << std::endl;
    }
    std::cout << "[agc_cmd_deadman] intent='" << inTopic << "' -> cmd_vel='" << outTopic
              << "', timeout=" << timeoutS << " s" << std::endl;
  }

  public: void PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &/*_ecm*/) override
  {
    if (_info.paused) {return;}   // 暂停时不推进看门狗、不发命令
    gz::msgs::Twist out;          // 默认零速（linear/angular 全 0）
    {
      std::lock_guard<std::mutex> lk(this->mtx);
      const auto now = std::chrono::steady_clock::now();
      if (this->have && (now - this->lastRx) < this->timeout)
      {
        out = this->last;         // 只转发 ROS 已下达的值
      }
      // 否则：零速（out 保持默认）
    }
    this->pub.Publish(out);
  }

  private: void OnIntent(const gz::msgs::Twist &_msg)
  {
    std::lock_guard<std::mutex> lk(this->mtx);
    this->last = _msg;
    this->have = true;
    this->lastRx = std::chrono::steady_clock::now();
  }

  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher pub;
  private: gz::msgs::Twist last;
  private: bool have{false};
  private: std::mutex mtx;
  private: std::chrono::steady_clock::time_point lastRx;
  private: std::chrono::steady_clock::duration timeout;
};
}  // namespace agc_sim

GZ_ADD_PLUGIN(agc_sim::CmdDeadman,
              gz::sim::System,
              gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(agc_sim::CmdDeadman, "agc_sim::CmdDeadman", "agc_cmd_deadman")
