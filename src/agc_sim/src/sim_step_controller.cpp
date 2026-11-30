// sim_step_controller —— 同步步进仿真控制器（ROS 2 Service + gz-transport 直连）。
//
// 职责：
// - 暴露 /agc/sim/step（agc_msgs/srv/SimStep），支持 MODE_STEP / MODE_PAUSE / MODE_UNPAUSE；
// - 通过 gz-transport13 直调 /world/<world>/control（WorldControl），避免 ros_gz_bridge 服务桥接限制；
// - 直订 gz /world/<world>/clock 与 ROS 感知/安全输出，基于纯核 StepControllerCore 等待本拍时钟与
//   下游输出就绪（带墙钟安全超时，不把超时伪装为成功）。

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/transport/Node.hh>

#include <agc_control/qos_profiles.hpp>
#include <agc_msgs/msg/ground_navigation_map.hpp>
#include <agc_msgs/srv/sim_step.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/int32.hpp>

#include "agc_sim/step_controller_core.hpp"

namespace agc_sim
{

namespace
{

std::int64_t stampToNs(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL +
         static_cast<std::int64_t>(stamp.nanosec);
}

builtin_interfaces::msg::Time nsToStamp(std::int64_t ns)
{
  builtin_interfaces::msg::Time out;
  if (ns <= 0) {
    out.sec = 0;
    out.nanosec = 0;
    return out;
  }
  out.sec = static_cast<std::int32_t>(ns / 1'000'000'000LL);
  out.nanosec = static_cast<std::uint32_t>(ns % 1'000'000'000LL);
  return out;
}

}  // namespace

class SimStepControllerNode : public rclcpp::Node
{
public:
  SimStepControllerNode()
  : rclcpp::Node("sim_step_controller"),
    qos_monitor_(get_logger())
  {
    world_name_ = declare_parameter<std::string>("world_name", "agc_world");
    step_service_ = declare_parameter<std::string>("step_service", "/agc/sim/step");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/agc/ground/odom");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/agc/ground/scan");
    safety_cmd_topic_ = declare_parameter<std::string>("safety_cmd_topic", "/agc/ground/cmd_vel");
    gz_request_timeout_ms_ = static_cast<unsigned int>(
      std::max<int>(100, declare_parameter<int>("gz_request_timeout_ms", 2000)));

    StepControllerConfig cfg;
    cfg.physics_dt_s = declare_parameter<double>("physics_dt_s", 0.004);
    cfg.default_step_dt_s = declare_parameter<double>("default_step_dt_s", 0.1);
    cfg.clock_epsilon_s = declare_parameter<double>("clock_epsilon_s", 1e-4);
    cfg.default_wait_timeout_s = declare_parameter<double>("default_wait_timeout_s", 15.0);
    cfg.require_odom = declare_parameter<bool>("require_odom", true);
    cfg.require_scan = declare_parameter<bool>("require_scan", true);
    cfg.require_safety = declare_parameter<bool>("require_safety", true);
    cfg.require_map = declare_parameter<bool>("require_map", false);
    cfg.map_max_lag_s = declare_parameter<double>("map_max_lag_s", 0.55);
    if (!std::isfinite(cfg.map_max_lag_s) || cfg.map_max_lag_s <= 0.0 ||
      cfg.map_max_lag_s > std::numeric_limits<std::int32_t>::max())
    {
      throw std::invalid_argument("map_max_lag_s must be finite, positive and in range");
    }
    cfg.odom_max_lag_s = declare_parameter<double>("odom_max_lag_s", 0.05);
    cfg.scan_max_lag_s = declare_parameter<double>("scan_max_lag_s", 0.05);
    cfg.safety_max_lag_s = declare_parameter<double>("safety_max_lag_s", 0.075);
    core_ = StepControllerCore(cfg);

    gz_control_srv_ = "/world/" + world_name_ + "/control";
    gz_clock_topic_ = "/world/" + world_name_ + "/clock";

    if (!gz_node_.Subscribe(gz_clock_topic_, &SimStepControllerNode::onGzClock, this)) {
      RCLCPP_ERROR(get_logger(), "Failed to subscribe to gz clock topic '%s'", gz_clock_topic_.c_str());
    }

    srv_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sub_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    rclcpp::SubscriptionOptions sub_base;
    sub_base.callback_group = sub_cb_group_;

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, agc_control::sensorStreamQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          core_.onOdom(stampToNs(msg->header.stamp));
        }
        cv_.notify_all();
      },
      qos_monitor_.subOptions(odom_topic_, sub_base));

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, agc_control::sensorStreamQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          core_.onScan(stampToNs(msg->header.stamp));
        }
        cv_.notify_all();
      },
      qos_monitor_.subOptions(scan_topic_, sub_base));

    safety_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      safety_cmd_topic_, agc_control::controlCmdQoS(),
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        {
          std::lock_guard<std::mutex> lk(mtx_);
          core_.onSafety(stampToNs(msg->header.stamp));
        }
        cv_.notify_all();
      },
      qos_monitor_.subOptions(safety_cmd_topic_, sub_base));

    if (cfg.require_map) {
      using Navigation = agc_msgs::msg::GroundNavigationMap;
      const auto map_topic = declare_parameter<std::string>("map_topic", "/agc/map/navigation");
      const auto epoch_topic = declare_parameter<std::string>(
        "reset_epoch_topic", "/agc/scenario/reset_epoch");
      // Preserve order within the latched map stream, particularly valid -> invalid.
      map_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions map_opts;
      map_opts.callback_group = map_cb_group_;
      map_sub_ = create_subscription<Navigation>(
        map_topic, agc_control::stateLatchedQoS(),
        [this](Navigation::ConstSharedPtr msg) {
          const auto & header = msg->risk.map.header;
          const auto & stamp = header.stamp;
          const bool stamp_ok = stamp.sec >= 0 && stamp.nanosec < 1'000'000'000u;
          const bool valid = msg->schema_version == Navigation::VERSION && msg->valid &&
            header.frame_id == "agc_world" && msg->sources.header == header && stamp_ok;
          {
            std::lock_guard<std::mutex> lk(mtx_);
            core_.onNavigationMap(msg->epoch_id, stamp_ok ? stampToNs(stamp) : -1, valid);
          }
          cv_.notify_all();
        }, qos_monitor_.subOptions(map_topic, map_opts));
      epoch_sub_ = create_subscription<std_msgs::msg::Int32>(
        epoch_topic, agc_control::stateLatchedQoS(),
        [this](std_msgs::msg::Int32::ConstSharedPtr msg) {
          {
            std::lock_guard<std::mutex> lk(mtx_);
            core_.onResetEpoch(msg->data);
          }
          cv_.notify_all();
        }, qos_monitor_.subOptions(epoch_topic, map_opts));
    }

    step_srv_ = create_service<agc_msgs::srv::SimStep>(
      step_service_,
      std::bind(
        &SimStepControllerNode::handleStep, this,
        std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(),
      srv_cb_group_);

    const auto default_plan = computeStepPlan(0, cfg.default_step_dt_s, cfg.physics_dt_s);
    RCLCPP_INFO(
      get_logger(),
      "sim_step_controller ready: service='%s' gz_control='%s' physics_dt=%.4fs "
      "default_steps=%u (dt=%.4fs exact=%d) pipeline=[odom:%d scan:%d safety:%d map:%d]",
      step_service_.c_str(), gz_control_srv_.c_str(), cfg.physics_dt_s,
      default_plan.multi_step, static_cast<double>(default_plan.step_dt_ns) * 1e-9,
      static_cast<int>(default_plan.exact_multiple),
      static_cast<int>(cfg.require_odom), static_cast<int>(cfg.require_scan),
      static_cast<int>(cfg.require_safety), static_cast<int>(cfg.require_map));
  }

  ~SimStepControllerNode() override
  {
    shutting_down_.store(true, std::memory_order_release);
    cv_.notify_all();
    qos_monitor_.stop();
  }

private:
  void onGzClock(const gz::msgs::Clock & msg)
  {
    const std::int64_t sim_ns =
      static_cast<std::int64_t>(msg.sim().sec()) * 1'000'000'000LL +
      static_cast<std::int64_t>(msg.sim().nsec());
    bool rollback = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      rollback = core_.onClock(sim_ns);
    }
    if (rollback) {
      RCLCPP_WARN(
        get_logger(), "Detected gz sim clock rollback to %.4f s; cleared barrier cache",
        static_cast<double>(sim_ns) * 1e-9);
    }
    cv_.notify_all();
  }

  bool sendWorldControl(bool pause, std::uint32_t multi_step, std::string & err)
  {
    gz::msgs::WorldControl req;
    req.set_pause(pause);
    if (multi_step > 0) {
      req.set_multi_step(multi_step);
    }
    gz::msgs::Boolean rep;
    bool result = false;
    const bool executed = gz_node_.Request(
      gz_control_srv_, req, gz_request_timeout_ms_, rep, result);
    if (!executed) {
      err = "gz WorldControl request timed out (" + gz_control_srv_ + ")";
      return false;
    }
    if (!result || !rep.data()) {
      err = "gz WorldControl rejected request (" + gz_control_srv_ + ")";
      return false;
    }
    return true;
  }

  void handleStep(
    const std::shared_ptr<agc_msgs::srv::SimStep::Request> req,
    std::shared_ptr<agc_msgs::srv::SimStep::Response> res)
  {
    // wall_clock_ok: 步进服务墙钟安全超时与耗时测量
    const auto wall_start = std::chrono::steady_clock::now();
    const auto deadline_after = [&wall_start](double timeout_s) {
        // wall_clock_ok: wall deadline for service liveness; never advances sim time
        return wall_start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(timeout_s));
      };
    auto finish_wall_ms = [&wall_start]() {
      // wall_clock_ok: 步进服务耗时测量
      const auto now = std::chrono::steady_clock::now();
      return std::chrono::duration<double, std::milli>(now - wall_start).count();
    };

    res->success = false;
    res->steps_executed = 0;
    res->clock_reached = false;
    res->odom_ready = false;
    res->scan_ready = false;
    res->safety_ready = false;
    res->map_ready = false;

    if (req->mode == agc_msgs::srv::SimStep::Request::MODE_PAUSE ||
      req->mode == agc_msgs::srv::SimStep::Request::MODE_UNPAUSE)
    {
      const bool pause = (req->mode == agc_msgs::srv::SimStep::Request::MODE_PAUSE);
      if (pause && req->wait_for_pipeline && core_.config().require_map) {
        std::unique_lock<std::mutex> lk(mtx_);
        cv_.wait_until(lk, deadline_after(core_.resolveTimeoutS(req->wait_timeout_s)), [&]() {
          return core_.mapReadyToPause() || core_.isPaused() ||
                 shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok();
        });
        if (!core_.mapReadyToPause()) {
          res->message = core_.isPaused() ? "map_not_ready_already_paused" :
            "step_map_warmup_timeout";
          res->sim_time = nsToStamp(core_.currentSimNs());
          res->clock_reached = core_.hasClock();
          res->wall_elapsed_ms = finish_wall_ms();
          return;
        }
      }
      std::string err;
      const bool ok = sendWorldControl(pause, 0, err);
      std::lock_guard<std::mutex> lk(mtx_);
      if (ok) {
        core_.setPaused(pause);
      }
      res->success = ok;
      res->message = ok ? (pause ? "paused" : "unpaused") : err;
      res->sim_time = nsToStamp(core_.currentSimNs());
      res->clock_reached = core_.hasClock();
      res->wall_elapsed_ms = finish_wall_ms();
      return;
    }

    if (req->mode != agc_msgs::srv::SimStep::Request::MODE_STEP) {
      res->message = "unsupported SimStep mode: " + std::to_string(req->mode);
      res->wall_elapsed_ms = finish_wall_ms();
      return;
    }

    StepPlan plan;
    BarrierSnapshot snap;
    double timeout_s = 0.0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      plan = computeStepPlan(
        req->multi_step, core_.config().default_step_dt_s, core_.config().physics_dt_s);
      if (!plan.valid) {
        res->message = "invalid step plan: " + plan.error;
        res->sim_time = nsToStamp(core_.currentSimNs());
        res->wall_elapsed_ms = finish_wall_ms();
        return;
      }
      snap = core_.beginStep(plan, req->wait_for_pipeline);
      timeout_s = core_.resolveTimeoutS(req->wait_timeout_s);
    }

    std::string err;
    if (!sendWorldControl(/*pause=*/ true, plan.multi_step, err)) {
      std::lock_guard<std::mutex> lk(mtx_);
      res->message = err;
      res->sim_time = nsToStamp(core_.currentSimNs());
      res->wall_elapsed_ms = finish_wall_ms();
      return;
    }

    const auto deadline = deadline_after(timeout_s);

    BarrierStatus status;
    std::int64_t final_sim_ns = 0;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      core_.setPaused(true);
      cv_.wait_until(lk, deadline, [&]() {
        if (shutting_down_.load(std::memory_order_acquire) || !rclcpp::ok()) {
          return true;
        }
        status = core_.evaluateBarrier(snap);
        return status.all_ready || status.rollback_detected;
      });
      status = core_.evaluateBarrier(snap);
      final_sim_ns = core_.currentSimNs();
    }

    res->sim_time = nsToStamp(final_sim_ns);
    res->clock_reached = status.clock_reached;
    res->odom_ready = status.odom_ready;
    res->scan_ready = status.scan_ready;
    res->safety_ready = status.safety_ready;
    res->map_ready = status.map_ready;
    res->wall_elapsed_ms = finish_wall_ms();

    if (status.rollback_detected) {
      res->success = false;
      res->message = "sim_clock_rollback_during_step";
      return;
    }
    if (status.all_ready) {
      res->success = true;
      res->steps_executed = plan.multi_step;
      res->message = "ok";
      return;
    }

    std::ostringstream oss;
    oss << "step_barrier_timeout(clock=" << status.clock_reached
        << ",odom=" << status.odom_ready
        << ",scan=" << status.scan_ready
        << ",safety=" << status.safety_ready
        << ",map=" << (core_.config().require_map ? (status.map_ready ? "1" : "0") : "disabled")
        << ",sim_s=" << (static_cast<double>(final_sim_ns) * 1e-9)
        << ",target_s=" << (static_cast<double>(snap.target_sim_ns) * 1e-9) << ")";
    res->success = false;
    res->steps_executed = status.clock_reached ? plan.multi_step : 0u;
    res->message = oss.str();
  }

  std::string world_name_;
  std::string step_service_;
  std::string odom_topic_;
  std::string scan_topic_;
  std::string safety_cmd_topic_;
  std::string gz_control_srv_;
  std::string gz_clock_topic_;
  unsigned int gz_request_timeout_ms_{2000};

  gz::transport::Node gz_node_;
  agc_control::QosEventMonitor qos_monitor_;
  rclcpp::CallbackGroup::SharedPtr srv_cb_group_;
  rclcpp::CallbackGroup::SharedPtr sub_cb_group_;
  rclcpp::CallbackGroup::SharedPtr map_cb_group_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr safety_sub_;
  rclcpp::Subscription<agc_msgs::msg::GroundNavigationMap>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr epoch_sub_;
  rclcpp::Service<agc_msgs::srv::SimStep>::SharedPtr step_srv_;

  std::mutex mtx_;
  std::condition_variable cv_;
  std::atomic<bool> shutting_down_{false};
  StepControllerCore core_;
};

}  // namespace agc_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<agc_sim::SimStepControllerNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
