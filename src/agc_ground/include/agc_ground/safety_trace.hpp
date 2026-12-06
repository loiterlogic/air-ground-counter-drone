#ifndef AGC_GROUND__SAFETY_TRACE_HPP_
#define AGC_GROUND__SAFETY_TRACE_HPP_

#include <fstream>
#include <iomanip>
#include <locale>
#include <type_traits>

#include "agc_ground/lidar_safety_filter.hpp"

namespace agc_ground
{

inline constexpr int kSafetyTraceSectorMapSchema = 1;
inline constexpr int kSafetyTraceCellMapSchema = 2;

template<typename PolicyParams, typename SourceParams, typename Visit>
void visitReplayParameters(PolicyParams & p, SourceParams & s, Visit visit)
{
  visit("d_emergency", p.d_emergency);
  visit("d_collision", p.d_collision);
  visit("d_safety", p.d_safety);
  visit("d_recover_slow", p.d_recover_slow);
  visit("d_recover_pass", p.d_recover_pass);
  visit("recover_ticks", p.recover_ticks);
  visit("t_cmd_timeout", p.t_cmd_timeout);
  visit("t_body_timeout", p.t_body_timeout);
  visit("clock_skew_tolerance_s", p.clock_skew_tolerance_s);
  visit("t_map_timeout", p.t_map_timeout);
  visit("t_permit_timeout", p.t_permit_timeout);
  visit("v_cap", p.v_cap);
  visit("w_cap", p.w_cap);
  visit("footprint_half_length", p.footprint_half_length);
  visit("footprint_half_width", p.footprint_half_width);
  visit("a_brake", p.a_brake);
  visit("t_react", p.t_react);
  visit("cell_epsilon", p.cell_epsilon);
  visit("slow_min_ratio", p.slow_min_ratio);
  visit("enforce_lateral_escape_floor", p.enforce_lateral_escape_floor);
  visit("dynamic_stop_distance", p.dynamic_stop_distance);
  visit("d_stop_margin", p.d_stop_margin);
  visit("lateral_reach_required_m", p.lateral_reach_required_m);
  visit("lateral_window_s", p.lateral_window_s);
  visit("lateral_eff_ratio", p.lateral_eff_ratio);
  visit("unknown_ratio_limit", p.unknown_ratio_limit);
  visit("sweep_cell_limit", p.sweep_cell_limit);
  visit("sweep_pose_samples", p.sweep_pose_samples);
  visit("enforce", p.enforce);
  visit("permit_require", p.permit_require);
  visit("permit_states", p.permit_states);
  visit("lidar_max_age_s", s.lidar_max_age_s);
  visit("lidar_memory_s", s.lidar_memory_s);
  visit("lidar_stale_cap_mps", s.lidar_stale_cap_mps);
  visit("camera_stale_cap_mps", s.camera_stale_cap_mps);
  visit("lidar_sweep_margin_m", s.lidar_sweep_margin_m);
  visit("map_publish_window_s", s.map_publish_window_s);
  visit("goal_max_age_s", s.goal_max_age_s);
  visit("lidar_voxel_size_m", s.lidar_voxel_size_m);
  visit("lidar_ray_clear_enabled", s.lidar_ray_clear_enabled);
  visit("lidar_ray_clear_blind_min_m", s.lidar_ray_clear_blind_min_m);
  visit("lidar_ray_clear_margin_m", s.lidar_ray_clear_margin_m);
  visit("expect_overhead_source", s.expect_overhead_source);
  visit("expect_lidar_source", s.expect_lidar_source);
  visit("safety_mode", s.safety_mode);
  visit("braking_envelope_enabled", s.braking_envelope.enabled);
  visit("braking_envelope_mode", s.braking_envelope.mode);
  visit("braking_envelope_tick_bound_s", s.braking_envelope.period_s);
  visit("braking_envelope_margin_m", s.braking_envelope.margin_m);
  visit("braking_envelope_obstacle_speed_mps", s.braking_envelope.obstacle_speed_mps);
  visit("braking_envelope_tracking_error_mps", s.braking_envelope.tracking_speed_error_mps);
  visit("braking_envelope_rear_passive_clip", s.braking_envelope.rear_passive_clip);
  visit("cbf_gamma", s.cbf.gamma);
  visit("cbf_margin_m", s.cbf.margin_m);
  visit("cbf_lookahead_offset_m", s.cbf.lookahead_offset_m);
  visit("cbf_horizon_m", s.cbf.horizon_m);
  visit("cbf_weight_v", s.cbf.weight_v);
  visit("cbf_weight_w", s.cbf.weight_w);
  visit("cbf_obstacle_speed_mps", s.cbf.obstacle_speed_mps);
  visit("cbf_use_sensor_age", s.cbf.use_sensor_age);
  visit("cbf_treat_unknown_as_obstacle", s.cbf.treat_unknown_as_obstacle);
  visit("cbf_accel_limit_mps2", s.cbf.accel_limit_mps2);
  visit("cbf_period_s", s.cbf.period_s);
  visit("simulation_skip_map_release", s.simulation_skip_map_release);
  visit("simulation_skip_lidar_veto", s.simulation_skip_lidar_veto);
}

class SafetyTraceWriter
{
public:
  SafetyTraceWriter(
    const std::string & path, const SafetyParams & params, const DualSourceSafetyConfig & config)
  : out_(path)
  {
    if (!out_) {throw std::runtime_error("Cannot open safety trace: " + path);}
    out_.imbue(std::locale::classic());
    const int schema = config.braking_envelope.refine_map_cells ?
      kSafetyTraceCellMapSchema : kSafetyTraceSectorMapSchema;
    out_ << std::boolalpha << std::setprecision(std::numeric_limits<double>::max_digits10)
         << "{\"kind\":\"safety_trace_config\",\"schema_version\":" << schema;
    visitReplayParameters(params, config, [&](const char * name, const auto & value) {
      out_ << ",\"" << name << "\":";
      using Value = std::decay_t<decltype(value)>;
      if constexpr (std::is_same_v<Value, std::vector<int>>) {writeArray(value);}
      else if constexpr (std::is_same_v<Value, BrakingEnvelopeMode> ||
        std::is_same_v<Value, SafetyMode>)
      {
        out_ << '"' << toString(value) << '"';
      } else {out_ << value;}
    });
    out_ << "}\n";
  }

  void reset() {reset_ = true;}
  ~SafetyTraceWriter() {out_ << "{\"kind\":\"footer\",\"samples\":" << samples_ << "}\n";}

  bool write(
    const SafetyInputs & in, const DualSourceSafetyInputs & sources,
    const std::optional<MapSourceStatusRecord> & source,
    const std::deque<LidarWorldFrame> & lidar, const SafetyDecision & decision,
    const DualSourceSafetyResult & result, double budget_ms)
  {
    const int map_id = in.has_map ? writeMap(in.map) : -1;
    out_ << "{\"kind\":\"sample\",\"exact_stamps\":true,\"reset\":" << reset_
         << ",\"now_s\":" << in.now_s << ",\"map_id\":" << map_id
         << ",\"map_stamp_s\":" << in.map.stamp_s << ",\"map_valid\":" << in.map_valid_flag
         << ",\"cmd\":";
    if (in.has_command) {
      const auto & c = in.command;
      out_ << "{\"stamp_s\":" << c.stamp_s << ",\"v\":" << finiteValue(c.v)
           << ",\"w\":" << finiteValue(c.w) << ",\"frame_ok\":" << c.frame_ok
           << ",\"finite\":" << c.finite << ",\"holonomic_ok\":" << c.holonomic_ok << "}";
    } else {out_ << "null";}
    out_ << ",\"body\":";
    if (in.has_body) {
      const auto & b = in.body;
      out_ << "{\"stamp_s\":" << b.stamp_s << ",\"x\":" << finiteValue(b.x)
           << ",\"y\":" << finiteValue(b.y) << ",\"yaw\":" << finiteValue(b.yaw)
           << ",\"speed_mps\":";
      writeFiniteOrNull(b.speed_mps);
      out_ << ",\"vx_mps\":";
      writeFiniteOrNull(b.vx_mps);
      out_ << ",\"vy_mps\":";
      writeFiniteOrNull(b.vy_mps);
      out_ << ",\"wz_radps\":";
      writeFiniteOrNull(b.wz_radps);
      out_ << ",\"valid\":" << b.valid << ",\"finite\":" << b.finite << "}";
    } else {out_ << "null";}
    out_ << ",\"permit\":";
    if (in.has_permit) {
      out_ << "{\"state\":" << in.permit.state << ",\"stamp_s\":" << in.permit.stamp_s << "}";
    } else {out_ << "null";}
    out_ << ",\"dual_source\":{\"map_stamp_ns\":" << sources.map_stamp_ns
         << ",\"last_lidar_stamp_s\":" << sources.last_lidar_stamp_s
         << ",\"lidar_rx_age_s\":";
    if (std::isfinite(sources.lidar_rx_age_s)) {out_ << sources.lidar_rx_age_s;}
    else {out_ << "null";}
    out_ << ",\"goal_valid\":" << sources.goal_valid
         << ",\"goal_update_s\":" << sources.goal_update_s << ",\"source_status\":";
    writeSource(source);
    out_ << ",\"compact_frames\":[";
    bool first_frame = true;
    for (const auto & frame : lidar) {
      if (!first_frame) {out_ << ',';}
      first_frame = false;
      out_ << "{\"stamp_s\":" << frame.stamp << ",\"radius_m\":" << frame.voxel_radius_m
           << ",\"sensor_x\":" << frame.sensor_origin.x
           << ",\"sensor_y\":" << frame.sensor_origin.y
           << ",\"visible_radius_m\":" << frame.visible_radius_m;
      if (frame.visible_sector_radii_m) {
        out_ << ",\"visible_sector_radii_m\":[";
        for (size_t k = 0; k < frame.visible_sector_radii_m->size(); ++k) {
          if (k > 0) {out_ << ',';}
          out_ << finiteValue((*frame.visible_sector_radii_m)[k]);
        }
        out_ << ']';
      }
      out_ << ",\"points\":[";
      bool first_point = true;
      for (const auto & [x, y] : frame.points) {
        if (!first_point) {out_ << ',';}
        first_point = false;
        out_ << '[' << x << ',' << y << ']';
      }
      out_ << "]}";
    }
    out_ << "]},\"elapsed_ms\":" << decision.diag.budget_ms << ",\"budget_ms\":" << budget_ms
         << ",\"expect\":\"" << toString(decision.state) << "\",\"expect_v\":" << decision.out_v
         << ",\"expect_w\":" << decision.out_w << ",\"expect_enforced\":" << decision.enforced
         << ",\"expect_lidar_stale\":" << result.lidar_stale
         << ",\"expect_cam_degraded\":" << result.cam_degraded
         << ",\"effective_radius_m\":" << result.effective_radius_m
         << ",\"envelope_speed_mps\":" << result.envelope_speed_mps
         << ",\"envelope_release_speed_mps\":" << result.envelope_release_speed_mps
         << ",\"envelope_stop_speed_mps\":" << result.envelope_stop_speed_mps << "}\n";
    reset_ = false;
    ++samples_;
    return static_cast<bool>(out_);
  }

private:
  static double finiteValue(double value) {return std::isfinite(value) ? value : 0.0;}

  void writeFiniteOrNull(double value)
  {
    if (std::isfinite(value)) {out_ << value;}
    else {out_ << "null";}
  }

  template<typename Values>
  void writeArray(const Values & values)
  {
    out_ << '[';
    bool first = true;
    for (const auto value : values) {
      if (!first) {out_ << ',';}
      first = false;
      out_ << static_cast<int>(value);
    }
    out_ << ']';
  }

  int writeMap(const MapView & map)
  {
    const auto count = map.data && map.width > 0 && map.height > 0 ?
      static_cast<size_t>(map.width) * map.height : 0;
    const bool equal_data = count == last_data_.size() &&
      (count == 0 || std::equal(last_data_.begin(), last_data_.end(), map.data));
    if (map_id_ >= 0 && equal_data && map.width == last_map_.width &&
      map.height == last_map_.height && map.resolution == last_map_.resolution &&
      map.origin_x == last_map_.origin_x && map.origin_y == last_map_.origin_y &&
      map.frame_ok == last_map_.frame_ok)
    {
      return map_id_;
    }
    last_map_ = map;
    last_map_.data = nullptr;
    if (count > 0) {last_data_.assign(map.data, map.data + count);}
    else {last_data_.clear();}
    out_ << "{\"kind\":\"map\",\"id\":" << ++map_id_ << ",\"width\":" << map.width
         << ",\"height\":" << map.height << ",\"resolution\":" << finiteValue(map.resolution)
         << ",\"origin_x\":" << finiteValue(map.origin_x) << ",\"origin_y\":"
         << finiteValue(map.origin_y) << ",\"frame_ok\":" << map.frame_ok << ",\"data\":";
    writeArray(last_data_);
    out_ << "}\n";
    return map_id_;
  }

  void writeSource(const std::optional<MapSourceStatusRecord> & source)
  {
    if (!source) {out_ << "null"; return;}
    const auto & s = *source;
    out_ << "{\"stamp_ns\":" << s.stamp_ns << ",\"frame_ok\":" << s.frame_ok
         << ",\"cam_valid\":" << s.cam_valid << ",\"lidar_valid\":" << s.lidar_valid
         << ",\"cam_age_s\":" << s.cam_age_s << ",\"lidar_age_s\":" << s.lidar_age_s
         << ",\"mode\":" << static_cast<unsigned>(s.mode)
         << ",\"cam_max_age_s\":" << s.cam_max_age_s
         << ",\"lidar_max_age_s\":" << s.lidar_max_age_s << "}";
  }

  std::ofstream out_;
  std::vector<int8_t> last_data_;
  MapView last_map_;
  int map_id_{-1};
  size_t samples_{0};
  bool reset_{false};
};

}  // namespace agc_ground

#endif  // AGC_GROUND__SAFETY_TRACE_HPP_
