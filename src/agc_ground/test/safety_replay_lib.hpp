#ifndef AGC_GROUND__TEST__SAFETY_REPLAY_LIB_HPP_
#define AGC_GROUND__TEST__SAFETY_REPLAY_LIB_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "agc_ground/lidar_safety_filter.hpp"
#include "agc_ground/safety_policy.hpp"
#include "agc_ground/safety_trace.hpp"

namespace agc_ground::replay
{

inline bool findKey(const std::string & line, const std::string & key, std::string * out)
{
  std::string pat = "\"" + key + "\":";
  auto p = line.find(pat);
  if (p == std::string::npos) {
    pat = "\"" + key + "\": ";
    p = line.find(pat);
  }
  if (p == std::string::npos) {return false;}
  auto i = p + pat.size();
  while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) {++i;}
  if (i >= line.size()) {return false;}
  if (line[i] == '"') {
    const auto e = line.find('"', i + 1);
    if (e == std::string::npos) {return false;}
    *out = line.substr(i + 1, e - i - 1);
    return true;
  }
  if (line[i] == '{' || line[i] == '[') {
    const char open = line[i];
    const char close = (open == '{') ? '}' : ']';
    int depth = 0;
    const size_t s = i;
    for (; i < line.size(); ++i) {
      if (line[i] == open) {++depth;}
      else if (line[i] == close) {--depth; if (depth == 0) {++i; break;}}
    }
    *out = line.substr(s, i - s);
    return true;
  }
  if (line.compare(i, 4, "true") == 0) {*out = "true"; return true;}
  if (line.compare(i, 5, "false") == 0) {*out = "false"; return true;}
  if (line.compare(i, 4, "null") == 0) {*out = "null"; return true;}
  auto e = i;
  while (e < line.size() && line[e] != ',' && line[e] != '}' && line[e] != ']') {++e;}
  *out = line.substr(i, e - i);
  return true;
}

inline bool hasKey(const std::string & line, const std::string & key)
{
  std::string tmp;
  if (!findKey(line, key, &tmp)) {return false;}
  return tmp != "null" && !tmp.empty();
}

inline double num(const std::string & line, const std::string & key, double dflt)
{
  std::string s;
  if (!findKey(line, key, &s) || s == "null" || s.empty()) {return dflt;}
  try {return std::stod(s);} catch (...) {return dflt;}
}

inline int64_t int64Val(const std::string & line, const std::string & key, int64_t dflt)
{
  std::string s;
  if (!findKey(line, key, &s) || s == "null" || s.empty()) {return dflt;}
  try {return std::stoll(s);} catch (...) {return dflt;}
}

inline bool boolean(const std::string & line, const std::string & key, bool dflt)
{
  std::string s;
  if (!findKey(line, key, &s)) {return dflt;}
  if (s == "true") {return true;}
  if (s == "false") {return false;}
  return dflt;
}

template<typename Integer = int8_t>
std::vector<Integer> parseIntArray(const std::string & line, const char * key = "data")
{
  std::vector<Integer> out;
  std::string arr;
  if (!findKey(line, key, &arr) || arr.size() < 2 || arr.front() != '[') {return out;}
  std::string buf;
  for (size_t i = 1; i < arr.size(); ++i) {
    const char c = arr[i];
    if (c == ']') {
      if (!buf.empty()) {out.push_back(static_cast<Integer>(std::stoi(buf)));}
      break;
    }
    if (c == ',' || c == ' ' || c == '\t') {
      if (!buf.empty()) {
        out.push_back(static_cast<Integer>(std::stoi(buf)));
        buf.clear();
      }
      continue;
    }
    buf += c;
  }
  return out;
}

inline std::vector<double> parseDoubleArray(const std::string & arr)
{
  std::vector<double> out;
  if (arr.size() < 2 || arr.front() != '[') {return out;}
  std::string buf;
  for (size_t i = 1; i < arr.size(); ++i) {
    const char c = arr[i];
    if (c == ']') {
      if (!buf.empty()) {
        try {out.push_back(std::stod(buf));} catch (...) {}
      }
      break;
    }
    if (c == ',' || c == ' ' || c == '\t') {
      if (!buf.empty()) {
        try {out.push_back(std::stod(buf));} catch (...) {}
        buf.clear();
      }
      continue;
    }
    buf += c;
  }
  return out;
}

inline std::vector<std::array<double, 2>> parsePoint2Array(const std::string & arr)
{
  std::vector<std::array<double, 2>> out;
  if (arr.size() < 2 || arr.front() != '[') {return out;}
  size_t i = 1;
  while (i < arr.size()) {
    const auto open = arr.find('[', i);
    if (open == std::string::npos) {break;}
    const auto close = arr.find(']', open + 1);
    if (close == std::string::npos) {break;}
    const std::string pair = arr.substr(open + 1, close - open - 1);
    const auto comma = pair.find(',');
    if (comma != std::string::npos) {
      try {
        const double x = std::stod(pair.substr(0, comma));
        const double y = std::stod(pair.substr(comma + 1));
        out.push_back({x, y});
      } catch (...) {}
    }
    i = close + 1;
  }
  return out;
}

struct MapRec
{
  int width{0}, height{0};
  double resolution{0.0}, origin_x{0.0}, origin_y{0.0};
  bool frame_ok{false};
  double stamp_s{0.0};
  std::vector<int8_t> data;
};

struct ReplayReport
{
  bool io_ok{false};
  std::string error;
  long total{0};
  long footer_samples{-1};
  size_t map_count{0};
  long matched{0};
  long state_mismatch{0};
  long reason_mismatch{0};
  long speed_mismatch{0};
  long flag_mismatch{0};
  long missing_expect{0};
  std::string digest_hex;
  std::vector<std::string> mismatches;

  bool passed() const
  {
    return io_ok && error.empty() && matched > 0 &&
           state_mismatch == 0 && reason_mismatch == 0 &&
           speed_mismatch == 0 && flag_mismatch == 0;
  }
};

inline void hashFeed(uint64_t & h, const std::string & s)
{
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ULL;
  }
  h ^= 0xff;
  h *= 1099511628211ULL;
}

inline ReplayReport runTraceFile(
  const std::string & path,
  bool verbose = false,
  SafetyParams params = SafetyParams{},
  DualSourceSafetyConfig ds_cfg = DualSourceSafetyConfig{})
{
  ReplayReport rep;
  std::ifstream f(path);
  if (!f) {
    rep.error = "打不开 " + path;
    return rep;
  }
  rep.io_ok = true;

  std::vector<std::string> samples;
  std::map<int, MapRec> maps;
  bool exact_trace = false;
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty()) {continue;}
    const bool is_sample = line.find("\"kind\":\"sample\"") != std::string::npos ||
      line.find("\"kind\": \"sample\"") != std::string::npos;
    const bool is_map = line.find("\"kind\":\"map\"") != std::string::npos ||
      line.find("\"kind\": \"map\"") != std::string::npos;
    const bool is_footer = line.find("\"kind\":\"footer\"") != std::string::npos ||
      line.find("\"kind\": \"footer\"") != std::string::npos;
    if (line.find("\"kind\":\"safety_trace_config\"") != std::string::npos) {
      exact_trace = true;
      const auto schema = num(line, "schema_version", 0);
      if (schema != kSafetyTraceSectorMapSchema && schema != kSafetyTraceCellMapSchema) {
        rep.error = "Unsupported safety trace schema";
        return rep;
      }
      ds_cfg.braking_envelope.refine_map_cells = schema == kSafetyTraceCellMapSchema;
      visitReplayParameters(params, ds_cfg, [&](const char * name, auto & value) {
        using Value = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<Value, bool>) {value = boolean(line, name, value);}
        else if constexpr (std::is_same_v<Value, SafetyMode>) {
          std::string mode_str;
          if (findKey(line, name, &mode_str)) {
            if (const auto parsed = parseSafetyMode(mode_str)) {value = *parsed;}
          }
        } else if constexpr (std::is_same_v<Value, BrakingEnvelopeMode>) {
          std::string mode_str;
          if (findKey(line, name, &mode_str)) {
            if (const auto parsed = parseBrakingEnvelopeMode(mode_str)) {value = *parsed;}
          }
        } else if constexpr (std::is_same_v<Value, std::vector<int>>) {
          value = parseIntArray<int>(line, name);
        } else {value = static_cast<Value>(num(line, name, value));}
      });
    } else if (is_sample) {
      samples.push_back(line);
    } else if (is_map) {
      MapRec m;
      m.width = static_cast<int>(num(line, "width", 0));
      m.height = static_cast<int>(num(line, "height", 0));
      m.resolution = num(line, "resolution", 0.0);
      m.origin_x = num(line, "origin_x", 0.0);
      m.origin_y = num(line, "origin_y", 0.0);
      m.frame_ok = boolean(line, "frame_ok", false);
      m.stamp_s = num(line, "stamp_s", 0.0);
      m.data = parseIntArray(line);
      maps[static_cast<int>(num(line, "id", -1))] = std::move(m);
    } else if (is_footer) {
      rep.footer_samples = static_cast<long>(num(line, "samples", -1));
    }
  }
  rep.map_count = maps.size();
  if (exact_trace && rep.footer_samples != static_cast<long>(samples.size())) {
    rep.error = "Incomplete safety trace";
    return rep;
  }
  if (samples.empty()) {
    rep.error = "没有样本";
    return rep;
  }

  SafetyPolicy pol;
  pol.setParams(params);
  if (!pol.paramsError().empty()) {
    rep.error = "参数非法：" + pol.paramsError();
    return rep;
  }

  std::deque<LidarWorldFrame> lidar_frames;
  std::vector<MapSourceStatusRecord> sources;
  LidarVoxelDedupWorkspace dedup_workspace;
  LidarSweepWorkspace sweep_workspace;
  double previous_time = -1.0;
  uint64_t digest = 1469598103934665603ULL;

  for (const auto & s : samples) {
    ++rep.total;

    SafetyInputs in;
    in.now_s = num(s, "now_s", 0.0);
    if (in.now_s < previous_time || boolean(s, "reset", false)) {
      pol.reset();
      lidar_frames.clear();
      sources.clear();
    }
    previous_time = in.now_s;

    std::string odiag;
    const bool exact = boolean(s, "exact_stamps", false);
    const bool has_odiag = findKey(s, "online_diag", &odiag) && !odiag.empty() &&
      odiag != "null";
    auto ageToStamp = [&](const char * k, double fallback) {
      if (!has_odiag || exact) {return fallback;}
      const double a = num(odiag, k, -1.0);
      return (a >= 0.0) ? (in.now_s - a) : fallback;
    };

    std::string cmd;
    const bool has_cmd = findKey(s, "cmd", &cmd) && !cmd.empty() && cmd != "null";
    in.has_command = has_cmd;
    if (has_cmd) {
      in.command.v = num(cmd, "v", 0.0);
      in.command.w = num(cmd, "w", 0.0);
      in.command.frame_ok = boolean(cmd, "frame_ok", false);
      in.command.finite = boolean(cmd, "finite", true);
      in.command.holonomic_ok = boolean(cmd, "holonomic_ok", true);
      in.command.stamp_s = ageToStamp("cmd_age_s", num(cmd, "stamp_s", in.now_s));
    }

    std::string body;
    const bool has_body = findKey(s, "body", &body) && !body.empty() && body != "null";
    in.has_body = has_body;
    if (has_body) {
      in.body.x = num(body, "x", 0.0);
      in.body.y = num(body, "y", 0.0);
      in.body.yaw = num(body, "yaw", 0.0);
      in.body.valid = boolean(body, "valid", true);
      in.body.finite = boolean(body, "finite", true);
      in.body.stamp_s = ageToStamp("body_age_s", num(body, "stamp_s", in.now_s));
      in.body.speed_mps = num(body, "speed_mps", in.body.speed_mps);
      in.body.vx_mps = num(body, "vx_mps", in.body.vx_mps);
      in.body.vy_mps = num(body, "vy_mps", in.body.vy_mps);
      in.body.wz_radps = num(body, "wz_radps", in.body.wz_radps);
    }

    const int map_id = static_cast<int>(num(s, "map_id", -1));
    const auto it = maps.find(map_id);
    if (it != maps.end()) {
      const MapRec & m = it->second;
      in.has_map = true;
      in.map.data = m.data.empty() ? nullptr : m.data.data();
      in.map.width = m.width;
      in.map.height = m.height;
      in.map.resolution = m.resolution;
      in.map.origin_x = m.origin_x;
      in.map.origin_y = m.origin_y;
      in.map.frame_ok = m.frame_ok;
      in.map.stamp_s = ageToStamp("map_age_s", num(s, "map_stamp_s", m.stamp_s));
    } else {
      in.has_map = false;
    }
    in.map_valid_flag = boolean(s, "map_valid", true);

    std::string permit;
    const bool has_permit = findKey(s, "permit", &permit) && !permit.empty() &&
      permit != "null";
    in.has_permit = has_permit;
    if (has_permit) {
      in.permit.state = static_cast<int>(num(permit, "state", 0));
      in.permit.stamp_s = ageToStamp("permit_age_s", num(permit, "stamp_s", in.now_s));
    }

    SafetyDecision d;
    DualSourceSafetyResult ds_res;
    std::string ds_obj;
    const bool has_ds = findKey(s, "dual_source", &ds_obj) && !ds_obj.empty() && ds_obj != "null";
    if (has_ds) {
      if (exact) {sources.clear();}
      std::string ss_obj;
      if (findKey(ds_obj, "source_status", &ss_obj) && !ss_obj.empty() && ss_obj != "null") {
        MapSourceStatusRecord rec;
        rec.stamp_ns = int64Val(ss_obj, "stamp_ns",
          static_cast<int64_t>(std::llround(in.map.stamp_s * 1e9)));
        rec.frame_ok = boolean(ss_obj, "frame_ok", true);
        rec.cam_valid = boolean(ss_obj, "cam_valid", false);
        rec.lidar_valid = boolean(ss_obj, "lidar_valid", false);
        rec.cam_age_s = num(ss_obj, "cam_age_s", -1.0);
        rec.lidar_age_s = num(ss_obj, "lidar_age_s", -1.0);
        rec.mode = static_cast<uint8_t>(num(ss_obj, "mode", 0));
        rec.cam_max_age_s = num(ss_obj, "cam_max_age_s", rec.cam_max_age_s);
        rec.lidar_max_age_s = num(ss_obj, "lidar_max_age_s", rec.lidar_max_age_s);
        sources.push_back(rec);
        if (sources.size() > 3) {sources.erase(sources.begin());}
      }
      std::string pts_arr;
      if (findKey(ds_obj, "lidar_points", &pts_arr) && pts_arr != "null") {
        LidarWorldFrame lf;
        lf.stamp = num(ds_obj, "lidar_frame_stamp_s", num(ds_obj, "last_lidar_stamp_s", in.now_s));
        lf.points = parsePoint2Array(pts_arr);
        lf.voxel_radius_m = num(ds_obj, "lidar_voxel_radius_m", 0.0);
        const double voxel_size = boolean(ds_obj, "lidar_points_raw", false) ?
          ds_cfg.lidar_voxel_size_m : 0.0;
        rememberLidarFrame(lidar_frames, std::move(lf), voxel_size, dedup_workspace);
      }
      if (boolean(ds_obj, "clear_lidar_frames", false)) {
        lidar_frames.clear();
      }
      std::string compact;
      if (findKey(ds_obj, "compact_frames", &compact)) {
        lidar_frames.clear();
        for (size_t i = 0; (i = compact.find('{', i)) != std::string::npos; ) {
          const auto end = compact.find('}', i);
          if (end == std::string::npos) {break;}
          const auto frame = compact.substr(i, end - i + 1);
          LidarWorldFrame lf;
          lf.stamp = num(frame, "stamp_s", -1.0);
          lf.voxel_radius_m = num(frame, "radius_m", 0.0);
          lf.sensor_origin = {num(frame, "sensor_x", 0.0), num(frame, "sensor_y", 0.0)};
          lf.visible_radius_m = num(frame, "visible_radius_m", 0.0);
          std::string sector_arr;
          if (findKey(frame, "visible_sector_radii_m", &sector_arr)) {
            const auto parsed = parseDoubleArray(sector_arr);
            if (parsed.size() == PolarFreeProfile::kSectors) {
              std::array<double, PolarFreeProfile::kSectors> sectors{};
              std::copy(parsed.begin(), parsed.end(), sectors.begin());
              lf.visible_sector_radii_m = sectors;
            }
          }
          std::string points;
          if (findKey(frame, "points", &points)) {lf.points = parsePoint2Array(points);}
          rememberLidarFrame(lidar_frames, std::move(lf), 0.0, dedup_workspace);
          i = end + 1;
        }
      }
      DualSourceSafetyInputs ds_in;
      ds_in.map_stamp_ns = int64Val(ds_obj, "map_stamp_ns",
        static_cast<int64_t>(std::llround(in.map.stamp_s * 1e9)));
      ds_in.last_lidar_stamp_s = num(ds_obj, "last_lidar_stamp_s", -1.0);
      ds_in.lidar_rx_age_s = num(
        ds_obj, "lidar_rx_age_s", exact ? std::numeric_limits<double>::infinity() : 0.0);
      ds_in.goal_valid = boolean(ds_obj, "goal_valid", true);
      ds_in.goal_update_s = num(ds_obj, "goal_update_s", in.now_s);
      std::optional<MapSourceStatusRecord> source;
      const auto latest = std::find_if(sources.rbegin(), sources.rend(), [&](const auto & rec) {
        return rec.stamp_ns == ds_in.map_stamp_ns && rec.frame_ok;
      });
      if (latest != sources.rend()) {source = *latest;}
      d = stepSafety(pol, in, ds_cfg, ds_in, source, lidar_frames, sweep_workspace, ds_res);
    } else {
      d = pol.step(in);
    }
    const double elapsed = num(s, "elapsed_ms", -1.0);
    if (elapsed >= 0.0) {applySafetyBudget(d, params.enforce, elapsed, num(s, "budget_ms", 20.0));}

    char row_buf[192];
    std::snprintf(
      row_buf, sizeof(row_buf), "%s|%.4f|%.4f|%d|%d",
      toString(d.state), d.out_v, d.out_w,
      has_ds ? (ds_res.lidar_stale ? 1 : 0) : -1,
      has_ds ? (ds_res.cam_degraded ? 1 : 0) : -1);
    hashFeed(digest, row_buf);

    std::string expect;
    if (!findKey(s, "expect", &expect) || expect == "null" || expect.empty()) {
      ++rep.missing_expect;
      continue;
    }
    const std::string got = toString(d.state);
    bool tick_ok = true;
    if (got != expect) {
      ++rep.state_mismatch;
      tick_ok = false;
      if (verbose || rep.mismatches.size() < 10) {
        rep.mismatches.push_back(
          "#" + std::to_string(rep.total) + " state expect=" + expect +
          " got=" + got + " (" + d.reason + ")");
      }
    }
    std::string expect_reason;
    if (findKey(s, "expect_reason_contains", &expect_reason) &&
      !expect_reason.empty() && expect_reason != "null")
    {
      if (d.reason.find(expect_reason) == std::string::npos) {
        ++rep.reason_mismatch;
        tick_ok = false;
        if (verbose || rep.mismatches.size() < 10) {
          rep.mismatches.push_back(
            "#" + std::to_string(rep.total) + " reason expect_contains='" + expect_reason +
            "' got='" + d.reason + "'");
        }
      }
    }
    if (hasKey(s, "expect_v")) {
      const double ev = num(s, "expect_v", 0.0);
      if (exact ? d.out_v != ev : std::fabs(d.out_v - ev) > 1e-3) {
        ++rep.speed_mismatch;
        tick_ok = false;
        if (verbose || rep.mismatches.size() < 10) {
          rep.mismatches.push_back(
            "#" + std::to_string(rep.total) + " v expect=" + std::to_string(ev) +
            " got=" + std::to_string(d.out_v));
        }
      }
    }
    if (hasKey(s, "expect_w")) {
      const double ew = num(s, "expect_w", 0.0);
      if (exact ? d.out_w != ew : std::fabs(d.out_w - ew) > 1e-3) {
        ++rep.speed_mismatch;
        tick_ok = false;
        if (verbose || rep.mismatches.size() < 10) {
          rep.mismatches.push_back(
            "#" + std::to_string(rep.total) + " w expect=" + std::to_string(ew) +
            " got=" + std::to_string(d.out_w));
        }
      }
    }
    if (hasKey(s, "expect_enforced") && d.enforced != boolean(s, "expect_enforced", false)) {
      ++rep.flag_mismatch;
      tick_ok = false;
    }
    if (has_ds && hasKey(s, "expect_lidar_stale")) {
      const bool els = boolean(s, "expect_lidar_stale", false);
      if (ds_res.lidar_stale != els) {
        ++rep.flag_mismatch;
        tick_ok = false;
        if (verbose || rep.mismatches.size() < 10) {
          rep.mismatches.push_back(
            "#" + std::to_string(rep.total) + " lidar_stale expect=" +
            (els ? "true" : "false") + " got=" + (ds_res.lidar_stale ? "true" : "false"));
        }
      }
    }
    if (has_ds && hasKey(s, "expect_cam_degraded")) {
      const bool ecd = boolean(s, "expect_cam_degraded", false);
      if (ds_res.cam_degraded != ecd) {
        ++rep.flag_mismatch;
        tick_ok = false;
        if (verbose || rep.mismatches.size() < 10) {
          rep.mismatches.push_back(
            "#" + std::to_string(rep.total) + " cam_degraded expect=" +
            (ecd ? "true" : "false") + " got=" + (ds_res.cam_degraded ? "true" : "false"));
        }
      }
    }
    if (tick_ok) {++rep.matched;}
  }

  char hex[17];
  std::snprintf(hex, sizeof(hex), "%016llx", static_cast<unsigned long long>(digest));
  rep.digest_hex = hex;
  return rep;
}

}  // namespace agc_ground::replay

#endif  // AGC_GROUND__TEST__SAFETY_REPLAY_LIB_HPP_
