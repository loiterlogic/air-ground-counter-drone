// resource_metrics.hpp —— 整机 CPU/GPU、仿真进程组各节点 CPU 与感知耗时采集汇聚。
// 纯 C++17（无 ROS 依赖），供 run_logger 持久化到 summary.json 及离线单测复用。
#ifndef AGC_TASK_RESOURCE_METRICS_HPP_
#define AGC_TASK_RESOURCE_METRICS_HPP_

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "agc_task/json_value.hpp"

namespace agc_task
{

struct ProcStatCpu
{
  uint64_t total_ticks{0};
  uint64_t busy_ticks{0};
};

struct ProcMemInfo
{
  double total_mb{0.0};
  double available_mb{0.0};
  double used_mb{0.0};
};

struct ProcPidStat
{
  int pid{0};
  std::string comm;
  int pgrp{0};
  uint64_t utime{0};
  uint64_t stime{0};
  int64_t rss_pages{0};
};

struct GpuSample
{
  std::string name;
  std::optional<double> util_gpu_pct;
  std::optional<double> util_mem_pct;
  std::optional<double> mem_used_mb;
  std::optional<double> mem_total_mb;
};

struct NodeTickSample
{
  std::string name;
  double cpu_pct_1core{0.0};
  double rss_mb{0.0};
};

inline std::string trimWhitespace(const std::string & s)
{
  size_t b = 0;
  while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) {++b;}
  size_t e = s.size();
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) {--e;}
  return s.substr(b, e - b);
}

inline std::string pathBasename(const std::string & path)
{
  if (path.empty()) {return "";}
  const size_t pos = path.find_last_of('/');
  return pos == std::string::npos ? path : path.substr(pos + 1);
}

inline std::optional<ProcStatCpu> parseProcStatCpu(const std::string & text)
{
  std::istringstream iss(text);
  std::string line;
  while (std::getline(iss, line)) {
    if (line.rfind("cpu ", 0) != 0) {continue;}
    std::istringstream ls(line.substr(4));
    uint64_t user = 0, nice = 0, sys = 0, idle = 0;
    uint64_t iowait = 0, irq = 0, softirq = 0, steal = 0;
    if (!(ls >> user >> nice >> sys >> idle)) {return std::nullopt;}
    ls >> iowait >> irq >> softirq >> steal;
    ProcStatCpu out;
    out.busy_ticks = user + nice + sys + irq + softirq + steal;
    out.total_ticks = out.busy_ticks + idle + iowait;
    return out;
  }
  return std::nullopt;
}

inline std::optional<ProcMemInfo> parseProcMeminfo(const std::string & text)
{
  std::istringstream iss(text);
  std::string line;
  std::optional<double> total_kb, avail_kb, free_kb;
  while (std::getline(iss, line)) {
    const auto parse_kb = [&](const char * prefix) -> std::optional<double> {
      const size_t n = std::char_traits<char>::length(prefix);
      if (line.rfind(prefix, 0) != 0) {return std::nullopt;}
      std::istringstream ls(line.substr(n));
      double v = 0.0;
      if (!(ls >> v) || !std::isfinite(v) || v < 0.0) {return std::nullopt;}
      return v;
    };
    if (!total_kb) {total_kb = parse_kb("MemTotal:");}
    if (!avail_kb) {avail_kb = parse_kb("MemAvailable:");}
    if (!free_kb) {free_kb = parse_kb("MemFree:");}
  }
  if (!total_kb || (!avail_kb && !free_kb)) {return std::nullopt;}
  const double avail = avail_kb ? *avail_kb : *free_kb;
  ProcMemInfo out;
  out.total_mb = *total_kb / 1024.0;
  out.available_mb = avail / 1024.0;
  out.used_mb = std::max(0.0, out.total_mb - out.available_mb);
  return out;
}

inline std::optional<ProcPidStat> parseProcPidStat(const std::string & text)
{
  const size_t lparen = text.find('(');
  const size_t rparen = text.rfind(')');
  if (lparen == std::string::npos || rparen == std::string::npos || rparen <= lparen) {
    return std::nullopt;
  }
  ProcPidStat out;
  try {
    out.pid = std::stoi(trimWhitespace(text.substr(0, lparen)));
  } catch (const std::exception &) {
    return std::nullopt;
  }
  out.comm = text.substr(lparen + 1, rparen - lparen - 1);
  if (rparen + 2 >= text.size()) {return std::nullopt;}
  std::istringstream iss(text.substr(rparen + 2));
  std::vector<std::string> fields;
  fields.reserve(24);
  std::string tok;
  while (iss >> tok) {
    fields.push_back(std::move(tok));
    if (fields.size() >= 22) {break;}
  }
  if (fields.size() < 22) {return std::nullopt;}
  try {
    out.pgrp = std::stoi(fields[2]);
    out.utime = std::stoull(fields[11]);
    out.stime = std::stoull(fields[12]);
    out.rss_pages = std::stoll(fields[21]);
  } catch (const std::exception &) {
    return std::nullopt;
  }
  return out;
}

inline std::vector<std::string> parseProcCmdline(const std::string & raw)
{
  std::vector<std::string> args;
  size_t start = 0;
  while (start < raw.size()) {
    const size_t nul = raw.find('\0', start);
    const size_t end = (nul == std::string::npos) ? raw.size() : nul;
    if (end > start) {
      args.push_back(raw.substr(start, end - start));
    }
    if (nul == std::string::npos) {break;}
    start = nul + 1;
  }
  return args;
}

inline std::string classifyProcessLabel(
  const std::vector<std::string> & argv, const std::string & comm)
{
  for (const auto & arg : argv) {
    const size_t pos = arg.find("__node:=");
    if (pos != std::string::npos) {
      const std::string node = arg.substr(pos + 8);
      if (!node.empty()) {return node;}
    }
  }
  if (!argv.empty()) {
    const std::string base = pathBasename(argv[0]);
    if (base == "px4") {
      for (size_t i = 1; i + 1 < argv.size(); ++i) {
        if (argv[i] == "-i" && !argv[i + 1].empty()) {
          return "px4_" + argv[i + 1];
        }
      }
      for (const auto & arg : argv) {
        const size_t pos = arg.find("instance_");
        if (pos != std::string::npos) {
          size_t end = pos + 9;
          while (end < arg.size() && std::isdigit(static_cast<unsigned char>(arg[end]))) {++end;}
          if (end > pos + 9) {return "px4_" + arg.substr(pos + 9, end - (pos + 9));}
        }
      }
      return "px4";
    }
    if (base == "MicroXRCEAgent") {
      for (size_t i = 1; i + 1 < argv.size(); ++i) {
        if (argv[i] == "-p" && !argv[i + 1].empty()) {
          return "MicroXRCEAgent_" + argv[i + 1];
        }
      }
      return "MicroXRCEAgent";
    }
    if (base == "gz" && argv.size() >= 2 && argv[1] == "sim") {
      return "gz_sim";
    }
    if (base.rfind("python", 0) == 0 && argv.size() >= 2) {
      const std::string script = pathBasename(argv[1]);
      if (script == "ros2" && argv.size() >= 3 && argv[2] == "launch") {
        return "ros2_launch";
      }
      if (!script.empty() && script[0] != '-') {
        return script;
      }
    }
    if (!base.empty()) {return base;}
  }
  return comm.empty() ? std::string("unknown") : comm;
}

inline std::optional<double> parseOptionalDouble(const std::string & s)
{
  const std::string t = trimWhitespace(s);
  if (t.empty() || t == "N/A" || t == "[N/A]" || t == "null") {return std::nullopt;}
  char * end = nullptr;
  const double v = std::strtod(t.c_str(), &end);
  if (end == t.c_str() || !std::isfinite(v)) {return std::nullopt;}
  return v;
}

inline std::optional<GpuSample> parseNvidiaSmiCsv(const std::string & text)
{
  std::istringstream iss(text);
  std::string line;
  while (std::getline(iss, line)) {
    const std::string trimmed = trimWhitespace(line);
    if (trimmed.empty()) {continue;}
    std::vector<std::string> cols;
    std::istringstream ls(trimmed);
    std::string item;
    while (std::getline(ls, item, ',')) {
      cols.push_back(trimWhitespace(item));
    }
    if (cols.size() < 5 || cols[0].empty()) {return std::nullopt;}
    GpuSample out;
    out.name = cols[0];
    out.util_gpu_pct = parseOptionalDouble(cols[1]);
    out.util_mem_pct = parseOptionalDouble(cols[2]);
    out.mem_used_mb = parseOptionalDouble(cols[3]);
    out.mem_total_mb = parseOptionalDouble(cols[4]);
    return out;
  }
  return std::nullopt;
}

inline std::optional<double> parseJsonNumberField(
  const std::string & json, const std::string & key)
{
  const std::string token = "\"" + key + "\"";
  const size_t kpos = json.find(token);
  if (kpos == std::string::npos) {return std::nullopt;}
  size_t pos = kpos + token.size();
  while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {++pos;}
  if (pos >= json.size() || json[pos] != ':') {return std::nullopt;}
  ++pos;
  while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {++pos;}
  if (pos >= json.size()) {return std::nullopt;}
  char * end = nullptr;
  const double v = std::strtod(json.c_str() + pos, &end);
  if (end == json.c_str() + pos || !std::isfinite(v)) {return std::nullopt;}
  return v;
}

class ScalarSeries
{
public:
  static constexpr size_t kMaxStored = 20000;

  void add(double value)
  {
    if (!std::isfinite(value)) {return;}
    if (count_ == 0 || value > max_) {max_ = value;}
    sum_ += value;
    ++count_;
    if (samples_.size() < kMaxStored) {
      samples_.push_back(value);
    }
  }

  size_t count() const {return count_;}
  double mean() const {return count_ > 0 ? (sum_ / static_cast<double>(count_)) : 0.0;}
  double max() const {return max_;}

  std::optional<double> percentile(double q) const
  {
    if (samples_.empty()) {return std::nullopt;}
    std::vector<double> sorted = samples_;
    std::sort(sorted.begin(), sorted.end());
    const double clamped = std::clamp(q, 0.0, 1.0);
    const size_t idx = std::min(
      sorted.size() - 1,
      static_cast<size_t>(clamped * static_cast<double>(sorted.size())));
    return sorted[idx];
  }

  std::string statsJson(bool include_p99 = false) const
  {
    std::ostringstream out;
    out << "{\"n\": " << count_
        << ", \"mean\": " << (count_ > 0 ? jsonNumber(mean()) : "null")
        << ", \"p50\": " << optNum(percentile(0.50))
        << ", \"p95\": " << optNum(percentile(0.95));
    if (include_p99) {
      out << ", \"p99\": " << optNum(percentile(0.99));
    }
    out << ", \"max\": " << (count_ > 0 ? jsonNumber(max_) : "null") << "}";
    return out.str();
  }

  std::string meanMaxJson() const
  {
    std::ostringstream out;
    out << "{\"n\": " << count_
        << ", \"mean\": " << (count_ > 0 ? jsonNumber(mean()) : "null")
        << ", \"max\": " << (count_ > 0 ? jsonNumber(max_) : "null") << "}";
    return out.str();
  }

private:
  static std::string optNum(const std::optional<double> & v)
  {
    return v ? jsonNumber(*v) : std::string("null");
  }

  size_t count_{0};
  double sum_{0.0};
  double max_{0.0};
  std::vector<double> samples_;
};

class ResourceMetricsCollector
{
public:
  ResourceMetricsCollector()
  {
    const long cores = ::sysconf(_SC_NPROCESSORS_ONLN);
    cpu_cores_ = cores > 0 ? static_cast<int>(cores) : 1;
    const long ticks = ::sysconf(_SC_CLK_TCK);
    clk_tck_ = ticks > 0 ? static_cast<double>(ticks) : 100.0;
    const long page = ::sysconf(_SC_PAGESIZE);
    page_size_bytes_ = page > 0 ? static_cast<double>(page) : 4096.0;
    target_pgid_ = static_cast<int>(::getpgrp());
  }

  void setSamplePeriodS(double period_s)
  {
    std::lock_guard<std::mutex> lk(mu_);
    sample_period_s_ = period_s;
  }

  void setTargetPgid(int pgid)
  {
    std::lock_guard<std::mutex> lk(mu_);
    target_pgid_ = pgid;
  }

  void setCpuCores(int cores)
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (cores > 0) {cpu_cores_ = cores;}
  }

  void recordHostSample(double cpu_pct, double mem_used_mb, double mem_total_mb)
  {
    std::lock_guard<std::mutex> lk(mu_);
    ++system_samples_;
    host_cpu_pct_.add(std::clamp(cpu_pct, 0.0, 100.0));
    if (std::isfinite(mem_used_mb) && mem_used_mb >= 0.0) {
      host_mem_used_mb_.add(mem_used_mb);
    }
    if (std::isfinite(mem_total_mb) && mem_total_mb > 0.0) {
      host_mem_total_mb_ = mem_total_mb;
    }
  }

  void recordProcessCpuSample(const std::vector<NodeTickSample> & entries)
  {
    std::lock_guard<std::mutex> lk(mu_);
    std::map<std::string, std::pair<double, double>> by_label;
    double total_cpu = 0.0;
    double total_rss = 0.0;
    for (const auto & e : entries) {
      if (e.name.empty() || !std::isfinite(e.cpu_pct_1core) || !std::isfinite(e.rss_mb)) {
        continue;
      }
      const double c = std::max(0.0, e.cpu_pct_1core);
      const double r = std::max(0.0, e.rss_mb);
      auto & acc = by_label[e.name];
      acc.first += c;
      acc.second += r;
      total_cpu += c;
      total_rss += r;
    }
    if (by_label.empty()) {return;}
    sim_pgid_cpu_1core_.add(total_cpu);
    sim_pgid_cpu_host_.add(total_cpu / static_cast<double>(std::max(1, cpu_cores_)));
    if (!have_sim_pgid_rss_ || total_rss > sim_pgid_rss_mb_max_) {
      sim_pgid_rss_mb_max_ = total_rss;
      have_sim_pgid_rss_ = true;
    }
    for (const auto & [name, cr] : by_label) {
      auto & st = nodes_[name];
      st.cpu_pct.add(cr.first);
      if (!st.have_rss || cr.second > st.rss_mb_max) {
        st.rss_mb_max = cr.second;
        st.have_rss = true;
      }
    }
  }

  void recordGpuSample(const GpuSample & gpu)
  {
    std::lock_guard<std::mutex> lk(mu_);
    gpu_available_ = true;
    gpu_source_ = "nvidia-smi";
    if (!gpu.name.empty()) {gpu_name_ = gpu.name;}
    ++gpu_samples_;
    if (gpu.util_gpu_pct) {gpu_util_pct_.add(*gpu.util_gpu_pct);}
    if (gpu.util_mem_pct) {gpu_mem_util_pct_.add(*gpu.util_mem_pct);}
    if (gpu.mem_used_mb) {gpu_mem_used_mb_.add(*gpu.mem_used_mb);}
    if (gpu.mem_total_mb && *gpu.mem_total_mb > 0.0) {gpu_mem_total_mb_ = *gpu.mem_total_mb;}
  }

  void markGpuUnavailable()
  {
    std::lock_guard<std::mutex> lk(mu_);
    if (!gpu_available_) {
      gpu_source_ = "unavailable";
    }
  }

  void recordNadirTimingJson(const std::string & payload)
  {
    const auto frame_ms = parseJsonNumberField(payload, "frame_wall_ms");
    if (!frame_ms) {return;}
    const auto budget_ms = parseJsonNumberField(payload, "budget_ms");
    std::lock_guard<std::mutex> lk(mu_);
    if (budget_ms && *budget_ms > 0.0) {nadir_budget_ms_ = *budget_ms;}
    nadir_frame_ms_.add(*frame_ms);
    if (*frame_ms > nadir_budget_ms_) {++nadir_over_budget_;}
  }

  void recordMapTimingJson(const std::string & payload)
  {
    const auto rebuild_ms = parseJsonNumberField(payload, "rebuild_ms");
    const auto publish_ms = parseJsonNumberField(payload, "publish_ms");
    const auto total_ms = parseJsonNumberField(payload, "total_ms");
    if (!rebuild_ms && !publish_ms && !total_ms) {return;}
    std::lock_guard<std::mutex> lk(mu_);
    if (rebuild_ms) {map_rebuild_ms_.add(*rebuild_ms);}
    if (publish_ms) {map_publish_ms_.add(*publish_ms);}
    if (total_ms) {
      map_total_ms_.add(*total_ms);
    } else if (rebuild_ms && publish_ms) {
      map_total_ms_.add(*rebuild_ms + *publish_ms);
    }
  }

  void sampleSystemOnce(int pgid, bool query_gpu = true)
  {
    const auto now_t = std::chrono::steady_clock::now();
    const auto stat_text = readTextFile("/proc/stat");
    const auto mem_text = readTextFile("/proc/meminfo");
    const auto cur_cpu = stat_text ? parseProcStatCpu(*stat_text) : std::nullopt;
    const auto cur_mem = mem_text ? parseProcMeminfo(*mem_text) : std::nullopt;

    std::unordered_map<int, uint64_t> cur_pid_ticks;
    std::vector<std::tuple<int, std::string, uint64_t, double>> cur_procs;
    std::error_code ec;
    for (const auto & entry : std::filesystem::directory_iterator("/proc", ec)) {
      if (ec) {break;}
      const std::string fname = entry.path().filename().string();
      if (fname.empty() || !std::isdigit(static_cast<unsigned char>(fname[0]))) {continue;}
      const auto pstat_text = readTextFile((entry.path() / "stat").string());
      if (!pstat_text) {continue;}
      const auto ps = parseProcPidStat(*pstat_text);
      if (!ps || ps->pgrp != pgid) {continue;}
      const auto cmd_text = readTextFile((entry.path() / "cmdline").string());
      const auto argv = cmd_text ? parseProcCmdline(*cmd_text) : std::vector<std::string>{};
      const std::string label = classifyProcessLabel(argv, ps->comm);
      const uint64_t ticks = ps->utime + ps->stime;
      const double rss_mb =
        std::max<int64_t>(0, ps->rss_pages) * page_size_bytes_ / (1024.0 * 1024.0);
      cur_pid_ticks[ps->pid] = ticks;
      cur_procs.emplace_back(ps->pid, label, ticks, rss_mb);
    }

    std::optional<GpuSample> gpu_sample;
    bool gpu_failed = false;
    if (query_gpu && !gpu_disabled_) {
      const auto out = runCommandCapture(
        "nvidia-smi --query-gpu=name,utilization.gpu,utilization.memory,"
        "memory.used,memory.total --format=csv,noheader,nounits 2>/dev/null");
      if (out) {
        gpu_sample = parseNvidiaSmiCsv(*out);
      }
      if (!gpu_sample) {
        ++gpu_consecutive_failures_;
        if (gpu_consecutive_failures_ >= 2 && !gpu_ever_ok_) {
          gpu_disabled_ = true;
          gpu_failed = true;
        }
      } else {
        gpu_consecutive_failures_ = 0;
        gpu_ever_ok_ = true;
      }
    }

    if (have_prev_sample_) {
      const double dt_s = std::chrono::duration<double>(now_t - prev_sample_t_).count();
      if (dt_s > 1e-3) {
        if (cur_cpu && prev_cpu_) {
          const uint64_t d_total = cur_cpu->total_ticks >= prev_cpu_->total_ticks
            ? (cur_cpu->total_ticks - prev_cpu_->total_ticks) : 0;
          const uint64_t d_busy = cur_cpu->busy_ticks >= prev_cpu_->busy_ticks
            ? (cur_cpu->busy_ticks - prev_cpu_->busy_ticks) : 0;
          if (d_total > 0) {
            const double cpu_pct =
              100.0 * static_cast<double>(d_busy) / static_cast<double>(d_total);
            recordHostSample(
              cpu_pct,
              cur_mem ? cur_mem->used_mb : -1.0,
              cur_mem ? cur_mem->total_mb : 0.0);
          }
        }
        std::vector<NodeTickSample> tick_nodes;
        tick_nodes.reserve(cur_procs.size());
        for (const auto & [pid, label, ticks, rss_mb] : cur_procs) {
          const auto it = prev_pid_ticks_.find(pid);
          if (it == prev_pid_ticks_.end() || ticks < it->second) {continue;}
          const double cpu_sec = static_cast<double>(ticks - it->second) / clk_tck_;
          const double cpu_pct_1core = 100.0 * cpu_sec / dt_s;
          tick_nodes.push_back({label, cpu_pct_1core, rss_mb});
        }
        if (!tick_nodes.empty()) {
          recordProcessCpuSample(tick_nodes);
        }
      }
    }
    if (gpu_sample) {
      recordGpuSample(*gpu_sample);
    } else if (gpu_failed) {
      markGpuUnavailable();
    }

    prev_sample_t_ = now_t;
    prev_cpu_ = cur_cpu;
    prev_pid_ticks_ = std::move(cur_pid_ticks);
    have_prev_sample_ = true;
  }

  std::string json() const
  {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<std::pair<std::string, const NodeStats *>> sorted_nodes;
    sorted_nodes.reserve(nodes_.size());
    for (const auto & kv : nodes_) {
      sorted_nodes.emplace_back(kv.first, &kv.second);
    }
    std::sort(
      sorted_nodes.begin(), sorted_nodes.end(),
      [](const auto & a, const auto & b) {
        if (a.second->cpu_pct.mean() != b.second->cpu_pct.mean()) {
          return a.second->cpu_pct.mean() > b.second->cpu_pct.mean();
        }
        return a.first < b.first;
      });

    const auto nadir_p95 = nadir_frame_ms_.percentile(0.95);
    const std::string headroom_p95 = (nadir_p95 && nadir_budget_ms_ > 0.0)
      ? jsonNumber((1.0 - (*nadir_p95 / nadir_budget_ms_)) * 100.0)
      : std::string("null");

    std::ostringstream out;
    out << "{\n"
        << "    \"definition_version\": \"resource_headroom_v1\",\n"
        << "    \"sample_period_s\": " << jsonNumber(sample_period_s_) << ",\n"
        << "    \"samples\": " << system_samples_ << ",\n"
        << "    \"host\": {\n"
        << "      \"cpu_cores\": " << cpu_cores_ << ",\n"
        << "      \"cpu_pct\": " << host_cpu_pct_.statsJson() << ",\n"
        << "      \"mem_used_mb\": " << host_mem_used_mb_.meanMaxJson() << ",\n"
        << "      \"mem_total_mb\": "
        << (host_mem_total_mb_ > 0.0 ? jsonNumber(host_mem_total_mb_) : "null") << "\n"
        << "    },\n"
        << "    \"gpu\": {\n"
        << "      \"available\": " << jsonBool(gpu_available_) << ",\n"
        << "      \"source\": " << jsonString(gpu_source_) << ",\n"
        << "      \"name\": " << (gpu_name_.empty() ? std::string("null") : jsonString(gpu_name_)) << ",\n"
        << "      \"samples\": " << gpu_samples_ << ",\n"
        << "      \"util_pct\": " << gpu_util_pct_.statsJson() << ",\n"
        << "      \"mem_util_pct\": " << gpu_mem_util_pct_.statsJson() << ",\n"
        << "      \"mem_used_mb\": " << gpu_mem_used_mb_.meanMaxJson() << ",\n"
        << "      \"mem_total_mb\": "
        << (gpu_mem_total_mb_ > 0.0 ? jsonNumber(gpu_mem_total_mb_) : "null") << "\n"
        << "    },\n"
        << "    \"sim_pgid\": {\n"
        << "      \"pgid\": " << target_pgid_ << ",\n"
        << "      \"cpu_pct_1core\": " << sim_pgid_cpu_1core_.statsJson() << ",\n"
        << "      \"cpu_pct_host\": " << sim_pgid_cpu_host_.statsJson() << ",\n"
        << "      \"rss_mb_max\": "
        << (have_sim_pgid_rss_ ? jsonNumber(sim_pgid_rss_mb_max_) : "null") << "\n"
        << "    },\n"
        << "    \"nodes\": [";
    for (size_t i = 0; i < sorted_nodes.size(); ++i) {
      const auto & [name, st] = sorted_nodes[i];
      if (i > 0) {out << ", ";}
      const auto p95 = st->cpu_pct.percentile(0.95);
      out << "{\"name\": " << jsonString(name)
          << ", \"samples\": " << st->cpu_pct.count()
          << ", \"cpu_pct_mean\": " << (st->cpu_pct.count() > 0 ? jsonNumber(st->cpu_pct.mean()) : "null")
          << ", \"cpu_pct_p95\": " << (p95 ? jsonNumber(*p95) : "null")
          << ", \"cpu_pct_max\": " << (st->cpu_pct.count() > 0 ? jsonNumber(st->cpu_pct.max()) : "null")
          << ", \"rss_mb_max\": " << (st->have_rss ? jsonNumber(st->rss_mb_max) : "null")
          << "}";
    }
    out << "],\n"
        << "    \"perception_timing\": {\n"
        << "      \"nadir_projection\": {\n"
        << "        \"frames\": " << nadir_frame_ms_.count() << ",\n"
        << "        \"budget_ms\": " << jsonNumber(nadir_budget_ms_) << ",\n"
        << "        \"over_budget_frames\": " << nadir_over_budget_ << ",\n"
        << "        \"headroom_pct_at_p95\": " << headroom_p95 << ",\n"
        << "        \"frame_wall_ms\": " << nadir_frame_ms_.statsJson(true) << "\n"
        << "      },\n"
        << "      \"map_adapter\": {\n"
        << "        \"ticks\": " << map_total_ms_.count() << ",\n"
        << "        \"rebuild_ms\": " << map_rebuild_ms_.statsJson() << ",\n"
        << "        \"publish_ms\": " << map_publish_ms_.statsJson() << ",\n"
        << "        \"total_ms\": " << map_total_ms_.statsJson() << "\n"
        << "      }\n"
        << "    }\n"
        << "  }";
    return out.str();
  }

private:
  struct NodeStats
  {
    ScalarSeries cpu_pct;
    double rss_mb_max{0.0};
    bool have_rss{false};
  };

  static std::optional<std::string> readTextFile(const std::string & path)
  {
    std::ifstream in(path, std::ios::in | std::ios::binary);
    if (!in) {return std::nullopt;}
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
  }

  static std::optional<std::string> runCommandCapture(const char * cmd)
  {
    FILE * pipe = ::popen(cmd, "r");
    if (!pipe) {return std::nullopt;}
    std::string out;
    char buf[256];
    while (std::fgets(buf, sizeof(buf), pipe) != nullptr) {
      out += buf;
    }
    const int rc = ::pclose(pipe);
    if (rc != 0 || out.empty()) {return std::nullopt;}
    return out;
  }

  mutable std::mutex mu_;
  double sample_period_s_{1.0};
  int cpu_cores_{1};
  double clk_tck_{100.0};
  double page_size_bytes_{4096.0};
  int target_pgid_{0};

  size_t system_samples_{0};
  ScalarSeries host_cpu_pct_;
  ScalarSeries host_mem_used_mb_;
  double host_mem_total_mb_{0.0};

  bool gpu_available_{false};
  std::string gpu_source_{"unavailable"};
  std::string gpu_name_;
  size_t gpu_samples_{0};
  ScalarSeries gpu_util_pct_;
  ScalarSeries gpu_mem_util_pct_;
  ScalarSeries gpu_mem_used_mb_;
  double gpu_mem_total_mb_{0.0};

  ScalarSeries sim_pgid_cpu_1core_;
  ScalarSeries sim_pgid_cpu_host_;
  double sim_pgid_rss_mb_max_{0.0};
  bool have_sim_pgid_rss_{false};
  std::map<std::string, NodeStats> nodes_;

  ScalarSeries nadir_frame_ms_;
  double nadir_budget_ms_{100.0};
  size_t nadir_over_budget_{0};
  ScalarSeries map_rebuild_ms_;
  ScalarSeries map_publish_ms_;
  ScalarSeries map_total_ms_;

  // 采样器线程单写状态（仅 sampleSystemOnce 访问）
  bool have_prev_sample_{false};
  std::chrono::steady_clock::time_point prev_sample_t_;
  std::optional<ProcStatCpu> prev_cpu_;
  std::unordered_map<int, uint64_t> prev_pid_ticks_;
  int gpu_consecutive_failures_{0};
  bool gpu_ever_ok_{false};
  bool gpu_disabled_{false};
};

}  // namespace agc_task

#endif  // AGC_TASK_RESOURCE_METRICS_HPP_
