// nadir_track_filter —— 跨帧障碍实例关联 + MAD 稳健形状平滑（纯逻辑，零 ROS 依赖）。
// 将 tracks / ids / shape windows 收拢为单一 Entry 向量，从类型上消除平行数组错位越界风险。

#ifndef AGC_PERCEPTION__NADIR_TRACK_FILTER_HPP_
#define AGC_PERCEPTION__NADIR_TRACK_FILTER_HPP_

#include <algorithm>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "agc_perception/nadir_geometry.hpp"
#include "agc_perception/track_association.hpp"

namespace agc_perception
{

struct NadirTrackFilterConfig
{
  double gate_m{2.5};
  int window_n{10};
  double mad_k{3.0};
  int max_misses{15};
};

struct FilteredObstacleTrack
{
  std::string id;
  double obs_cx{0.0};
  double obs_cy{0.0};
  TrackState state;
};

struct NadirTrackFrameResult
{
  std::vector<FilteredObstacleTrack> published;
  std::unordered_map<int, std::string> label_to_id;
  int rejected_this_frame{0};
};

class NadirTrackFilter
{
public:
  struct Entry
  {
    std::string id;
    TrackState state;
    ShapeWindow window;
  };

  explicit NadirTrackFilter(const NadirTrackFilterConfig & cfg = {})
  : cfg_(cfg)
  {
  }

  void configure(const NadirTrackFilterConfig & cfg)
  {
    cfg_ = cfg;
  }

  void reset()
  {
    entries_.clear();
    next_id_ = 0;
    rejected_total_ = 0;
  }

  NadirTrackFrameResult update(
    const std::vector<Obb> & obbs,
    const std::vector<int> & obb_labels,
    int min_area_px)
  {
    NadirTrackFrameResult res;

    std::vector<std::pair<double, double>> obs;
    obs.reserve(obbs.size());
    for (const auto & o : obbs) {
      if (o.sx <= 0.0 || o.sy <= 0.0 || o.area_px < min_area_px) {continue;}
      obs.emplace_back(o.cx, o.cy);
    }

    std::vector<TrackState> prev_states;
    prev_states.reserve(entries_.size());
    for (const auto & e : entries_) {
      prev_states.push_back(e.state);
    }
    const auto assoc = associateNearest(obs, prev_states, cfg_.gate_m);

    std::vector<Entry> next_entries;
    next_entries.reserve(obs.size() + entries_.size());
    std::vector<bool> track_seen(entries_.size(), false);
    res.published.reserve(obs.size());

    const size_t max_window = static_cast<size_t>(std::max(1, cfg_.window_n));
    size_t oi = 0;
    for (const auto & o : obbs) {
      if (o.sx <= 0.0 || o.sy <= 0.0 || o.area_px < min_area_px) {continue;}
      const auto & a = assoc[oi];
      const size_t cur_oi = oi;
      ++oi;

      Entry next;
      const double obs_sz = std::max(0.0, o.z_max - o.z_min);
      const double obs_zc = 0.5 * (o.z_min + o.z_max);
      if (a.index >= 0) {
        const size_t idx = static_cast<size_t>(a.index);
        next.id = entries_[idx].id;
        next.state = entries_[idx].state;
        next.window = entries_[idx].window;
        next.state.hits += 1;
        next.state.misses = 0;
        next.state.x = o.cx;
        next.state.y = o.cy;

        next.window.sx.push_back(o.sx);
        next.window.sy.push_back(o.sy);
        next.window.sz.push_back(obs_sz);
        next.window.zc.push_back(obs_zc);
        next.window.yaw.push_back(o.yaw);
        for (auto * v : {
            &next.window.sx, &next.window.sy, &next.window.sz,
            &next.window.zc, &next.window.yaw})
        {
          if (v->size() > max_window) {v->erase(v->begin());}
        }
        const auto esx = robustEstimate(next.window.sx, cfg_.mad_k);
        const auto esy = robustEstimate(next.window.sy, cfg_.mad_k);
        const auto esz = robustEstimate(next.window.sz, cfg_.mad_k);
        const auto ezc = robustEstimate(next.window.zc, cfg_.mad_k);
        const auto eyaw = robustEstimateAngle(next.window.yaw, cfg_.mad_k, entries_[idx].state.yaw);
        next.state.sx = esx.median;
        next.state.sy = esy.median;
        next.state.sz = esz.median;
        next.state.zc = ezc.median;
        next.state.yaw = eyaw.median;
        res.rejected_this_frame += esx.rejected;
        rejected_total_ += esx.rejected;
        track_seen[idx] = true;
      } else {
        next.id = "nadir_" + std::to_string(next_id_++);
        next.state.x = o.cx;
        next.state.y = o.cy;
        next.state.sx = o.sx;
        next.state.sy = o.sy;
        next.state.sz = obs_sz;
        next.state.zc = obs_zc;
        next.state.yaw = o.yaw;
        next.state.hits = 1;
        next.state.misses = 0;
        next.window.sx.push_back(o.sx);
        next.window.sy.push_back(o.sy);
        next.window.sz.push_back(obs_sz);
        next.window.zc.push_back(obs_zc);
        next.window.yaw.push_back(o.yaw);
      }

      if (cur_oi < obb_labels.size()) {
        res.label_to_id[obb_labels[cur_oi]] = next.id;
      }
      res.published.push_back(FilteredObstacleTrack{next.id, o.cx, o.cy, next.state});
      next_entries.push_back(std::move(next));
    }

    for (size_t j = 0; j < entries_.size(); ++j) {
      if (track_seen[j]) {continue;}
      Entry carried = entries_[j];
      carried.state.misses += 1;
      if (carried.state.misses > cfg_.max_misses) {continue;}
      next_entries.push_back(std::move(carried));
    }

    entries_ = std::move(next_entries);
    return res;
  }

  size_t activeCount() const {return entries_.size();}
  int rejectedTotal() const {return rejected_total_;}
  const std::vector<Entry> & entries() const {return entries_;}

private:
  NadirTrackFilterConfig cfg_;
  std::vector<Entry> entries_;
  int next_id_{0};
  int rejected_total_{0};
};

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__NADIR_TRACK_FILTER_HPP_
