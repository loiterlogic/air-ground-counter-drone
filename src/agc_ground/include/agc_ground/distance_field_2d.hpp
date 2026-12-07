// distance_field_2d —— 二维欧氏距离场（纯逻辑，不 include ROS）。
// 但规划器**不能**直接 include 感知包的头文件：包边界 ② 禁止业务库互链。
// 见 ADR-0020、ADR-0035。

#ifndef AGC_GROUND__DISTANCE_FIELD_2D_HPP_
#define AGC_GROUND__DISTANCE_FIELD_2D_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "agc_ground/occupancy_grid_view.hpp"
#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

// 无种子哨兵。
//
// **为什么不用 `DBL_MAX`**：`DBL_MAX + q²` 仍是 `DBL_MAX`，`DBL_MAX − DBL_MAX = 0`，
// 靠浮点溢出「恰好不发生」不该是正确性的前提。有界哨兵让这个失效模式不可达。
// （`inflation_field.hpp` 的 `kSeedInf` 是同一论证。）
constexpr double kDistSeedInf = 1e18;
constexpr double kDistNoSeedThreshold = 5e17;

// Felzenszwalb 一维平方距离变换（原地）。
struct DistanceTransformScratch
{
  std::vector<int> sites;
  std::vector<double> breaks;
  std::vector<double> values;
};

inline void distanceTransform1D(std::vector<double> & f, DistanceTransformScratch & scratch)
{
  const int n = static_cast<int>(f.size());
  if (n <= 0) {return;}
  auto & v = scratch.sites;
  auto & z = scratch.breaks;
  v.resize(static_cast<size_t>(n));
  z.resize(static_cast<size_t>(n) + 1);

  int k = 0;
  v[0] = 0;
  z[0] = -std::numeric_limits<double>::infinity();
  z[1] = std::numeric_limits<double>::infinity();

  for (int q = 1; q < n; ++q) {
    double s = 0.0;
    while (true) {
      const int vk = v[static_cast<size_t>(k)];
      const double denom = 2.0 * static_cast<double>(q) - 2.0 * static_cast<double>(vk);
      s = ((f[static_cast<size_t>(q)] + static_cast<double>(q) * q) -
        (f[static_cast<size_t>(vk)] + static_cast<double>(vk) * vk)) / denom;
      if (k > 0 && s <= z[static_cast<size_t>(k)]) {
        --k;
      } else {
        break;
      }
    }
    ++k;
    v[static_cast<size_t>(k)] = q;
    z[static_cast<size_t>(k)] = s;
    z[static_cast<size_t>(k) + 1] = std::numeric_limits<double>::infinity();
  }

  k = 0;
  auto & out = scratch.values;
  out.resize(static_cast<size_t>(n));
  for (int q = 0; q < n; ++q) {
    while (z[static_cast<size_t>(k) + 1] < static_cast<double>(q)) {++k;}
    const double dq = static_cast<double>(q) - static_cast<double>(v[static_cast<size_t>(k)]);
    out[static_cast<size_t>(q)] = dq * dq + f[static_cast<size_t>(v[static_cast<size_t>(k)])];
  }
  f.swap(out);
}

// 自由格到占据轮廓的欧氏距离（米）。与占据格共边的未知格进入离障代价，
// 使搜索避开障碍旁不确定的边缘。孤立未知区和膨胀档 1–99 不作为种子。
class DistanceField2D
{
public:
  void build(const GridView & g)
  {
    width_ = 0;
    height_ = 0;
    resolution_ = 0.0;
    origin_x_ = 0.0;
    origin_y_ = 0.0;
    dist_m_.clear();
    raw_dist_m_.clear();
    if (!gridGeometryOk(g)) {return;}

    width_ = g.width;
    height_ = g.height;
    resolution_ = g.resolution;
    origin_x_ = g.origin_x;
    origin_y_ = g.origin_y;

    const size_t n = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    std::vector<double> grid(n, kDistSeedInf);
    std::vector<uint8_t> is_free(n, 0);
    for (int iy = 0; iy < height_; ++iy) {
      for (int ix = 0; ix < width_; ++ix) {
        const size_t idx = static_cast<size_t>(iy) * static_cast<size_t>(width_) +
          static_cast<size_t>(ix);
        const CellBand b = classifyPlanningCell(g.cells[idx]);
        const bool unknown_obstacle_edge = b == CellBand::kUnknown &&
          (cellBandAt(g, ix - 1, iy) == CellBand::kLethal ||
          cellBandAt(g, ix + 1, iy) == CellBand::kLethal ||
          cellBandAt(g, ix, iy - 1) == CellBand::kLethal ||
          cellBandAt(g, ix, iy + 1) == CellBand::kLethal);
        if (b == CellBand::kLethal || unknown_obstacle_edge) {
          grid[idx] = 0.0;                 // 种子
        } else if (b == CellBand::kFree) {
          is_free[idx] = 1;                // 可查询
        }
      }
    }

    // 两遍可分离：先逐列（竖直），再逐行（水平）。第二遍必须用第一遍的结果。
    std::vector<double> line;
    line.reserve(static_cast<size_t>(std::max(width_, height_)));
    DistanceTransformScratch scratch;

    for (int ix = 0; ix < width_; ++ix) {
      line.resize(static_cast<size_t>(height_));
      for (int iy = 0; iy < height_; ++iy) {
        line[static_cast<size_t>(iy)] =
          grid[static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix)];
      }
      distanceTransform1D(line, scratch);
      for (int iy = 0; iy < height_; ++iy) {
        grid[static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix)] =
          line[static_cast<size_t>(iy)];
      }
    }
    for (int iy = 0; iy < height_; ++iy) {
      line.resize(static_cast<size_t>(width_));
      for (int ix = 0; ix < width_; ++ix) {
        line[static_cast<size_t>(ix)] =
          grid[static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix)];
      }
      distanceTransform1D(line, scratch);
      for (int ix = 0; ix < width_; ++ix) {
        grid[static_cast<size_t>(iy) * static_cast<size_t>(width_) + static_cast<size_t>(ix)] =
          line[static_cast<size_t>(ix)];
      }
    }

    // 转成米制；`dist_m_` 仅在纯自由格保留距离（优化器防推入代价带/内切环），
    // `raw_dist_m_` 在全图保留到种子的距离，定向 footprint 代价在膨胀档内也有梯度。
    dist_m_.assign(n, 0.0f);
    raw_dist_m_.assign(n, 0.0f);
    for (size_t i = 0; i < n; ++i) {
      const float d_raw = (grid[i] >= kDistNoSeedThreshold)
        ? std::numeric_limits<float>::infinity()
        : static_cast<float>(resolution_ * std::sqrt(grid[i]));
      raw_dist_m_[i] = d_raw;
      dist_m_[i] = is_free[i] ? d_raw : 0.0f;
    }
    built_ = true;
  }

  bool valid() const {return built_ && width_ > 0 && height_ > 0;}
  int width() const {return width_;}
  int height() const {return height_;}
  double resolution() const {return resolution_;}

  // 世界坐标处的离障距离（m）。地图外 / 非自由格 → 0（视为贴障）。
  double distanceAt(double x, double y) const
  {
    if (!valid()) {return 0.0;}
    const double fx = (x - origin_x_) / resolution_;
    const double fy = (y - origin_y_) / resolution_;
    if (!std::isfinite(fx) || !std::isfinite(fy)) {return 0.0;}
    const int ix = static_cast<int>(std::floor(fx));
    const int iy = static_cast<int>(std::floor(fy));
    if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {return 0.0;}
    const float d = dist_m_[static_cast<size_t>(iy) * static_cast<size_t>(width_) +
      static_cast<size_t>(ix)];
    return static_cast<double>(d);
  }

  // **双线性插值**的离障距离。只给**优化器的代价项**用，不给硬判据 / 搜索代价用。
  //
  // 为什么要它：EDT 的查表值按**格**量化（格内常量），于是代价函数对位置的数值
  // 梯度在格内几乎处处为 0 —— 优化器的离障项因此推不动路径（实测 `stopped_reason`
  // 恒为 `no_improvement`，路径一步没动）。插值把「离障」变成位置的连续函数，
  // 曲率 / 平滑项的梯度照旧（它们本来解析）。
  //
  // 边界情形如实处理（不引入乐观）：
  // * 非自由格的值是 0（= 贴障），参与插值 ⇒ 靠近不可压档时净空连续下降；
  // * 全图无种子（`inf`）时返回 `inf`；只有部分邻居无种子时按邻居的最大有限值处理，
  //   这样「自由格贴着非自由格」的过渡仍是单调的、不会凭空造出净空。
  double smoothDistanceAt(double x, double y) const
  {
    if (!valid()) {return 0.0;}
    const double fx = (x - origin_x_) / resolution_;
    const double fy = (y - origin_y_) / resolution_;
    if (!std::isfinite(fx) || !std::isfinite(fy)) {return 0.0;}
    const int ix = static_cast<int>(std::floor(fx));
    const int iy = static_cast<int>(std::floor(fy));
    if (ix < -1 || iy < -1 || ix > width_ || iy > height_) {return 0.0;}
    const double tx = fx - static_cast<double>(ix);
    const double ty = fy - static_cast<double>(iy);
    // `ok` = 该邻居是**图内且有限**的距离值。图外按 0（贴障，保守方向）参与插值；
    // 图内无种子（`inf`）才交给下面的 `finite_max` 兜底。
    auto at = [&](int cx, int cy, bool * ok) {
        if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {
          *ok = true;      // 图外 = 阻挡
          return 0.0;
        }
        const double v = static_cast<double>(
          dist_m_[static_cast<size_t>(cy) * static_cast<size_t>(width_) + static_cast<size_t>(cx)]);
        *ok = std::isfinite(v);
        return v;
      };
    bool ok00 = false, ok10 = false, ok01 = false, ok11 = false;
    double v00 = at(ix, iy, &ok00);
    const double v10 = at(ix + 1, iy, &ok10);
    const double v01 = at(ix, iy + 1, &ok01);
    const double v11 = at(ix + 1, iy + 1, &ok11);
    if (!ok00 && !ok10 && !ok01 && !ok11) {
      return std::numeric_limits<double>::infinity();
    }
    // inf 邻居替换为「其余有限邻居的最大值」（仍会被 0 邻居主导），不做乐观外插。
    double finite_max = 0.0;
    for (double v : {v00, v10, v01, v11}) {
      if (std::isfinite(v)) {finite_max = std::max(finite_max, v);}
    }
    auto fix = [&](double v, bool ok) {return ok ? v : finite_max;};
    v00 = fix(v00, ok00);
    const double a = fix(v10, ok10);
    const double b = fix(v01, ok01);
    const double c = fix(v11, ok11);
    return v00 * (1.0 - tx) * (1.0 - ty) + a * tx * (1.0 - ty) +
           b * (1.0 - tx) * ty + c * tx * ty;
  }

  // 格心对齐的双线性插值距离，保留膨胀档到占据轮廓的净空梯度。
  double smoothRawDistanceAt(double x, double y) const
  {
    if (!valid()) {return 0.0;}
    const double fx = (x - origin_x_) / resolution_ - 0.5;
    const double fy = (y - origin_y_) / resolution_ - 0.5;
    if (!std::isfinite(fx) || !std::isfinite(fy)) {return 0.0;}
    const int ix = static_cast<int>(std::floor(fx));
    const int iy = static_cast<int>(std::floor(fy));
    if (ix < -1 || iy < -1 || ix > width_ || iy > height_) {return 0.0;}
    const double tx = fx - static_cast<double>(ix);
    const double ty = fy - static_cast<double>(iy);
    auto at = [&](int cx, int cy, bool * ok) {
        if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {
          *ok = true;
          return 0.0;
        }
        const double v = static_cast<double>(
          raw_dist_m_[static_cast<size_t>(cy) * static_cast<size_t>(width_) +
          static_cast<size_t>(cx)]);
        *ok = std::isfinite(v);
        return v;
      };
    bool ok00 = false, ok10 = false, ok01 = false, ok11 = false;
    const double v00 = at(ix, iy, &ok00);
    const double v10 = at(ix + 1, iy, &ok10);
    const double v01 = at(ix, iy + 1, &ok01);
    const double v11 = at(ix + 1, iy + 1, &ok11);
    if (!ok00 && !ok10 && !ok01 && !ok11) {
      return std::numeric_limits<double>::infinity();
    }
    double finite_max = 0.0;
    for (double v : {v00, v10, v01, v11}) {
      if (std::isfinite(v)) {finite_max = std::max(finite_max, v);}
    }
    auto fix = [&](double v, bool ok) {return ok ? v : finite_max;};
    return fix(v00, ok00) * (1.0 - tx) * (1.0 - ty) +
           fix(v10, ok10) * tx * (1.0 - ty) +
           fix(v01, ok01) * (1.0 - tx) * ty +
           fix(v11, ok11) * tx * ty;
  }

  // 离障距离对位置的梯度（有限差分，单位 m/m）。
  //
  // **为什么用中心差分而不是解析**：EDT 的解析梯度要额外存一张「最近种子索引」表，
  // 内存翻倍；而优化器只需要方向，中心差分的精度足够。步长取半格：更细会落在同一个
  // 格上得到 0 梯度，更粗会跨越障碍。
  void distanceGradient(double x, double y, double * gx, double * gy) const
  {
    *gx = 0.0;
    *gy = 0.0;
    if (!valid()) {return;}
    const double h = std::max(resolution_ * 0.5, 1e-3);
    const double dpx = distanceAt(x + h, y);
    const double dmx = distanceAt(x - h, y);
    const double dpy = distanceAt(x, y + h);
    const double dmy = distanceAt(x, y - h);
    if (std::isfinite(dpx) && std::isfinite(dmx)) {*gx = (dpx - dmx) / (2.0 * h);}
    if (std::isfinite(dpy) && std::isfinite(dmy)) {*gy = (dpy - dmy) / (2.0 * h);}
    // 归一化：只保留方向，量级由代价函数自己定。
    const double n = std::hypot(*gx, *gy);
    if (n > 1e-9) {
      *gx /= n;
      *gy /= n;
    }
  }

private:
  bool built_{false};
  int width_{0};
  int height_{0};
  double resolution_{0.0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  std::vector<float> dist_m_;
  std::vector<float> raw_dist_m_;
};

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__DISTANCE_FIELD_2D_HPP_
