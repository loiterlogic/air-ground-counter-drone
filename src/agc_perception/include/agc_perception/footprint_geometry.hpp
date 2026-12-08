// footprint_geometry —— 相机地面画幅与遮挡阴影的**纯几何**判定（不依赖 OpenCV / ROS）。
// 为什么单独成头**：`nadir_geometry.hpp` 引入了 OpenCV（像素反投影、连通域聚合）。
// 见 ADR-0018。

#ifndef AGC_PERCEPTION__FOOTPRINT_GEOMETRY_HPP_
#define AGC_PERCEPTION__FOOTPRINT_GEOMETRY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>

#include "agc_perception/camera_geometry.hpp"
#include "agc_perception/multi_res_grid.hpp"

namespace agc_perception
{

// 相机地面画幅：**由相机世界位姿 + 内参投影出的四边形**（凸，可能梯形）。
//
// `corners` 顺序固定为图像四角：左上、右上、右下、左下（见 imageCorners），
// 沿多边形边界绕行。退化（任一角投影不到地面 / 面积为 0）时 valid=false。
struct GroundFootprint
{
  // 图像四角投影到地面的点（world，z=0）。
  Vec3 corners[4];
  // 画幅的**形心**（四角平均）。注意：倾斜时它不等于光轴落点，也不等于机体位置。
  Vec3 centroid;
  // 沿 +x / +y 的半宽（**仅诊断与等轴兼容用**：轴对齐时的半宽；倾斜时是包围盒半宽）。
  double half_x{0.0};
  double half_y{0.0};
  double area{0.0};
  bool valid{false};

  // 轴对齐近似：只在 yaw≈0 且 roll=pitch≈0 时才有意义（保留给既有单测与诊断）。
  bool isSquare(double tol_ratio = 0.02) const
  {
    if (!valid || half_x <= 0.0) {return false;}
    return std::fabs(half_x - half_y) / half_x <= tol_ratio;
  }
};

// 图像四角（像素坐标）：左上、右上、右下、左下。
//
// 取**主点 ± 半幅**，而不是 `[0, w−1]`：这样正下视无倾斜时半宽恰好等于
// `H·(w/2)/fx`，与 `GSD = H/f` 恒等式逐字一致（既有单测与文档都钉这个数）。
// `[0, w−1]` 会引入半个像素的偏差（575.5 vs 576），让恒等式悄悄失真 ——
// 半像素是光栅约定，不是几何事实。
inline void imageCorners(const CamIntrinsics & k, int img_w, int img_h, double u[4], double v[4])
{
  const double hw = 0.5 * static_cast<double>(img_w);
  const double hh = 0.5 * static_cast<double>(img_h);
  u[0] = k.cx - hw;  v[0] = k.cy - hh;
  u[1] = k.cx + hw;  v[1] = k.cy - hh;
  u[2] = k.cx + hw;  v[2] = k.cy + hh;
  u[3] = k.cx - hw;  v[3] = k.cy + hh;
}

// 由相机位姿 + 内参 + 图像宽高算地面画幅（**带姿态**）。
//
// 恒等式（正下视透视，地面与像面平行）：`GSD = H/f` ⇒ 地面半宽 = `H·(width/2)/fx`。
// **为什么从内参推导而不是写死 hfov**：`camera_info` 是相机自己报的，换机型 / 改分辨率
// 会自动跟随；写死 `hfov` 会与 SDF **静默漂移**（地图边界悄悄变错，没人会发现）。
//
// 高度/内参非法时返回 invalid —— **不**退回猜测值：
// 猜出来的边界会让"看不见"与"看得见"混淆，那是安全问题，不是精度问题。
inline GroundFootprint footprintFromCamera(
  const CamPose & pose, const CamIntrinsics & k, int img_w, int img_h)
{
  GroundFootprint out;
  if (img_w <= 0 || img_h <= 0) {return out;}
  if (!(k.fx > 0.0) || !(k.fy > 0.0) || !std::isfinite(k.fx) || !std::isfinite(k.fy)) {
    return out;
  }
  if (!quatUnit(pose.body_q)) {return out;}
  const Vec3 cam_origin = cameraWorldOrigin(pose);
  if (!(cam_origin.z > 0.0) || !std::isfinite(cam_origin.z)) {return out;}

  double u[4], v[4];
  imageCorners(k, img_w, img_h, u, v);
  double xmin = std::numeric_limits<double>::infinity(), xmax = -xmin;
  double ymin = xmin, ymax = -xmin;
  for (int i = 0; i < 4; ++i) {
    Vec3 p;
    if (!pixelToGround(k, u[i], v[i], pose, p)) {return out;}
    out.corners[i] = p;
    xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
    ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
  }
  // 多边形面积（鞋带公式，取绝对值）；退化（三点共线等）视为无效。
  double a2 = 0.0;
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    a2 += out.corners[i].x * out.corners[j].y - out.corners[j].x * out.corners[i].y;
  }
  out.area = std::fabs(a2) * 0.5;
  if (!(out.area > 1e-9) || !std::isfinite(out.area)) {return out;}
  out.centroid = {
    0.25 * (out.corners[0].x + out.corners[1].x + out.corners[2].x + out.corners[3].x),
    0.25 * (out.corners[0].y + out.corners[1].y + out.corners[2].y + out.corners[3].y),
    0.0};
  out.half_x = 0.5 * (xmax - xmin);
  out.half_y = 0.5 * (ymax - ymin);
  out.valid = std::isfinite(out.half_x) && std::isfinite(out.half_y) &&
    out.half_x > 0.0 && out.half_y > 0.0;
  return out;
}

// 画幅**合理性**判定：几何画幅在姿态正常时不应远超正下视口径。
//
// **为什么需要**：过渡段（无人机大幅前倾追赶目标）画幅算出过
// `123.9 x 188.2 m`、以及 `0.0 x 0.0`。前者是俯仰约 18° 时四角投影发散的结果，
// 后者是投影退化的结果 —— 两者都让"视场边界"这个前提失效。
// 此时**不应**继续用它去圈定负证据或边缘区：那不是"看得更广"，而是几何已不可信。
//
// 判据：包围盒半宽不得超过正下视半宽的 `max_ratio` 倍。
// 取 1.6：正常悬停（1–2° 倾斜）时比值约 1.10–1.15，留足余量；
// 而 18° 前倾时比值可达 4 倍以上，会被明确拦下。
constexpr double kFootprintMaxTiltRatio = 1.6;

inline bool footprintPlausible(
  const GroundFootprint & fp, double cam_height_m, double focal_px, int img_w,
  double max_ratio = kFootprintMaxTiltRatio)
{
  if (!fp.valid) {return false;}
  if (!(cam_height_m > 0.0) || !(focal_px > 0.0) || img_w <= 0) {return false;}
  const double base = cam_height_m * (static_cast<double>(img_w) / 2.0) / focal_px;
  if (!(base > 0.0) || !std::isfinite(base)) {return false;}
  const double m = std::max(fp.half_x, fp.half_y);
  if (!std::isfinite(m) || m <= 0.0) {return false;}
  return m <= max_ratio * base;
}

// 轴对齐退化入口：只有"相机严格正下视、无 yaw"时才有唯一含义。
// 保留它是为了让**单测与诊断**能在不构造四元数的情况下验算 GSD 恒等式；
// 生产路径必须用带位姿的重载（`map_adapter` 只用带位姿的）。
inline GroundFootprint footprintFromCamera(
  double cam_height_m, double fx, double fy, int img_w, int img_h)
{
  CamPose pose;
  pose.body_pos = {0.0, 0.0, cam_height_m};
  pose.body_q = Quat{};
  CamIntrinsics k;
  k.fx = fx;
  k.fy = fy;
  k.cx = (img_w - 1) * 0.5;
  k.cy = (img_h - 1) * 0.5;
  return footprintFromCamera(pose, k, img_w, img_h);
}

// 点到线段的距离（2D）。
inline double pointSegmentDistance(
  double px, double py, double ax, double ay, double bx, double by)
{
  const double vx = bx - ax, vy = by - ay;
  const double wx = px - ax, wy = py - ay;
  const double len2 = vx * vx + vy * vy;
  double t = (len2 > 1e-18) ? (wx * vx + wy * vy) / len2 : 0.0;
  t = std::min(1.0, std::max(0.0, t));
  return std::hypot(px - (ax + t * vx), py - (ay + t * vy));
}

// 点是否在画幅多边形内（凸四边形：所有边同号即在内）。
inline bool footprintContains(const GroundFootprint & fp, double x, double y)
{
  if (!fp.valid) {return false;}
  int pos = 0, neg = 0;
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    const double ex = fp.corners[j].x - fp.corners[i].x;
    const double ey = fp.corners[j].y - fp.corners[i].y;
    const double c = ex * (y - fp.corners[i].y) - ey * (x - fp.corners[i].x);
    if (c > 1e-12) {++pos;} else if (c < -1e-12) {++neg;}
  }
  return pos == 0 || neg == 0;
}

// 从画幅**形心**沿方向 (dx,dy) 走到画幅边界的距离（m）。
//
// 与旧实现的差异：旧版假设轴对齐矩形、从相机地面投影出发。倾斜时那个边界根本不是
// 视场边界（真实视场是梯形），射线会射到画幅外或提前停住。
// 现在用**多边形射线求交**：逐边求交，取最小的正参数。
//
// 方向退化（0,0）或画幅无效时返回 0（调用方据此跳过）。
inline double footprintEdgeDistance(
  const GroundFootprint & fp, double dx, double dy)
{
  if (!fp.valid) {return 0.0;}
  const double len = std::hypot(dx, dy);
  if (!(len > 0.0) || !std::isfinite(len)) {return 0.0;}
  const double ux = dx / len, uy = dy / len;
  const double ox = fp.centroid.x, oy = fp.centroid.y;
  double best = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    const double ax = fp.corners[i].x, ay = fp.corners[i].y;
    const double bx = fp.corners[j].x, by = fp.corners[j].y;
    const double ex = bx - ax, ey = by - ay;
    // 解 o + t·u = a + s·e
    const double den = ux * ey - uy * ex;
    if (std::fabs(den) < 1e-12) {continue;}      // 平行
    const double wx = ax - ox, wy = ay - oy;
    const double t = (wx * ey - wy * ex) / den;
    const double s = (wx * uy - wy * ux) / den;
    if (t > 1e-9 && s >= -1e-9 && s <= 1.0 + 1e-9) {best = std::min(best, t);}
  }
  if (!std::isfinite(best) || best <= 0.0) {return 0.0;}
  return best;
}

// ---------------------------------------------------------------------------------
// 可信测量半径（修正：carve 射程必须有物理上界）
// ---------------------------------------------------------------------------------
//
// **问题**：`footprintFromCamera` 给出的是**几何视场边界**（四角投影的四边形）。
// 它随相机姿态变化：机体悬停时约有 1–2° 倾斜，倾斜把画幅沿该方向拉长
// （ 2° 时 bbox 半宽从 30.0 m 涨到 32.5 m，四角最远 46 m）。
// 若 carve 射到**这个**边界，射线就会穿过"几何上在视场内、但实际测不准"的区域
// —— 后果：911 个真值障碍格被标成 free，其中 **86% 从未进入过任何一帧画幅**；
// 它们距相机 40–50 m，而真实可信半宽只有 30 m。
//
// **判据**：可信半径由**正下视 GSD 恒等式**给出（与姿态无关）：
//   `r_trust = cam_h · (N/2) / f`
// 这就是"地面像素尺寸 = 格宽量级"的半径。超出它，单个像素对应的地面尺寸已大于
// 地图格，射线方向与落点都不可信。
//
// **为什么不用固定常数**：`carve_max_range_m` 是手填值，飞行高度一变就失真
// （与 ADR-0035 (e) 把 `min_area_px` 改成物理量是同一条理由）。
// 这里由**相机自己的高度与内参**派生，自主定高上线后判据自动跟随。
//
// `edge_ratio` 是安全余量：边缘处 GSD 按 `1/cos²` 恶化，取 0.95 表示
// "只信到可信半径的 95%"，把画幅最外圈留给弱证据。
constexpr double kTrustedRadiusRatio = 0.95;

inline double trustedRadius(
  double cam_height_m, double focal_px, int img_w, double edge_ratio = kTrustedRadiusRatio)
{
  if (!(cam_height_m > 0.0) || !std::isfinite(cam_height_m)) {return 0.0;}
  if (!(focal_px > 0.0) || !std::isfinite(focal_px)) {return 0.0;}
  if (img_w <= 0) {return 0.0;}
  const double r = cam_height_m * (static_cast<double>(img_w) / 2.0) / focal_px;
  if (!std::isfinite(r) || r <= 0.0) {return 0.0;}
  const double ratio = std::min(1.0, std::max(0.1, edge_ratio));
  return r * ratio;
}

// 遮挡阴影的**远边**距离（从相机地面投影算起，单位 m）。
//
// 相机高 H、障碍高 h、障碍水平距 d_o ⇒ 阴影远边 = `d_o · H / (H − h)`。
//
// **为什么必须精确算而不是一刀切**（用户否掉了"射线被障碍截断"的第一版）：
// 沿一条射线，遮挡是**三段**的：
//   ① 相机 → d_o          ：可见（障碍前面）
//   ② d_o → d_o·H/(H−h)   ：**真看不见**（阴影区，楼后）
//   ③ d_o·H/(H−h) → 边界  ：**又可见**（视线从楼顶掠过）
// 矮障碍（路缘 0.2 m、矮台 0.5 m）的阴影只有 0.2–0.5 m，后面**应该**标安全；
// 高楼（admin_block 10.55 m）在 15 m 处的阴影到 57.9 m，已超出 30.5 m 边界。
// ⇒ 一刀切会让"能确定安全的"也留成未知，大幅限制规划。
//
// 边界情形：
//   * `h <= 0`（贴地物体）→ 无阴影，返回 `d_o`（后面全可见）；
//   * `h >= H`（障碍与相机同高或更高）→ 阴影无限远，返回 `inf`（后面全看不见）；
//   * `d_o <= 0` → 返回 0。
// 调用方须把 `inf` 当"该方向无可见区"处理。
inline double shadowFarEdge(double cam_height_m, double obstacle_height_m, double obstacle_dist_m)
{
  if (!(obstacle_dist_m > 0.0) || !std::isfinite(obstacle_dist_m)) {return 0.0;}
  if (!(cam_height_m > 0.0) || !std::isfinite(cam_height_m)) {return obstacle_dist_m;}
  const double h = std::max(0.0, obstacle_height_m);
  if (h <= 0.0) {return obstacle_dist_m;}          // 贴地：无阴影
  const double margin = cam_height_m - h;
  if (margin <= 1e-6) {return std::numeric_limits<double>::infinity();}
  return obstacle_dist_m * cam_height_m / margin;
}

// 画幅边缘判定：该地面点到画幅**边界**的距离小于 `(1−edge_ratio)` × 该方向边界距离
// 即视为"边缘区"（用弱负证据）。
// 理由：65° 画幅角处 GSD 恶化 `1/cos² = 5.6×`，那里的"没看到"确实不如中心可信
// —— 但也不该完全不采信。
constexpr double kFootprintEdgeRatio = 0.90;

inline bool isFootprintEdge(
  const GroundFootprint & fp, double dx, double dy, double dist_m,
  double edge_ratio = kFootprintEdgeRatio)
{
  const double edge = footprintEdgeDistance(fp, dx, dy);
  if (!(edge > 0.0)) {return false;}
  return dist_m > edge_ratio * edge;
}

// 判定一个地面点是否落在画幅的**边缘带**内（点到多边形边界的距离 vs 该点方向边界距离）。
// 供"射线终点是否在边缘"这类**已知点**的判定用（旧签名只能沿方向从中心算）。
inline bool isFootprintEdgeAt(
  const GroundFootprint & fp, double x, double y, double edge_ratio = kFootprintEdgeRatio)
{
  if (!fp.valid || !footprintContains(fp, x, y)) {return false;}
  double dmin = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 4; ++i) {
    const int j = (i + 1) % 4;
    dmin = std::min(dmin, pointSegmentDistance(
        x, y, fp.corners[i].x, fp.corners[i].y, fp.corners[j].x, fp.corners[j].y));
  }
  const double dx = x - fp.centroid.x, dy = y - fp.centroid.y;
  const double edge = footprintEdgeDistance(fp, dx, dy);
  if (!(edge > 0.0) || !std::isfinite(dmin)) {return false;}
  // 边缘带宽度 = (1−ratio) × 该方向的画幅半径
  return dmin < (1.0 - edge_ratio) * edge;
}

// ---- 自车遮挡几何和来源判定（ADR-0063）----
//
// 地面车在下视画幅里与障碍无法区分（1.0×0.57 m 的轮廓在 33 m 画幅上约占 200 像素，
// 远大于分割的 `min_area_px`）。排除判据必须用**车体系矩形**而不是圆：
// 车长是宽的两倍，用外接圆会把车头前 0.5 m 的真实障碍也一起挖掉。
//
// 入参是**世界系**车心位姿与车体半长/半宽（含外扩），返回点是否落在车体矩形内。
inline bool insideSelfFootprint(
  double px, double py, double cx, double cy, double yaw,
  double half_length_m, double half_width_m)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double dx = px - cx, dy = py - cy;
  const double u = dx * c + dy * s;      // 车体系纵向
  const double v = -dx * s + dy * c;     // 车体系横向
  return std::fabs(u) <= half_length_m && std::fabs(v) <= half_width_m;
}

// `require_observation=false`：车体已占据细格自身就是证据（ADR-0063 修订）。
// 摄像机没看车时（例如车停在阴影带里），车体之外的细格**仍须**自由观测才允许标记。
//
// `margin_m` 是车体外的**量化与定位误差带**（与规划器 `footprint_margin` 同源）：
// 带内未知格视为车自身的分辨率歧义，不要求自由观测；带内**已知障碍一律否决**。
// 为什么必须有这一圈：0.5 m 粗格 + 0.25 m 细格下，车体边缘那一格「车占一部分、
// 环境未知一部分」，不豁免就永远清不掉，起步门每拍 `start_collision`（实测
// `20261125-custom-0-172227-5781`：81 次等待、0 次搜索、车 0 m）。
inline std::map<uint32_t, uint64_t> markObservedSelfOcclusion(
  std::vector<int8_t> & fine, const MultiResGeometry & geometry,
  const std::vector<size_t> & observed, double cx, double cy, double yaw,
  double half_length_m, double half_width_m, bool require_observation = true,
  double margin_m = 0.0, int8_t positive_threshold = 30)
{
  const auto width = geometry.fine_width;
  const auto height = geometry.fine_height;
  const auto resolution = geometry.fine_resolution;
  const int factor = geometry.factor;
  const int coarse_width = geometry.coarseWidth();
  const int coarse_height = geometry.coarseHeight();
  std::map<uint32_t, uint64_t> candidates;
  if (!geometry.valid() || fine.size() != static_cast<size_t>(width) * height ||
    factor > 8 || coarse_width <= 0 || coarse_height <= 0 ||
    static_cast<uint64_t>(coarse_width) * coarse_height > std::numeric_limits<uint32_t>::max())
  {
    return candidates;
  }

  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double projected_half = (std::fabs(c) + std::fabs(s)) * resolution / 2.0;
  const auto inside = [&](int x, int y) {
      const double dx = geometry.fine_origin_x + (x + 0.5) * resolution - cx;
      const double dy = geometry.fine_origin_y + (y + 0.5) * resolution - cy;
      return std::fabs(dx * c + dy * s) + projected_half <= half_length_m &&
             std::fabs(-dx * s + dy * c) + projected_half <= half_width_m;
    };
  // 误差带：车体矩形向外扩 `margin_m`。带内未知格归属自车（分辨率歧义），
  // 带内**已知障碍照样否决**。`margin_m = 0` 时与 `inside` 等价（要求整细格含角点落在车体内）；
  // `margin_m > 0` 时 `margin_m` 本身已承担半格量化裕量，不再把 `projected_half` 从误差带里重复扣掉，
  // 否则 0.3536 m 误差带在 0.25 m 细格斜角下被压缩到 ~0.18 m，物理车尾跨入的粗格会被差 1–2 cm 否决。
  const double band_margin = std::max(0.0, margin_m);
  const double band_corner = band_margin > 0.0 ? 0.0 : projected_half;
  const auto inside_band = [&](int x, int y) {
      const double dx = geometry.fine_origin_x + (x + 0.5) * resolution - cx;
      const double dy = geometry.fine_origin_y + (y + 0.5) * resolution - cy;
      return std::fabs(dx * c + dy * s) + band_corner <= half_length_m + band_margin &&
             std::fabs(-dx * s + dy * c) + band_corner <= half_width_m + band_margin;
    };
  std::vector<size_t> observed_self;
  std::vector<uint32_t> observed_coarse;
  for (const auto idx : observed) {
    if (idx >= fine.size() || fine[idx] > positive_threshold) {continue;}
    const int x = static_cast<int>(idx % width);
    const int y = static_cast<int>(idx / width);
    if (!inside(x, y) || x / factor >= coarse_width || y / factor >= coarse_height) {continue;}
    observed_self.push_back(idx);
    observed_coarse.push_back(static_cast<uint32_t>(y / factor) * coarse_width + x / factor);
  }
  if (!require_observation) {
    // 没有相机自车观测时，候选来源改为**车体 + 误差带覆盖的细格**：车已占据的格即证据。
    // 误差带同样参与：否则车体边缘那批未知格仍无候选来源，起步门依旧清不掉。
    const double reach = half_length_m + half_width_m + band_margin + resolution;
    const int x0 = std::max(0, static_cast<int>(std::floor(
      (cx - reach - geometry.fine_origin_x) / resolution)));
    const int x1 = std::min(width - 1, static_cast<int>(std::ceil(
      (cx + reach - geometry.fine_origin_x) / resolution)));
    const int y0 = std::max(0, static_cast<int>(std::floor(
      (cy - reach - geometry.fine_origin_y) / resolution)));
    const int y1 = std::min(height - 1, static_cast<int>(std::ceil(
      (cy + reach - geometry.fine_origin_y) / resolution)));
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        if (!inside_band(x, y)) {continue;}
        const auto idx = static_cast<size_t>(y) * width + x;
        if (fine[idx] > positive_threshold) {continue;}
        observed_self.push_back(idx);
        observed_coarse.push_back(static_cast<uint32_t>(y / factor) * coarse_width + x / factor);
      }
    }
  }
  if (observed_self.empty() && require_observation) {return candidates;}

  // **车心所在粗格一律纳入候选**（ADR-0063 修订）。车就在这一格上，这一格必然是
  // 可通行的——它不是"被观测到自由"，而是"车已经在那儿"。
  //
  // 为什么必须在这里补：`inside()` 判的是**细格中心**是否落在车体矩形内。车心刚跨过
  // 粗格边界时，车心所在粗格里位于车体外的那些细格不满足 `inside`，于是整格不进
  // `observed_self` → 该格不进 `coarse_indices` → 规划器的自车豁免看不到它 →
  // 起步门每拍判 `start_not_free` 并等证据，等到窗满报 `start_evidence_missing`
  // （实测 `sparse_map`：94 次，占全部失败 105 次中的 94 次，任务因此超时）。
  //
  // 掩码只标该粗格里**落在车体内的**子格（与 `inside` 同口径），其余子格不标，
  // 因此下游 `verifiedCells` 仍按"车体覆盖即证据"逐子格核验，不会抹掉同格里的
  // 真实障碍——那些子格若真有障碍，`filterGroundSnapshot` 会把整格从候选里剔掉。
  {
    const int cx_cell = static_cast<int>(std::floor((cx - geometry.fine_origin_x) / resolution));
    const int cy_cell = static_cast<int>(std::floor((cy - geometry.fine_origin_y) / resolution));
    if (cx_cell >= 0 && cy_cell >= 0 && cx_cell < width && cy_cell < height) {
      const uint32_t coarse = static_cast<uint32_t>(cy_cell / factor) * coarse_width +
        static_cast<uint32_t>(cx_cell / factor);
      if (coarse < static_cast<uint32_t>(coarse_width) * coarse_height) {
        observed_coarse.push_back(coarse);
      }
    }
  }

  // 粗格是证据粒度：只处理含自车观测的粗格，且粗格内每个子格须为自由、
  // 本次观测到的自车格，或车体之外但仍有自由观测（ADR-0063）。
  // 先整格判定再落标记，避免留下没有候选记录的自车格。
  const auto is_observed_self = [&](size_t idx) {
      return std::find(observed_self.begin(), observed_self.end(), idx) != observed_self.end();
    };
  std::sort(observed_coarse.begin(), observed_coarse.end());
  observed_coarse.erase(
    std::unique(observed_coarse.begin(), observed_coarse.end()), observed_coarse.end());
  for (const auto coarse : observed_coarse) {
    const int base_x = static_cast<int>(coarse % coarse_width) * factor;
    const int base_y = static_cast<int>(coarse / coarse_width) * factor;
    // 车心所在粗格：**不要求**车体外的子格是自由观测——车就在这一格上，格内车体外的
    // 部分只要不是**已知障碍**就不该否决自车标记（ADR-0063 修订）。
    // 误差带内的粗格：`margin_m > 0` 时带内未知格同样归属自车（量化与定位歧义）。
    // 已知障碍（`> 0`）在**任何**情况下都否决整格：车压到障碍上就是真碰撞。
    const int center_cx = static_cast<int>(std::floor((cx - geometry.fine_origin_x) / resolution));
    const int center_cy = static_cast<int>(std::floor((cy - geometry.fine_origin_y) / resolution));
    const bool center_cell = base_x <= center_cx && center_cx < base_x + factor &&
      base_y <= center_cy && center_cy < base_y + factor;
    uint64_t mask = 0;
    bool markable = true;
    for (int k = 0; k < factor * factor; ++k) {
      const int x = base_x + k % factor;
      const int y = base_y + k / factor;
      const auto idx = static_cast<size_t>(y) * width + x;
      if (fine[idx] > positive_threshold) {
        // 外部正证据（> p_init）：车心格、邻格、误差带内都不许抹掉（ADR-0063）。
        markable = false;
        break;
      }
      if (inside(x, y)) {
        // 已有自由观测（0）的细格保持自由，仅对未知/衰减细格打自车遮挡标记（ADR-0063）。
        if (fine[idx] != 0) {
          if (!is_observed_self(idx) && require_observation) {
            markable = false;
            break;
          }
          mask |= uint64_t{1} << k;
        }
      } else if (center_cell) {
        // 车心格内车体外的未知：**无条件**归属自车（车心在这格上，这是分辨率歧义）。
        // 不要求当帧观测到——这正是 ADR-0063 决策 2 的车心格豁免。
        if (fine[idx] != 0) {mask |= uint64_t{1} << k;}
      } else if (inside_band(x, y)) {
        // 误差带内（非车心格）：未知归属自车，但要求本次观测到自车或该格已自由。
        if (fine[idx] != 0) {
          if (!is_observed_self(idx) && require_observation) {
            markable = false;
            break;
          }
          mask |= uint64_t{1} << k;
        }
      } else if (fine[idx] != 0) {
        // 带外的未知照旧否决整格（车体外必须自由观测）。
        markable = false;
        break;
      }
    }
    if (!markable || mask == 0) {continue;}
    for (int k = 0; k < factor * factor; ++k) {
      if ((mask & (uint64_t{1} << k)) == 0) {continue;}
      fine[static_cast<size_t>(base_y + k / factor) * width + base_x + k % factor] = -1;
    }
    candidates[coarse] = mask;
  }
  return candidates;
}

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__FOOTPRINT_GEOMETRY_HPP_
