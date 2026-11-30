// occupancy_grid_view —— 规划器只读地图视图与地图签名（纯逻辑）。
// 见 ADR-0048。

#ifndef AGC_GROUND__OCCUPANCY_GRID_VIEW_HPP_
#define AGC_GROUND__OCCUPANCY_GRID_VIEW_HPP_

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "agc_ground/planner_types.hpp"

namespace agc_ground
{
namespace planner
{

// 地图视图（**不持有**数据；生命周期由调用方保证）。
struct GridView
{
  const int8_t * cells{nullptr};
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  std::string frame;      // 必须是 `agc_world`
  double stamp_s{0.0};
};

inline bool gridStorageMatches(uint32_t width, uint32_t height, size_t cells)
{
  constexpr auto max_dimension = static_cast<uint32_t>(std::numeric_limits<int>::max());
  return width > 0 && height > 0 && width <= max_dimension && height <= max_dimension &&
         static_cast<uint64_t>(width) * height == cells;
}

// 视图自洽性：数据指针、尺寸、分辨率、原点都必须合法。
//
// **为什么单列一个函数**：规划器的阶段 A 要按顺序报出**具体**哪一项不合格
// （`kMapInvalid` vs `kFrameMismatch` vs `kNoMap`），合并成一句「地图不可用」
// 会让补链路的方向被掩盖。
inline bool gridGeometryOk(const GridView & g)
{
  if (g.cells == nullptr) {return false;}
  if (g.width <= 0 || g.height <= 0) {return false;}
  if (!(g.resolution > 0.0) || !std::isfinite(g.resolution)) {return false;}
  if (!std::isfinite(g.origin_x) || !std::isfinite(g.origin_y)) {return false;}
  if (!std::isfinite(g.stamp_s)) {return false;}
  return true;
}

// 世界坐标 → 栅格索引。返回 false 表示**在地图外**（不是「返回最近格」）。
//
// 用 `floor` 而不是 `round`：`OccupancyGrid` 的格 `i` 覆盖
// `[origin + i*res, origin + (i+1)*res)`，格心在 `+0.5*res`。
// 用 `round` 会把格边界两侧各半格都算进相邻格，与地图语义差半格。
inline bool worldToCell(const GridView & g, double x, double y, int * ix, int * iy)
{
  if (!gridGeometryOk(g)) {return false;}
  const double fx = (x - g.origin_x) / g.resolution;
  const double fy = (y - g.origin_y) / g.resolution;
  if (!std::isfinite(fx) || !std::isfinite(fy)) {return false;}
  if (fx < 0.0 || fy < 0.0 || fx >= g.width || fy >= g.height) {return false;}
  // 非负坐标截断等价于 floor，且转换前已确认 int 范围。
  *ix = static_cast<int>(fx);
  *iy = static_cast<int>(fy);
  return true;
}

// 栅格索引 → 格心世界坐标。越界时返回 false（不静默夹取）。
inline bool cellToWorld(const GridView & g, int ix, int iy, double * x, double * y)
{
  if (!gridGeometryOk(g)) {return false;}
  if (ix < 0 || iy < 0 || ix >= g.width || iy >= g.height) {return false;}
  *x = g.origin_x + (static_cast<double>(ix) + 0.5) * g.resolution;
  *y = g.origin_y + (static_cast<double>(iy) + 0.5) * g.resolution;
  return true;
}

// 取格值；越界按**未知**处理（`-1`），不放行。
//
// 「地图外按未知」是安全方向：地图外没有证据，既不能当自由也不能当阻挡。
// 判据与安全层 `evaluateSweep` 的同名注释一致。
inline int cellValue(const GridView & g, int ix, int iy)
{
  if (!gridGeometryOk(g)) {return -1;}
  if (ix < 0 || iy < 0 || ix >= g.width || iy >= g.height) {return -1;}
  return static_cast<int>(g.cells[static_cast<size_t>(iy) * static_cast<size_t>(g.width) +
           static_cast<size_t>(ix)]);
}

inline CellBand cellBandAt(const GridView & g, int ix, int iy)
{
  return classifyPlanningCell(cellValue(g, ix, iy));
}

// 世界坐标处的地图格值（越界 = 未知）。
inline int cellValueAtWorld(const GridView & g, double x, double y)
{
  int ix = 0, iy = 0;
  if (!worldToCell(g, x, y, &ix, &iy)) {return -1;}
  return cellValue(g, ix, iy);
}

// FNV-1a 64 位字节哈希（对 int8_t 序列），输出 16 进制串。
//
// 与 `agc_perception/src/map_adapter.cpp` 的 `hashBytes` **算法相同但实现独立**：
// 规划器不能链接感知实现库（包边界 ②：禁止业务库互链），且这里要的只是「同一输入同
// 一输出」，不需要与感知侧 hash 可比。
inline std::string fnv1aBytes(const std::vector<int8_t> & data)
{
  uint64_t h = 1469598103934665603ULL;
  for (int8_t v : data) {
    h ^= static_cast<uint8_t>(v);
    h *= 1099511628211ULL;
  }
  char buf[17];
  std::snprintf(buf, sizeof(buf), "%016llx", static_cast<unsigned long long>(h));
  return std::string(buf);
}

// 阻挡签名：**只计阻挡档**（`kInscribed` + `kLethal`）的格索引 + 地图几何。
//
// **为什么把 `kInscribed`（99）也算进阻挡签名**：`99` 是「车心进入即擦碰」，
// 它是障碍真实存在的证据（膨胀环由真实障碍派生）。把它排除会让「小障碍出现」
// 只在 `100` 上体现，而 0.5 m 格里小障碍可能只占 1 格、且可能落在 `99` 档 ——
// 那类变化对规划是**实质**的，不该被签名忽略。
//
// **为什么不计 `kCost` / `kFree` / `kUnknown`**：这三档的翻转是探索与量化的常态，
// 计进去就是 ADR-0013 当年的「每回合 23.7 次伪触发重规划」。
// 探索推进由 `free_cell_count` 单独承载（见文件头）。
inline std::string blockedSignature(const GridView & g)
{
  std::vector<int8_t> blob;
  if (!gridGeometryOk(g)) {return std::string("invalid");}
  blob.reserve(static_cast<size_t>(64));
  // 几何先入哈希：分辨率/原点/尺寸变化必须被感知（换了地图但障碍一样也要重规划）。
  auto appendStr = [&blob](const std::string & s) {
      for (char c : s) {blob.push_back(static_cast<int8_t>(c));}
      blob.push_back(0);
    };
  auto appendDouble = [&blob](double v) {
      uint8_t b[8];
      std::memcpy(b, &v, sizeof(b));
      for (size_t i = 0; i < sizeof(b); ++i) {blob.push_back(static_cast<int8_t>(b[i]));}
    };
  appendStr(g.frame);
  appendDouble(g.resolution);
  appendDouble(g.origin_x);
  appendDouble(g.origin_y);
  appendDouble(static_cast<double>(g.width));
  appendDouble(static_cast<double>(g.height));
  // 阻挡格的**扁平索引**（不是逐格值）：同一障碍换分辨率后索引变了，hash 也该变。
  for (int iy = 0; iy < g.height; ++iy) {
    for (int ix = 0; ix < g.width; ++ix) {
      const CellBand b = cellBandAt(g, ix, iy);
      if (b != CellBand::kInscribed && b != CellBand::kLethal) {continue;}
      const int32_t idx = iy * g.width + ix;
      const uint8_t * raw = reinterpret_cast<const uint8_t *>(&idx);
      for (size_t k = 0; k < sizeof(idx); ++k) {blob.push_back(static_cast<int8_t>(raw[k]));}
    }
  }
  return fnv1aBytes(blob);
}

// 已知自由（`kFree`）格数。用于「探索推进」判据。
inline long freeCellCount(const GridView & g)
{
  if (!gridGeometryOk(g)) {return 0;}
  long n = 0;
  const size_t total = static_cast<size_t>(g.width) * static_cast<size_t>(g.height);
  for (size_t i = 0; i < total; ++i) {
    if (g.cells[i] == 0) {++n;}
  }
  return n;
}

// 位图工具：一格一位。用位图而不是"阻挡格索引列表"，是因为要算
// 「本帧阻挡 ∩ 上帧已知自由」，逐格与比"两个列表求交"更快且不用排序。
inline std::vector<uint64_t> bitSet(const std::vector<char> & flags)
{
  std::vector<uint64_t> bits((flags.size() + 63) / 64, 0ULL);
  for (size_t i = 0; i < flags.size(); ++i) {
    if (flags[i]) {bits[i >> 6] |= (1ULL << (i & 63));}
  }
  return bits;
}

inline std::vector<uint64_t> blockedBits(const GridView & g)
{
  std::vector<char> flags(static_cast<size_t>(g.width) * static_cast<size_t>(g.height), 0);
  for (int iy = 0; iy < g.height; ++iy) {
    for (int ix = 0; ix < g.width; ++ix) {
      const CellBand b = cellBandAt(g, ix, iy);
      if (b == CellBand::kInscribed || b == CellBand::kLethal) {
        flags[static_cast<size_t>(iy) * static_cast<size_t>(g.width) +
          static_cast<size_t>(ix)] = 1;
      }
    }
  }
  return bitSet(flags);
}

inline std::vector<uint64_t> freeBits(const GridView & g)
{
  std::vector<char> flags(static_cast<size_t>(g.width) * static_cast<size_t>(g.height), 0);
  const size_t total = flags.size();
  for (size_t i = 0; i < total; ++i) {flags[i] = (g.cells[i] == 0) ? 1 : 0;}
  return bitSet(flags);
}

// 「本帧阻挡 ∩ 上帧已知自由」的格数。
//
// **为什么只有这一个方向算数**：阻挡格出现在"上帧已知自由"的位置，是"新障碍出现在
// 路径以为空的地方" —— 那是唯一能作废已提交路径的变化。反过来，阻挡变成自由只是
// 空间开阔，原有路径的净空只会更好，不必因此重规划。
// 实测（`20261124-custom-0-175308-3816`，66 帧）：阻挡集对称差每帧中位 60 格、
// Jaccard 中位 0.57（感知每帧重算 nadir 分割导致整集翻动），而**该方向**的格数
// 中位 0、68% 的帧为 0 —— 这是把"真增障"与"整集翻动"分开的唯一可用信号。
inline long newlyBlockedOnFree(
  const std::vector<uint64_t> & blocked, const std::vector<uint64_t> & was_free)
{
  if (blocked.size() != was_free.size()) {return 0;}
  long n = 0;
  for (size_t i = 0; i < blocked.size(); ++i) {
    uint64_t x = blocked[i] & was_free[i];
    while (x) {x &= (x - 1); ++n;}   // 逐位清 1 计数
  }
  return n;
}

// 地图签名快照（规划器每拍比较它决定是否重规划）。
struct MapSignature
{
  std::string blocked_hash;
  std::string geometry_hash;
  long free_cells{0};
  // 差异计数用位图（形状同 `width×height`）；几何不一致时长度不同，判据直接为"变"。
  std::vector<uint64_t> blocked_bits;
  std::vector<uint64_t> free_bits;

  bool valid() const {return !blocked_hash.empty() && blocked_hash != "invalid";}
};

inline MapSignature computeMapSignature(const GridView & g)
{
  MapSignature s;
  if (!gridGeometryOk(g)) {return s;}
  s.blocked_hash = blockedSignature(g);
  // 几何单独一份哈希：换地图 / 改分辨率必须立刻重规划，与"障碍出没"分开判。
  std::vector<int8_t> geo;
  for (double v : {g.resolution, g.origin_x, g.origin_y,
      static_cast<double>(g.width), static_cast<double>(g.height)})
  {
    uint8_t b[8];
    std::memcpy(b, &v, sizeof(b));
    for (size_t k = 0; k < sizeof(b); ++k) {geo.push_back(static_cast<int8_t>(b[k]));}
  }
  s.geometry_hash = fnv1aBytes(geo);
  s.free_cells = freeCellCount(g);
  s.blocked_bits = blockedBits(g);
  s.free_bits = freeBits(g);
  return s;
}

// 重规划判据：几何变 **或** 新增阻挡超阈值 **或** 已知自由面积变化超阈值。
//
// **为什么不再用阻挡集哈希相等**：哈希对"整集翻动"与"真增障"一视同仁。感知每帧
// 重算 nadir 分割，阻挡集对称差每帧中位 60 格（Jaccard 0.57），于是每一帧都被判
// "地图变了"，重规划从设计的 4 s 一次变成实测 0.57 s 一次 —— 锚点拼接频繁失败，
// 车每半秒就换一条路径。改为只数**新增阻挡**（本帧阻挡 ∩ 上帧已知自由）。
//
// **阈值为什么必须存在**：`publish_deadband=5` 的量化 + 单帧毛刺会让自由格数抖动
// 几十格；不设阈值就是伪触发重规划。探索步进的增量是 +1433..+2403 格，
// 与噪声差一个数量级（见文件头）。
//
// `blocked_delta_cells` 默认 0：**任何**一格在已知自由处变成阻挡都立即重规划 ——
// 那是安全方向，宁可多算一次。放宽它属于标定量，不是这里该默认给的。
inline bool signatureChanged(
  const MapSignature & previous, const MapSignature & current, int free_delta_cells,
  int blocked_delta_cells = 0)
{
  if (!previous.valid() || !current.valid()) {return true;}
  if (!previous.geometry_hash.empty() && previous.geometry_hash != current.geometry_hash) {
    return true;
  }
  const long fresh = newlyBlockedOnFree(current.blocked_bits, previous.free_bits);
  if (fresh > static_cast<long>(blocked_delta_cells < 0 ? 0 : blocked_delta_cells)) {
    return true;
  }
  const long delta = std::labs(current.free_cells - previous.free_cells);
  return delta > static_cast<long>(free_delta_cells < 0 ? 0 : free_delta_cells);
}

}  // namespace planner
}  // namespace agc_ground

#endif  // AGC_GROUND__OCCUPANCY_GRID_VIEW_HPP_
