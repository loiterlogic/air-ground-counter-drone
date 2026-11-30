// 多分辨率派生层与米制膨胀的纯逻辑测试（不启 ROS / 不启仿真）。
// 0.5 m 粗格能表达"这一格只有 25% 被占"，而不是只能回答 0 或 100。

#include <cmath>
#include <fstream>
#include <regex>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "agc_perception/multi_res_grid.hpp"

using agc_perception::maxPoolMap;
using agc_perception::maxPoolOccupied;
using agc_perception::MultiResGeometry;
using agc_perception::occupancyRatio;
using agc_perception::occupancyRatioMap;

namespace
{

// 构造一个 4×4 细格（0.25 m）→ 2×2 粗格（0.5 m）的几何。
MultiResGeometry make4x4()
{
  MultiResGeometry geo;
  geo.fine_resolution = 0.25;
  geo.fine_width = 4;
  geo.fine_height = 4;
  geo.fine_origin_x = -0.5;
  geo.fine_origin_y = -0.5;
  geo.factor = 2;
  return geo;
}

}  // namespace

// ------------------------------------------------------------------ 几何关系

TEST(MultiRes, CoarseGeometryIsIntegerDerived)
{
  const MultiResGeometry geo = make4x4();
  ASSERT_TRUE(geo.valid());
  EXPECT_EQ(geo.coarseWidth(), 2);
  EXPECT_EQ(geo.coarseHeight(), 2);
  EXPECT_DOUBLE_EQ(geo.coarseResolution(), 0.5);
  // 粗层与细层**同一 origin**：不做重采样，格点严格对齐。
  EXPECT_DOUBLE_EQ(geo.coarseOriginX(), geo.fine_origin_x);
  EXPECT_DOUBLE_EQ(geo.coarseOriginY(), geo.fine_origin_y);
}

// 非整数倍必须被显式拒绝：Nav2 的 factor 是 unsigned int、RACER 用 *=0.5，
// 两者都只能表达整数倍；非整数倍会引入随坐标漂移的半格错位。
TEST(MultiRes, RejectsNonIntegerFactor)
{
  MultiResGeometry geo = make4x4();
  geo.factor = 0;
  EXPECT_FALSE(geo.valid()) << "factor=0 会让 coarseWidth()=0，必须判无效";
  geo.factor = 2;
  EXPECT_TRUE(geo.valid());
}

// 细格数不能被 factor 整除时，多余的行/列**丢弃**，不补 0。
// 补 0 会让"不存在的细格"与"未观测的细格"混为一谈。
TEST(MultiRes, PartialEdgeCellsAreDroppedNotPadded)
{
  MultiResGeometry geo = make4x4();
  geo.fine_width = 5;    // 5 / 2 = 2（余 1 列丢弃）
  geo.fine_height = 3;   // 3 / 2 = 1（余 1 行丢弃）
  EXPECT_EQ(geo.coarseWidth(), 2);
  EXPECT_EQ(geo.coarseHeight(), 1);
}

// ------------------------------------------------------------------ 连续占据率

// **核心判据**：0.5 m 格能表达"只有一部分被占"。
// 1 个细格被占 / 4 个细格 = 0.25 —— 这正是 temp.md 里"占据比例 0.31"要表达的东西，
// 而旧的二值快照只能说 100 或 0。
TEST(MultiRes, OccupancyRatioExpressesPartialCoverage)
{
  const MultiResGeometry geo = make4x4();
  // 只让粗格 (0,0) 覆盖的细格 (0,0) 被占：占 1/4。
  auto occupied = [](size_t idx) {return idx == 0;};
  EXPECT_DOUBLE_EQ(occupancyRatio(geo, 0, 0, occupied), 0.25);
  // 全占 = 1.0
  auto all = [](size_t) {return true;};
  EXPECT_DOUBLE_EQ(occupancyRatio(geo, 0, 0, all), 1.0);
  // 全不占 = 0.0
  auto none = [](size_t) {return false;};
  EXPECT_DOUBLE_EQ(occupancyRatio(geo, 1, 1, none), 0.0);
}

// 分母固定为 factor×factor，**不是**"已观测的细格数"。
// 若分母只数已观测格，一个只看到 1 格、而那格被占的粗格会得到 1.0 —— 与整格全占
// 无法区分，评价会系统性高估。这条判据防止有人"顺手"改成按观测数归一。
TEST(MultiRes, OccupancyRatioDenominatorIsFixedNotObserved)
{
  const MultiResGeometry geo = make4x4();
  // 只观测 1 个细格且它被占 ⇒ 固定分母下是 0.25，而不是 1.0。
  auto only_first_observed = [](size_t idx) {return idx == 0;};
  const double r = occupancyRatio(geo, 0, 0, only_first_observed);
  EXPECT_DOUBLE_EQ(r, 0.25);
  EXPECT_LT(r, 1.0) << "分母若按已观测数归一，这里会变成 1.0（系统性高估）";
}

// 越界粗格返回 0，不越界读。
TEST(MultiRes, OccupancyRatioOutOfRangeIsZero)
{
  const MultiResGeometry geo = make4x4();
  auto all = [](size_t) {return true;};
  EXPECT_DOUBLE_EQ(occupancyRatio(geo, -1, 0, all), 0.0);
  EXPECT_DOUBLE_EQ(occupancyRatio(geo, 2, 0, all), 0.0);
  EXPECT_DOUBLE_EQ(occupancyRatio(geo, 0, 2, all), 0.0);
}

// 占据率整图与逐格结果一致（防止整图版本与单格版本分叉）。
TEST(MultiRes, RatioMapMatchesPerCellQuery)
{
  const MultiResGeometry geo = make4x4();
  auto occupied = [](size_t idx) {return idx == 0 || idx == 5;};
  const auto map = occupancyRatioMap(geo, occupied);
  ASSERT_EQ(map.size(), 4u);
  EXPECT_FLOAT_EQ(map[0], static_cast<float>(occupancyRatio(geo, 0, 0, occupied)));
  EXPECT_FLOAT_EQ(map[3], static_cast<float>(occupancyRatio(geo, 1, 1, occupied)));
}

// ------------------------------------------------------------------ 规划层 max-pool

// **规划层必须保守**：粗格里只要有一个子格确认占据，整格就是占据。
// 用"占据率过门限"会把 25% 覆盖的小障碍过滤掉 —— 车（半径 0.6 m）照样撞上去。
TEST(MultiRes, PlanningLayerIsConservativeMaxPool)
{
  const MultiResGeometry geo = make4x4();
  auto one_cell = [](size_t idx) {return idx == 0;};
  EXPECT_TRUE(maxPoolOccupied(geo, 0, 0, one_cell))
    << "1/4 覆盖也必须在规划层判为占据（安全优先）";
  EXPECT_FALSE(maxPoolOccupied(geo, 1, 0, one_cell));
}

// 规划层与评价层对**同一个输入**给出不同结论，这正是"两层语义不同"的证据。
// 若有人把规划层改成用占据率，这条会红。
TEST(MultiRes, PlanningAndEvaluationLayersDisagreeByDesign)
{
  const MultiResGeometry geo = make4x4();
  auto one_cell = [](size_t idx) {return idx == 0;};
  const double ratio = occupancyRatio(geo, 0, 0, one_cell);
  const bool planned = maxPoolOccupied(geo, 0, 0, one_cell);
  EXPECT_DOUBLE_EQ(ratio, 0.25);
  EXPECT_TRUE(planned);
  EXPECT_LT(ratio, 0.5) << "几何上只占 1/4";
  EXPECT_TRUE(planned) << "但规划上必须当整格障碍";
}

TEST(MultiRes, MaxPoolMapMatchesPerCellQuery)
{
  const MultiResGeometry geo = make4x4();
  auto occupied = [](size_t idx) {return idx == 2;};   // 粗格 (1,0) 的左下子格
  const auto map = maxPoolMap(geo, occupied);
  ASSERT_EQ(map.size(), 4u);
  EXPECT_EQ(map[0], 0);
  EXPECT_EQ(map[1], 1) << "粗格 (1,0) 应被判占据";
  EXPECT_EQ(map[2], 0);
  EXPECT_EQ(map[3], 0);
}

// ------------------------------------------------------------------ 距离变换

// 单种子：距离平方必须等于欧氏格距平方（不是曼哈顿距离）。
// **合并优先级**：占据 > 有证据未跨门限 > 未知 > 自由。
// 这条顺序是"规划安全优先 + 不把未观测折成自由"的直接实现。
TEST(PlanningCell, MergePriorityIsConservative)
{
  using agc_perception::planningCellValue;
  // 任一占据 ⇒ 占据
  const int8_t a[] = {-1, 0, 45, 100};
  EXPECT_EQ(planningCellValue(a, 4), 100);
  // 无占据但有概率 ⇒ 取最大概率
  const int8_t b[] = {-1, 0, 45, 12};
  EXPECT_EQ(planningCellValue(b, 4), 45);
  // 无占据无概率但有未知 ⇒ 未知（不得折成 free）
  const int8_t c[] = {-1, 0, 0, 0};
  EXPECT_EQ(planningCellValue(c, 4), -1) << "部分未观测不得对规划器承诺安全";
  // 全自由 ⇒ free
  const int8_t d[] = {0, 0, 0, 0};
  EXPECT_EQ(planningCellValue(d, 4), 0);
}

// 空/非法输入必须安全（返回 unknown，不是崩溃、不是 free）。
TEST(PlanningCell, DegenerateInputIsUnknownNotFree)
{
  using agc_perception::planningCellValue;
  EXPECT_EQ(planningCellValue(nullptr, 4), -1);
  const int8_t a[] = {0};
  EXPECT_EQ(planningCellValue(a, 0), -1);
}

// 整图派生：与逐格派生一致；尺寸不符返回空（不产出半张图）。
TEST(PlanningCell, PlanningSnapshotMatchesPerCellDerivation)
{
  MultiResGeometry geo = make4x4();
  std::vector<int8_t> fine(16, -1);
  fine[0] = 100;      // 粗格 (0,0) 有一个占据子格
  fine[5] = 0;        // 粗格 (1,0)
  fine[6] = 0;
  fine[7] = 0;
  fine[9] = 0;
  const auto coarse = agc_perception::planningSnapshot(geo, fine);
  ASSERT_EQ(coarse.size(), 4u);
  EXPECT_EQ(coarse[0], 100) << "含占据子格 ⇒ 整格占据";
  EXPECT_EQ(coarse[3], -1) << "仍有未观测子格 ⇒ unknown，不是 free";

  // 尺寸不符 ⇒ 空 vector
  std::vector<int8_t> wrong(9, -1);
  EXPECT_TRUE(agc_perception::planningSnapshot(geo, wrong).empty());
}

// ------------------------------------------------------------------ 风险图 → /agc/map 取值（ADR-0035）

// **风险分档到栅格值的映射必须单调、且不越界**：
// 几何占据 100 > 内切 99 > 有代价 1–98 > 自由 0。这个数值序是下游
// `classifyCell`（`>=100` 才算 occupied）与 Nav2 比例代价共同依赖的。
// ---------------------------------------------------------------------------
// 任意 factor（ADR-0035）：不只 2
// ---------------------------------------------------------------------------
//
// **为什么必须测**：改造前 `perception_resolution` 只验证过 0.25→0.5（factor=2），
// 而 temp.md 要的 0.1 m 评价图需要 factor=5。factor=3 / 5 若在某个角落写死了 2
// （例如 `2*2` 的分母、`cx*2` 的索引），只会在大图上表现为"偶发错位"，极难归因。
// 这里用**小尺寸穷举**把所有 factor 都跑一遍。

TEST(MultiResArbitrary, AllFactorsDeriveConsistentGeometry)
{
  for (int f : {1, 2, 3, 4, 5, 7}) {
    MultiResGeometry geo;
    geo.fine_resolution = 0.1;
    geo.fine_width = 10 * f;      // 保证整除
    geo.fine_height = 10 * f;
    geo.fine_origin_x = 0.0;
    geo.fine_origin_y = 0.0;
    geo.factor = f;
    ASSERT_TRUE(geo.valid()) << "factor=" << f;
    EXPECT_EQ(geo.coarseWidth(), 10) << "factor=" << f;
    EXPECT_EQ(geo.coarseHeight(), 10) << "factor=" << f;
    // 粗分辨率 = 细分辨率 × factor（**不是**写死的 0.5）
    EXPECT_DOUBLE_EQ(geo.coarseResolution(), 0.1 * f) << "factor=" << f;
  }
}

TEST(MultiResArbitrary, OccupancyRatioDenominatorIsFactorSquared)
{
  // 只有**一格**细格被占时，占据率必须是 1/factor²。
  // 分母写死 4（factor=2 的值）会让 factor=5 时报 0.25 而不是 0.04 —— 4 倍虚高。
  for (int f : {1, 2, 3, 5}) {
    MultiResGeometry geo;
    geo.fine_resolution = 0.1;
    geo.fine_width = f;
    geo.fine_height = f;
    geo.factor = f;
    // 只有 (0,0) 占据
    auto occupied = [f](size_t idx) {return idx == 0;};
    const double r = occupancyRatio(geo, 0, 0, occupied);
    EXPECT_NEAR(r, 1.0 / (f * f), 1e-12) << "factor=" << f;
  }
}

TEST(MultiResArbitrary, MaxPoolSeesEverySubCell)
{
  // max-pool 必须扫描**全部** factor² 个子格。若只扫了 2×2（写死），
  // 那么"占据落在第 3 行/列"的格会被漏判成 free —— 规划安全直接失效。
  const int f = 5;
  MultiResGeometry geo;
  geo.fine_resolution = 0.1;
  geo.fine_width = f;
  geo.fine_height = f;
  geo.factor = f;
  // 逐个位置放一个占据格，每次都必须被 max-pool 看到
  for (int y = 0; y < f; ++y) {
    for (int x = 0; x < f; ++x) {
      const size_t seed = static_cast<size_t>(y) * f + x;
      auto occupied = [seed](size_t idx) {return idx == seed;};
      EXPECT_TRUE(maxPoolOccupied(geo, 0, 0, occupied))
        << "子格 (" << x << "," << y << ") 被漏掉（max-pool 未覆盖全部 factor²）";
      // 占据率同步：单格 = 1/f²
      EXPECT_NEAR(occupancyRatio(geo, 0, 0, occupied), 1.0 / (f * f), 1e-12);
    }
  }
}

TEST(MultiResArbitrary, PlanningSnapshotPreservesFourStateSemantics)
{
  // factor=3 下的四态合并：占据 > 概率 > 未知 > 自由。
  // 逐条独立验证，避免"顺序对了但某一档没生效"。
  const int f = 3;
  MultiResGeometry geo;
  geo.fine_resolution = 0.1;
  geo.fine_width = f;
  geo.fine_height = f;
  geo.factor = f;
  const size_t n = static_cast<size_t>(f) * f;

  auto run = [&](std::vector<int8_t> fine) {
      const auto out = planningSnapshot(geo, fine);
      EXPECT_EQ(out.size(), 1u);
      return out.empty() ? int8_t(-2) : out[0];
    };

  // 全自由 ⇒ 0
  EXPECT_EQ(run(std::vector<int8_t>(n, 0)), 0);
  // 全未知 ⇒ -1
  EXPECT_EQ(run(std::vector<int8_t>(n, -1)), -1);
  // 一个占据 + 其余未知 ⇒ 100（占据压过未知）
  {
    std::vector<int8_t> v(n, -1);
    v[4] = 100;
    EXPECT_EQ(run(v), 100);
  }
  // 一个概率 + 其余未知 ⇒ 概率（概率压过未知）
  {
    std::vector<int8_t> v(n, -1);
    v[8] = 42;
    EXPECT_EQ(run(v), 42);
  }
  // 概率取**最大**：3 与 77 ⇒ 77
  {
    std::vector<int8_t> v(n, 0);
    v[0] = 3;
    v[1] = 77;
    EXPECT_EQ(run(v), 77);
  }
  // 全自由 + 一个未知 ⇒ 未知（不得对规划器承诺"确认安全"）
  {
    std::vector<int8_t> v(n, 0);
    v[7] = -1;
    EXPECT_EQ(run(v), -1);
  }
}

TEST(MultiResArbitrary, SnapshotRejectsWrongSizeInsteadOfHalfMap)
{
  // 细层尺寸不符时必须返回空（调用方据此走"全 unknown"回退），
  // **不得**静默产出一张半对的图 —— 半对的图会被当成真实几何消费。
  MultiResGeometry geo;
  geo.fine_resolution = 0.1;
  geo.fine_width = 3;
  geo.fine_height = 3;
  geo.factor = 3;
  EXPECT_TRUE(planningSnapshot(geo, std::vector<int8_t>(8, 0)).empty());
  EXPECT_TRUE(planningSnapshot(geo, std::vector<int8_t>(10, 0)).empty());
  EXPECT_EQ(planningSnapshot(geo, std::vector<int8_t>(9, 0)).size(), 1u);
}

// ---------------------------------------------------------------------------
// 源码层闸门：声明过的参数必须真的生效（ADR-0035）
// ---------------------------------------------------------------------------
//
// **为什么需要这条**：发现 `instance_confirm_hits` / `instance_expire_misses` /
// `instance_associate_gate_m` 三个参数只被 `declare_parameter` 读了、**从未**传给
// `InstanceTracker` —— 于是改配置毫无效果，而且没有任何提示。
// 这类"参数存在即完成"的假象比缺参数更危险：它让调参变成自我安慰。
//
// 判据：每个 `xxx_ = declare_parameter<T>("xxx", ...)` 的参数名，其成员 `xxx_`
// 必须在**别处**（非声明行）至少再出现一次。只出现一次 = 声明了但没用。
TEST(ParamWiring, EveryDeclaredParameterIsActuallyUsed)
{
  auto readAll = [](const char * path) {
    std::ifstream in(path);
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
  };
  const std::string src = readAll(AGC_MAP_ADAPTER_SRC);
  const std::string core_src = readAll(AGC_MAP_ADAPTER_CORE_HDR);
  const std::string types_src = readAll(AGC_MAP_ADAPTER_TYPES_HDR);
  ASSERT_FALSE(src.empty()) << "读不到 map_adapter.cpp：" << AGC_MAP_ADAPTER_SRC;
  ASSERT_FALSE(core_src.empty()) << "读不到 map_adapter_core.hpp：" << AGC_MAP_ADAPTER_CORE_HDR;
  ASSERT_FALSE(types_src.empty()) << "读不到 map_adapter_types.hpp：" << AGC_MAP_ADAPTER_TYPES_HDR;

  // 找出所有 "成员_ = declare_parameter<...>("参数名"" 或 "cfg.字段 = declare_parameter<...>("参数名""
  const std::regex decl(
    "((?:cfg\\.[A-Za-z_][A-Za-z0-9_]*)|(?:[A-Za-z_][A-Za-z0-9_]*_))\\s*=\\s*declare_parameter<[^>]*>\\s*\\(\\s*\"([^\"]+)\"",
    std::regex::ECMAScript);
  std::vector<std::pair<std::string, std::string>> declared;
  for (auto it = std::sregex_iterator(src.begin(), src.end(), decl);
    it != std::sregex_iterator(); ++it)
  {
    declared.emplace_back((*it)[1].str(), (*it)[2].str());
  }
  ASSERT_FALSE(declared.empty()) << "一个参数声明都没找到（正则失效？）";

  auto countOccurrences = [](const std::string & haystack, const std::string & needle) {
    size_t count = 0;
    for (size_t pos = haystack.find(needle); pos != std::string::npos;
      pos = haystack.find(needle, pos + needle.size()))
    {
      ++count;
    }
    return count;
  };

  std::vector<std::string> dead;
  for (const auto & [lhs, pname] : declared) {
    if (lhs.rfind("cfg.", 0) == 0) {
      const std::string field = lhs.substr(4);
      const size_t core_uses = countOccurrences(core_src, "cfg_." + field) +
        countOccurrences(core_src, "config()." + field) +
        countOccurrences(src, "config()." + field) +
        countOccurrences(types_src, field);
      // types_src 至少有声明 1 次；core/shell 必须至少另有真实消费。
      const size_t real_consumers = countOccurrences(core_src, "cfg_." + field) +
        countOccurrences(src, "config()." + field);
      if (real_consumers == 0 && core_uses <= 1) {
        dead.push_back(pname + " (" + lhs + ", real_consumers=0)");
      }
    } else {
      const size_t count = countOccurrences(src, lhs);
      if (count <= 2) {
        dead.push_back(pname + " (" + lhs + ", " + std::to_string(count) + " 次)");
      }
    }
  }
  std::string report;
  for (const auto & d : dead) {report += "\n  - " + d;}
  EXPECT_TRUE(dead.empty())
    << "以下参数声明了但从未被消费（改配置不会有任何效果）：" << report;
}
