// epoch_seconds.hpp —— summary.json 中 UNIX 时间戳字段的格式化（P0 / T2）。
// 背景：`run_logger` 原先直接 `<< double`（默认 6 位有效数字）。

#pragma once

#include <iomanip>
#include <sstream>
#include <string>

namespace agc_task
{

inline std::string formatEpochSeconds(double seconds)
{
  std::ostringstream out;
  out << std::setprecision(17) << seconds;
  return out.str();
}

}  // namespace agc_task
