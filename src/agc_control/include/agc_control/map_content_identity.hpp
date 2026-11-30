#ifndef AGC_CONTROL__MAP_CONTENT_IDENTITY_HPP_
#define AGC_CONTROL__MAP_CONTENT_IDENTITY_HPP_

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace agc_control
{

inline std::string hashBytes(const std::vector<int8_t> & data)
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

// 内容身份 hash（ADR-0007）：组装顺序不得改动。
inline std::string contentIdentityHash(
  const std::string & world_frame,
  const std::string & obstacle_source,
  const std::string & scenario_version,
  double resolution,
  int width,
  int height,
  double origin_x,
  double origin_y,
  const std::vector<int8_t> & data)
{
  std::vector<int8_t> blob;
  blob.reserve(data.size() + 128);
  auto appendStr = [&blob](const std::string & s) {
    for (char c : s) {blob.push_back(static_cast<int8_t>(c));}
    blob.push_back(0);
  };
  auto appendRaw = [&blob](const void * p, size_t n) {
    const uint8_t * b = static_cast<const uint8_t *>(p);
    for (size_t i = 0; i < n; ++i) {blob.push_back(static_cast<int8_t>(b[i]));}
  };
  auto appendDouble = [&appendRaw](double v) {
    uint8_t b[8];
    std::memcpy(b, &v, sizeof(b));
    appendRaw(b, sizeof(b));
  };
  appendStr(world_frame);
  appendStr(obstacle_source);
  appendStr(scenario_version);
  appendDouble(resolution);
  const uint64_t w = static_cast<uint64_t>(width), h = static_cast<uint64_t>(height);
  appendRaw(&w, sizeof(w));
  appendRaw(&h, sizeof(h));
  appendDouble(origin_x);
  appendDouble(origin_y);
  for (int8_t v : data) {blob.push_back(v);}
  return hashBytes(blob);
}

}  // namespace agc_control

#endif  // AGC_CONTROL__MAP_CONTENT_IDENTITY_HPP_
