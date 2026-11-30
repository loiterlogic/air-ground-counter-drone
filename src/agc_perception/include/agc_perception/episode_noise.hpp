#pragma once

#include <cstdint>
#include <optional>
#include <random>

namespace agc_perception
{

inline std::uint64_t splitmix64(std::uint64_t x)
{
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}

// Count unique in-order depth exposures, not successful projections. Stamps only
// establish order; source/clock phase must not affect the noise for a given ordinal.
class DepthFrameSequence
{
public:
  std::optional<std::uint64_t> accept(std::int64_t stamp_ns)
  {
    if (stamp_ns <= last_stamp_ns_) {return std::nullopt;}
    last_stamp_ns_ = stamp_ns;
    return next_++;
  }

  void reset() {*this = DepthFrameSequence{};}

private:
  std::int64_t last_stamp_ns_{-1};
  std::uint64_t next_{0};
};

inline std::uint64_t makeFrameNoiseSeed(
  int noise_seed, std::int32_t epoch_id, std::uint64_t frame_sequence)
{
  const auto base = splitmix64(static_cast<std::uint32_t>(noise_seed));
  const auto epoch = splitmix64(base ^ static_cast<std::uint32_t>(epoch_id));
  return splitmix64(epoch ^ frame_sequence);
}

inline void reseedTargetNoise(std::mt19937 & rng, std::uint64_t seed, std::int32_t epoch_id)
{
  if (epoch_id < 0) {
    // Retain the seeded standalone behavior before a scenario epoch exists.
    rng.seed(static_cast<std::uint32_t>(seed));
    return;
  }
  std::seed_seq sequence{
    static_cast<std::uint32_t>(seed), static_cast<std::uint32_t>(seed >> 32),
    static_cast<std::uint32_t>(epoch_id)};
  rng.seed(sequence);
}

}  // namespace agc_perception
