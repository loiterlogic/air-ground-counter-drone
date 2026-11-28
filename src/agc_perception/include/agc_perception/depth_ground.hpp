#ifndef AGC_PERCEPTION__DEPTH_GROUND_HPP_
#define AGC_PERCEPTION__DEPTH_GROUND_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

namespace agc_perception
{

// Flat-world prior rejects roof-only frames; missing ground never proves free space.
class DepthGroundHistogram
{
public:
  void add(int row, int col, int rows, int cols, double z)
  {
    if (!std::isfinite(z) || z < -0.5 || z >= 0.5) {return;}
    auto & tile = tiles_[(4 * row / rows) * 4 + 4 * col / cols];
    ++tile[static_cast<size_t>((z + 0.5) / 0.05)];
  }

  std::optional<double> estimate() const
  {
    std::vector<double> peaks;
    for (const auto & tile : tiles_) {
      const int significant = std::max(4, *std::max_element(tile.begin(), tile.end()) / 3);
      for (size_t i = 0; i < tile.size(); ++i) {
        if (tile[i] < significant || (i && tile[i - 1] > tile[i]) ||
          (i + 1 < tile.size() && tile[i + 1] > tile[i])) {continue;}
        peaks.push_back(-0.5 + (static_cast<double>(i) + 0.5) * 0.05);
        break;
      }
    }
    if (peaks.size() < 3) {return std::nullopt;}
    std::sort(peaks.begin(), peaks.end());
    return peaks[peaks.size() / 2];
  }

private:
  std::array<std::array<int, 21>, 16> tiles_{};
};

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__DEPTH_GROUND_HPP_
