#ifndef AGC_GROUND__GROUND_COSTMAP_HPP_
#define AGC_GROUND__GROUND_COSTMAP_HPP_

#include <stdexcept>

#include "agc_ground/inflation_field.hpp"

namespace agc_ground
{

class GroundCostmap
{
public:
  GroundCostmap(InflationParams params, double scaling, bool enabled = true)
  : params_(params), scaling_(scaling), enabled_(enabled)
  {
    if (!std::isfinite(params_.robot_radius_m) || params_.robot_radius_m < 0.0 ||
      !std::isfinite(params_.inflation_radius_m) ||
      params_.inflation_radius_m < params_.robot_radius_m ||
      !std::isfinite(scaling_) || scaling_ < 0.0)
    {
      throw std::invalid_argument("Invalid ground map inflation parameters");
    }
  }

  bool update(int width, int height, double resolution, const std::vector<int8_t> & geometry)
  {
    const bool dimensions_changed =
      width != width_ || height != height_ || resolution != resolution_;
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    risk_ = geometry;
    if (!enabled_) {return false;}

    bool rebuild = dimensions_changed || occupied_.size() != geometry.size();
    occupied_.resize(geometry.size());
    for (size_t i = 0; i < geometry.size(); ++i) {
      const uint8_t occupied = geometry[i] == 100;
      rebuild |= (occupied_[i] != occupied);
      occupied_[i] = occupied;
    }
    if (rebuild) {distances_ = distanceFieldMeters(width, height, resolution, occupied_);}
    for (size_t i = 0; i < geometry.size(); ++i) {
      if (geometry[i] != 0 && geometry[i] != 100) {
        risk_[i] = -1;
      } else {
        const float distance = distances_[i];
        risk_[i] = riskToGridValue(classifyRisk(distance, params_), distance, params_, scaling_);
      }
    }
    return rebuild;
  }

  const std::vector<int8_t> & risk() const {return risk_;}

  bool permitsSelfOcclusion(size_t index, const std::vector<uint32_t> & external) const
  {
    if (index >= risk_.size() || risk_[index] != -1 ||
      (enabled_ && classifyRisk(distances_[index], params_) >= PlanRisk::kInscribed))
    {
      return false;
    }
    if (external.empty()) {return true;}
    const int x = static_cast<int>(index % width_), y = static_cast<int>(index / width_);
    const int radius = enabled_ ?
      static_cast<int>(std::min(std::ceil(params_.robot_radius_m / resolution_),
        static_cast<double>(std::max(width_, height_)))) : 0;
    for (int ny = std::max(0, y - radius); ny <= std::min(height_ - 1, y + radius); ++ny) {
      for (int nx = std::max(0, x - radius); nx <= std::min(width_ - 1, x + radius); ++nx) {
        const auto candidate = static_cast<uint32_t>(static_cast<size_t>(ny) * width_ + nx);
        if (((nx == x && ny == y) || classifyRisk(
          std::hypot(nx - x, ny - y) * resolution_, params_) >= PlanRisk::kInscribed) &&
          std::binary_search(external.begin(), external.end(), candidate))
        {
          return false;
        }
      }
    }
    return true;
  }

private:
  InflationParams params_;
  double scaling_;
  bool enabled_;
  int width_{0}, height_{0};
  double resolution_{0.0};
  std::vector<uint8_t> occupied_;
  std::vector<float> distances_;
  std::vector<int8_t> risk_;
};

}  // namespace agc_ground

#endif  // AGC_GROUND__GROUND_COSTMAP_HPP_
