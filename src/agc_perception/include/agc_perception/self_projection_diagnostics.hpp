#ifndef AGC_PERCEPTION__SELF_PROJECTION_DIAGNOSTICS_HPP_
#define AGC_PERCEPTION__SELF_PROJECTION_DIAGNOSTICS_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace agc_perception
{

enum class SelfProjectionStage
{
  kDepthStampMismatch,
  kInvalidDepth,
  kDepthEdge,
  kInvalidProjection,
  kBelowHeight,
  kPublished,
};

struct SelfProjectionPixel
{
  int u;
  int v;
  SelfProjectionStage stage;
  std::optional<std::array<double, 3>> world;
};

struct SelfProjectionDiagnostics
{
  int64_t label_stamp_ns;
  std::optional<int64_t> depth_stamp_ns;
  uint32_t width;
  uint32_t height;
  std::vector<SelfProjectionPixel> pixels;

  std::string json(const std::string & frame_rejection) const
  {
    constexpr std::array<const char *, 6> stage_names{
      "depth_stamp_mismatch", "invalid_depth", "depth_edge",
      "invalid_projection", "below_height", "published"};
    std::array<size_t, stage_names.size()> counts{};
    for (const auto & pixel : pixels) {
      ++counts[static_cast<size_t>(pixel.stage)];
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    out << "{\"label_stamp_ns\":" << label_stamp_ns << ",\"depth_stamp_ns\":";
    if (depth_stamp_ns) {out << *depth_stamp_ns;} else {out << "null";}
    out << ",\"width\":" << width << ",\"height\":" << height
        << ",\"frame_rejection\":" << std::quoted(frame_rejection)
        << ",\"label_pixels\":" << pixels.size() << ",\"stages\":{";
    for (size_t i = 0; i < stage_names.size(); ++i) {
      if (i > 0) {out << ',';}
      out << std::quoted(stage_names[i]) << ':' << counts[i];
    }
    out << "},\"columns\":[\"u\",\"v\",\"stage\",\"x\",\"y\",\"z\"],\"pixels\":[";
    bool first = true;
    for (const auto & pixel : pixels) {
      if (!first) {out << ',';}
      first = false;
      out << '[' << pixel.u << ',' << pixel.v << ','
          << std::quoted(stage_names[static_cast<size_t>(pixel.stage)]);
      if (pixel.world) {
        for (double coordinate : *pixel.world) {
          out << ',';
          if (std::isfinite(coordinate)) {out << coordinate;} else {out << "null";}
        }
      } else {
        out << ",null,null,null";
      }
      out << ']';
    }
    out << "]}";
    return out.str();
  }
};

}  // namespace agc_perception

#endif  // AGC_PERCEPTION__SELF_PROJECTION_DIAGNOSTICS_HPP_
