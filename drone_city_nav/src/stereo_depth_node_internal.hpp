#pragma once

#include "drone_city_nav/stereo_depth_returns.hpp"
#include "drone_city_nav/stereo_lit_range.hpp"
#include "drone_city_nav/thermal_reading.hpp"
#include "drone_city_nav/types.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <numbers>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

// The stereo depth node's helpers (stereo_depth_node.cpp): the frame as grey,
// the noise mask over the disparity, the lone hits' rejection and the report's
// brightness text.
namespace drone_city_nav::stereo_depth_node_internal {

inline constexpr int kSignalWindowPx{9};
inline constexpr std::size_t kLaplacianBins{1024U};
inline constexpr int kNoiseSampleStride{4};
inline constexpr double kSignalOverNoise{2.0};
inline constexpr std::size_t kBrightnessBins{16U};
inline constexpr float kBrightnessBinLevels{16.0F};
inline constexpr std::size_t kMinimumBinSamples{50U};
// A noiseless render still quantizes: never trust less than a level.
inline constexpr double kMinimumNoiseLevels{1.0};

inline constexpr double kLoneHitVoxelM{0.25};
inline constexpr std::uint32_t kLoneHitVoxelLeastHits{2U};

[[nodiscard]] inline std::size_t brightnessBin(const float mean) noexcept {
  return std::min(kBrightnessBins - 1U, static_cast<std::size_t>(std::max(0.0F, mean) /
                                                                 kBrightnessBinLevels));
}

// A match stands where the local standard deviation clears its brightness's noise
// twofold (Immerkaer's operator by sixteenths of the range, A12; r764, r1476).
inline double rejectMatchesWithinNoise(const cv::Mat& grey, cv::Mat& disparity) {
  cv::Mat laplacian;
  const cv::Mat kernel = (cv::Mat_<float>(3, 3) << 1.0F, -2.0F, 1.0F, -2.0F, 4.0F,
                          -2.0F, 1.0F, -2.0F, 1.0F);
  cv::filter2D(grey, laplacian, CV_32F, kernel);
  cv::Mat grey_float;
  grey.convertTo(grey_float, CV_32F);
  cv::Mat mean;
  cv::Mat mean_square;
  const cv::Size window{kSignalWindowPx, kSignalWindowPx};
  cv::boxFilter(grey_float, mean, CV_32F, window);
  cv::boxFilter(grey_float.mul(grey_float), mean_square, CV_32F, window);
  // The operator's response is six noise deviations on a flat patch and far more on
  // an edge; its median is the flat patches' (r765: the mean read texture as noise).
  std::vector<std::size_t> histograms(kBrightnessBins * kLaplacianBins, 0U);
  std::array<std::size_t, kBrightnessBins> samples{};
  for (int row = 1; row + 1 < laplacian.rows; row += kNoiseSampleStride) {
    const float* const values = laplacian.ptr<float>(row);
    const float* const means = mean.ptr<float>(row);
    for (int column = 1; column + 1 < laplacian.cols; column += kNoiseSampleStride) {
      const std::size_t bin = brightnessBin(means[column]);
      ++histograms[bin * kLaplacianBins +
                   std::min<std::size_t>(
                       kLaplacianBins - 1U,
                       static_cast<std::size_t>(std::abs(values[column])))];
      ++samples[bin];
    }
  }
  const auto noiseOf = [&](const std::size_t first_bin, const std::size_t last_bin) {
    std::size_t count{0U};
    for (std::size_t bin = first_bin; bin <= last_bin; ++bin) {
      count += samples[bin];
    }
    std::size_t below{0U};
    for (std::size_t response = 0U; response < kLaplacianBins; ++response) {
      for (std::size_t bin = first_bin; bin <= last_bin; ++bin) {
        below += histograms[bin * kLaplacianBins + response];
      }
      if (2U * below >= count) {
        return 1.4826 * (static_cast<double>(response) + 0.5) / 6.0;
      }
    }
    return 0.0;
  };
  const double noise = noiseOf(0U, kBrightnessBins - 1U);
  // A brightness too rare in the frame to estimate takes the noise of the
  // next darker one (the frame's own for the darkest).
  std::array<float, kBrightnessBins> minimum_variance{};
  double carried = noise;
  for (std::size_t bin = 0U; bin < kBrightnessBins; ++bin) {
    if (samples[bin] >= kMinimumBinSamples) {
      carried = noiseOf(bin, bin);
    }
    minimum_variance[bin] = static_cast<float>(
        std::pow(kSignalOverNoise * std::max(carried, kMinimumNoiseLevels), 2.0));
  }
  for (int row = 0; row < disparity.rows; ++row) {
    const float* const means = mean.ptr<float>(row);
    const float* const squares = mean_square.ptr<float>(row);
    std::int16_t* const values = disparity.ptr<std::int16_t>(row);
    for (int column = 0; column < disparity.cols; ++column) {
      if (squares[column] - means[column] * means[column] <
          minimum_variance[brightnessBin(means[column])]) {
        values[column] = std::int16_t{-16};
      }
    }
  }
  return noise;
}

// A hit alone in its voxel is no surface: the latest scan carried every hit, and
// the matcher's strays (A12) were 98 percent of the hits blocking a route (r1481,
// 159 s of holds in 380); this rule brings them from 33 a frame to the noiseless 9,
// keeping 99 percent of the hits within a voxel of the truth (r1476, r782). A
// surface within the confident depth puts 19 rays in a voxel at 5.2 m.
inline std::size_t rejectLoneHits(std::vector<StereoDepthReturn>& returns) {
  std::unordered_map<std::uint64_t, std::uint32_t> hits_by_voxel;
  const auto voxel = [](const Point3& point) {
    const auto coordinate = [](const double value) {
      return static_cast<std::uint64_t>(
                 static_cast<std::int64_t>(std::floor(value / kLoneHitVoxelM)) +
                 (1LL << 20U)) &
             ((1ULL << 21U) - 1ULL);
    };
    return (coordinate(point.x) << 42U) | (coordinate(point.y) << 21U) |
           coordinate(point.z);
  };
  for (const StereoDepthReturn& stereo_return : returns) {
    if (stereo_return.hit) {
      ++hits_by_voxel[voxel(stereo_return.point)];
    }
  }
  return std::erase_if(returns, [&](const StereoDepthReturn& stereo_return) {
    return stereo_return.hit &&
           hits_by_voxel[voxel(stereo_return.point)] < kLoneHitVoxelLeastHits;
  });
}

[[nodiscard]] inline cv::Mat grey(const sensor_msgs::msg::Image& image) {
  // The matcher reads the buffer only; OpenCV has no const view of one.
  auto* const data = const_cast<std::uint8_t*>(image.data.data());
  if (image.encoding == "mono8") {
    return cv::Mat{static_cast<int>(image.height), static_cast<int>(image.width),
                   CV_8UC1, data, image.step};
  }
  const cv::Mat rgb{static_cast<int>(image.height), static_cast<int>(image.width),
                    CV_8UC3, data, image.step};
  cv::Mat result;
  cv::cvtColor(rgb, result, cv::COLOR_RGB2GRAY);
  return result;
}

[[nodiscard]] inline std::string
brightnessByMetreText(const std::array<double, LitRangeTracker::kMetres>& brightness) {
  std::string text;
  for (std::size_t metre = 0U; metre < brightness.size(); ++metre) {
    text +=
        (metre == 0U ? "" : "/") +
        std::to_string(brightness[metre] < 0.0 ? -1L : std::lround(brightness[metre]));
  }
  return text;
}

// The heat mark's log line (K49): the rays laid, the range, the hot centre's
// bearing in the frame, the pixels and the source's fix.
[[nodiscard]] inline std::string heatMarksText(const std::size_t rays,
                                               const double range_m,
                                               const ThermalReading& reading,
                                               const HeatSourceFix& fix) {
  const std::optional<Point3> point = fix.point();
  const Point3 at = point.value_or(Point3{});
  std::array<char, 256> text{};
  std::snprintf(
      text.data(), text.size(),
      "HEAT_SOURCE_MARKS rays=%zu range_m=%.2f az_deg=%.1f el_deg=%.1f pixels=%zu "
      "share=%.4f fix=%d bearings=%zu baseline_m=%.1f residual_deg=%.1f "
      "fix_m=(%.1f,%.1f,%.1f)",
      rays, range_m,
      std::atan2(-reading.direction.y, reading.direction.x) * 180.0 / std::numbers::pi,
      std::asin(std::clamp(reading.direction.z, -1.0, 1.0)) * 180.0 / std::numbers::pi,
      reading.hot_pixels, reading.hot_share, point.has_value() ? 1 : 0, fix.bearings(),
      fix.baselineM(), fix.residualRad() * 180.0 / std::numbers::pi, at.x, at.y, at.z);
  return std::string{text.data()};
}

// The mission's words on the heat source (K49): seen, with the range read and
// the pixels, or gone.
[[nodiscard]] inline std::string
heatEventText(const std::optional<ThermalReading>& heat, const double range_m) {
  if (!heat.has_value()) {
    return "HEAT_SOURCE seen=false";
  }
  return "HEAT_SOURCE seen=true range_m=" + std::to_string(range_m) +
         " pixels=" + std::to_string(heat->hot_pixels);
}

// The estimate's poses of the last seconds (7.5 Hz: forty hold five) and the
// pose at a stamp, interpolated between its neighbours (the orientation by
// slerp); a stamp past the latest by `kPoseStaleS` at most takes the latest,
// one further off has none.
struct TimedPose {
  double stamp_s;
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
};

inline constexpr std::size_t kPosesKept{40U};

// An integer parameter as an int: rclcpp keeps integers in 64 bits.
[[nodiscard]] inline int intParameter(rclcpp::Node& node, const std::string& name,
                                      const int value) {
  return static_cast<int>(node.declare_parameter<std::int64_t>(name, value));
}

inline constexpr double kPoseStaleS{0.15};

[[nodiscard]] inline std::optional<TimedPose> poseAt(const std::deque<TimedPose>& poses,
                                                     const double stamp_s) {
  for (std::size_t index = 1U; index < poses.size(); ++index) {
    const TimedPose& before = poses[index - 1U];
    const TimedPose& after = poses[index];
    if (before.stamp_s <= stamp_s && stamp_s <= after.stamp_s) {
      const double share =
          after.stamp_s > before.stamp_s
              ? (stamp_s - before.stamp_s) / (after.stamp_s - before.stamp_s)
              : 0.0;
      return TimedPose{stamp_s,
                       before.position + share * (after.position - before.position),
                       before.orientation.slerp(share, after.orientation)};
    }
  }
  if (!poses.empty() && std::abs(poses.back().stamp_s - stamp_s) <= kPoseStaleS) {
    return poses.back();
  }
  return std::nullopt;
}

// The mean grey of the matched pixels in each metre of depth, 0 to 8 m (-1
// where none matched): what the carried light gives a surface at each distance.
[[nodiscard]] inline std::array<double, LitRangeTracker::kMetres>
matchedBrightnessByMetre(const cv::Mat& grey, const cv::Mat& disparity,
                         const StereoPairGeometry& geometry,
                         const std::size_t pixel_stride) {
  constexpr std::size_t kMetres{LitRangeTracker::kMetres};
  std::array<double, kMetres> sum{};
  std::array<std::size_t, kMetres> count{};
  const auto stride = static_cast<int>(pixel_stride);
  for (int row = 0; row < disparity.rows; row += stride) {
    for (int column = 0; column < disparity.cols; column += stride) {
      const std::int16_t disparity_16 = disparity.at<std::int16_t>(row, column);
      if (disparity_16 <= 0) {
        continue;
      }
      const double depth_m =
          16.0 * geometry.focal_px * geometry.baseline_m / disparity_16;
      const auto metre = static_cast<std::size_t>(depth_m);
      if (metre < kMetres) {
        sum[metre] += grey.at<std::uint8_t>(row, column);
        ++count[metre];
      }
    }
  }
  std::array<double, kMetres> brightness{};
  for (std::size_t metre = 0U; metre < kMetres; ++metre) {
    brightness[metre] =
        count[metre] == 0U ? -1.0 : sum[metre] / static_cast<double>(count[metre]);
  }
  return brightness;
}

// The pending heat bearings (a frame's stamp and direction) the poses now
// bracket, each with its pose; the rest wait.
[[nodiscard]] inline std::vector<std::pair<TimedPose, Point3>>
resolveBearings(const std::deque<TimedPose>& poses,
                std::deque<std::pair<double, Point3>>& pending) {
  std::vector<std::pair<TimedPose, Point3>> resolved;
  while (!pending.empty() && !poses.empty() &&
         pending.front().first <= poses.back().stamp_s) {
    const std::optional<TimedPose> pose = poseAt(poses, pending.front().first);
    if (pose.has_value()) {
      resolved.emplace_back(*pose, pending.front().second);
    }
    pending.pop_front();
  }
  return resolved;
}

// The ring's scan nearest the pair's moment within the tolerance (a pair takes
// longer to match than a scan to arrive), under the scans' lock.
[[nodiscard]] inline sensor_msgs::msg::PointCloud2::ConstSharedPtr
nearestScan(const std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr>& scans,
            const rclcpp::Time& stamp, const double tolerance_s, std::mutex& lock) {
  const std::scoped_lock guard{lock};
  sensor_msgs::msg::PointCloud2::ConstSharedPtr best;
  double best_s{tolerance_s};
  for (const sensor_msgs::msg::PointCloud2::ConstSharedPtr& scan : scans) {
    const double apart_s = std::abs(
        (rclcpp::Time{scan->header.stamp, stamp.get_clock_type()} - stamp).seconds());
    if (apart_s <= best_s) {
      best_s = apart_s;
      best = scan;
    }
  }
  return best;
}

// The heat source's range (K49): the nearer of the hits in the hot cone and
// the ceiling, which is the fix's range where there is one, else the body's
// apparent size (`size_range_m` keeps the last size through a frame the edge
// cuts); `error_m` is set to the error the mark and the bound allow, a share
// of a range by size (r2255: 3.92 m at the nearest), a metre otherwise.
[[nodiscard]] inline double
heatRange(const ThermalReading& heat, const std::span<const StereoDepthReturn> returns,
          const double cone_margin_rad, const std::optional<double> fix_range_m,
          const double size_error_share, double& size_range_m, double& error_m) {
  size_range_m = heat.range_by_size_m > 0.0 ? heat.range_by_size_m : size_range_m;
  // No fix, no size yet (the body cut by the frame's edge from the first frame on,
  // r2289) and no hits: no range, nothing laid and nothing bounded, rather than
  // a nought that put the whole ball round the vehicle.
  const double ceiling_m = fix_range_m.has_value() ? *fix_range_m
                           : size_range_m > 0.0
                               ? size_range_m
                               : std::numeric_limits<double>::infinity();
  const double range_m = heatSourceRangeM(heat, returns, cone_margin_rad, ceiling_m);
  if (!std::isfinite(range_m)) {
    error_m = 1.0;
    return std::numeric_limits<double>::quiet_NaN();
  }
  const bool by_size = !fix_range_m.has_value() && range_m >= size_range_m;
  error_m = by_size ? size_error_share * range_m : 1.0;
  return range_m;
}

// The thermal core's frame as its driver publishes it (mono16, hundredths of a
// kelvin) read for a source; none for another encoding or a short frame.
[[nodiscard]] inline std::optional<ThermalReading>
readThermalImage(const sensor_msgs::msg::Image& image,
                 const ThermalReadingConfig& config) {
  const std::size_t pixels = static_cast<std::size_t>(image.width) * image.height;
  if (image.encoding != "mono16" || pixels == 0U || image.data.size() < 2U * pixels) {
    return std::nullopt;
  }
  std::vector<std::uint16_t> kelvin_hundredths(pixels);
  std::memcpy(kelvin_hundredths.data(), image.data.data(), 2U * pixels);
  return readThermalFrame(kelvin_hundredths, image.width, image.height, config);
}

// The frame's warm regions (roadmap item 21, specification K64); none for
// another encoding or a short frame.
[[nodiscard]] inline std::vector<ThermalBody>
readThermalBodiesImage(const sensor_msgs::msg::Image& image,
                       const ThermalReadingConfig& source,
                       const ThermalBodyConfig& config) {
  const std::size_t pixels = static_cast<std::size_t>(image.width) * image.height;
  if (image.encoding != "mono16" || pixels == 0U || image.data.size() < 2U * pixels) {
    return {};
  }
  std::vector<std::uint16_t> kelvin_hundredths(pixels);
  std::memcpy(kelvin_hundredths.data(), image.data.data(), 2U * pixels);
  return readThermalBodies(kelvin_hundredths, image.width, image.height, source,
                           config);
}

// A return within this of a sighted body's silhouette is its own: the core's
// pixel is 0.36 degrees and the frame and the returns are a tenth of a second
// apart at most.
inline constexpr double kBodySilhouetteMarginRad{0.02};
// And within this of its range: a person's own depth and the range's error.
inline constexpr double kBodyDepthM{0.75};
// A body laid by its size is sampled a voxel of the memory apart.
inline constexpr double kBodySilhouetteStepM{0.25};

// The core's warm regions and the bodies ranged of them, for the log's
// BODY_SIGHTINGS line: each region's bearing in degrees, its extent, its
// pixels and the range its size gives; each body's bearing and range. What
// the memory's marked returns stand on (a second body read on the corridor's
// wall for a hundred scans, r3609; one laid at half its range, r3676).
[[nodiscard]] inline std::string
bodySightingsText(const std::vector<ThermalBody>& regions,
                  const std::vector<ThermalBodySighting>& bodies) {
  const auto degrees = [](const double radians) {
    return radians * 180.0 / std::numbers::pi;
  };
  const auto azimuth = [&](const Point3& p) { return degrees(std::atan2(p.y, p.x)); };
  const auto elevation = [&](const Point3& p) {
    return degrees(std::atan2(p.z, std::hypot(p.x, p.y)));
  };
  std::string text;
  std::array<char, 96> item{};
  for (const ThermalBody& region : regions) {
    std::snprintf(item.data(), item.size(), " [%.1f %.1f w%.1f h%.1f px%zu size%.1f]",
                  azimuth(region.direction), elevation(region.direction),
                  degrees(region.width_rad), degrees(region.height_rad),
                  region.warm_pixels, region.range_by_size_m);
    text += item.data();
  }
  text += " ->";
  for (const ThermalBodySighting& body : bodies) {
    std::snprintf(item.data(), item.size(), " [%.1f %.1f r%.2f]",
                  azimuth(body.direction), elevation(body.direction), body.range_m);
    text += item.data();
  }
  return text;
}

// The mission's words on warm bodies (K64), the heat source's line with a
// class: how many the core and the returns sight, and the nearest.
[[nodiscard]] inline std::string
bodyEventText(const std::vector<ThermalBodySighting>& bodies) {
  if (bodies.empty()) {
    return "HEAT_SOURCE class=body seen=false";
  }
  double nearest_m = bodies.front().range_m;
  for (const ThermalBodySighting& body : bodies) {
    nearest_m = std::min(nearest_m, body.range_m);
  }
  return "HEAT_SOURCE class=body seen=true bodies=" + std::to_string(bodies.size()) +
         " range_m=" + std::to_string(nearest_m);
}

} // namespace drone_city_nav::stereo_depth_node_internal
