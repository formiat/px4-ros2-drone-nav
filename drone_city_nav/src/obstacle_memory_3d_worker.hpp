#pragma once

#include "drone_city_nav/dynamic_agent_lidar_state.hpp"
#include "drone_city_nav/latest_value_mailbox.hpp"
#include "drone_city_nav/mapping_lifecycle.hpp"
#include "drone_city_nav/msg/moving_body_evidence3_d.hpp"
#include "drone_city_nav/obstacle_memory_3d.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include "obstacle_memory_transport_3d.hpp"

namespace drone_city_nav {

struct PersistentLidarScan3D {
  Point3 origin_map{};
  std::vector<LidarBeam3D> beams;
  // The frame of the sensor that reads bodies, at this scan's pose.
  BodyReadingView3D body_view{};
  // How far this scan's returns are placed (LidarScan3DView); nought: the
  // configuration's range.
  double maximum_range_m{0.0};
  DynamicAgentLidarFilterPlan dynamic_filter_plan;
  std::int64_t acquisition_stamp_ns{0};
  std::chrono::steady_clock::time_point enqueued_at{};
  double altitude_m{0.0};
  std::size_t source_beams{0U};
  std::size_t projection_invalid{0U};
  std::size_t self_filtered{0U};
  std::size_t persistent_self_filtered{0U};
  std::size_t unobservable_on_path{0U};
  // Roadmap item 18 stage 0: the scan's beams read as an aerosol's and as
  // dropout bundles.
  std::size_t aerosol_beams{0U};
  std::size_t thin_aerosol_beams{0U};
  std::size_t dropout_beams{0U};
  std::size_t cooperative_filtered{0U};
  bool altitude_valid{false};
  bool publish_debug{false};
  // The autopilot's frame the scan's poses are in, and the autopilot's reset
  // counters the memory had seen when it posed the scan (specification K77).
  std::uint64_t frame_epoch{0U};
  std::uint8_t xy_reset_counter{0U};
  std::uint8_t z_reset_counter{0U};
};

class ObstacleMemory3DWorker final {
public:
  ObstacleMemory3DWorker(rclcpp::Node& node, const GridBounds3D& bounds,
                         const ObstacleMemory3DConfig& memory_config,
                         double minimum_mapping_altitude_m, std::string frame_id,
                         bool gazebo_aligned_rviz_axes_swapped,
                         std::size_t scan_queue_capacity = 8U,
                         const OccupancyGrid3D* prior = nullptr);
  ~ObstacleMemory3DWorker();

  ObstacleMemory3DWorker(const ObstacleMemory3DWorker&) = delete;
  ObstacleMemory3DWorker& operator=(const ObstacleMemory3DWorker&) = delete;
  ObstacleMemory3DWorker(ObstacleMemory3DWorker&&) = delete;
  ObstacleMemory3DWorker& operator=(ObstacleMemory3DWorker&&) = delete;

  void updateArmed(bool armed) noexcept;
  [[nodiscard]] bool enqueue(PersistentLidarScan3D scan);

private:
  void workerLoop(std::stop_token stop_token);
  void process(PersistentLidarScan3D scan);
  void publishMovingBodies(std::int64_t acquisition_stamp_ns);
  void logNearestBodies(const Point3& origin);

  rclcpp::Node& node_;
  ObstacleMemory3D memory_;
  MappingLifecycle mapping_lifecycle_;
  ObstacleMemoryTransport3D transport_;
  // The bodies the memory follows moving (K66), to the planner with every
  // scan.
  rclcpp::Publisher<msg::MovingBodyEvidence3D>::SharedPtr moving_body_pub_;
  std::uint64_t moving_body_sequence_{0U};
  std::string frame_id_;
  BoundedFifoMailbox<PersistentLidarScan3D> mailbox_;
  std::atomic<bool> armed_seen_{false};
  std::atomic<bool> armed_{false};
  std::atomic<std::uint64_t> dropped_scans_{0U};
  // The autopilot's frame the memory is built in (specification K77).
  std::uint64_t frame_epoch_{0U};
  std::jthread worker_;
};

} // namespace drone_city_nav
