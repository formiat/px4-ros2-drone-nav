#pragma once

// The planner node's diagnostics as a class of its own (roadmap item 52): a tick's
// line, its file record and its track record, the events' lines, the RViz
// publication and the summary. The node hands it snapshots through the sink it
// owns and reads nothing back; what it reads of the node's other parts is what
// its sources name, and nothing else of the node is in its reach.

#include "drone_city_nav/bounded_worker_pool.hpp"
#include "drone_city_nav/route_3d.hpp"
#include "drone_city_nav/static_route_extension.hpp"
#include "drone_city_nav/transport_latency_ros.hpp"
#include "drone_city_nav/types.hpp"

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>

#include "navigation_diagnostics_sink.hpp"
#include "production_mppi_config.hpp"
#include "production_mppi_diagnostics_snapshot.hpp"
#include "route_planning_coordinator_3d.hpp"
#include "world_pipeline_3d.hpp"

namespace drone_city_nav {

struct DiagnosticsTickView;

// What a summary reads of the node's other parts, taken when it is printed.
struct ProductionMppiSummarySources {
  WorldPipelineStatistics3D world;
  RoutePlanningCoordinatorStatistics3D route_planning;
  StaticRoutePlanningLatencyStats planner_update_latency;
  StaticRoutePlanningLatencyStats route_lead_time;
  BoundedWorkerPoolSnapshot planning_workers;
  BoundedWorkerPoolSnapshot world_workers;
  std::uint64_t horizon_publications{0U};
  std::uint64_t horizon_commit_rejections{0U};
  std::uint64_t horizon_supersession_deferrals{0U};
  std::uint64_t horizon_supersession_grace_replacements{0U};
};

// What the diagnostics read of the node besides the snapshots: the mission's
// goal while no objective names one, and the transport hops into the node.
struct ProductionMppiDiagnosticsSources {
  const Point3& mission_goal;
  const TransportLatencySamples& raw_delivery_ms;
  const TransportLatencySamples& lidar_delivery_ms;
  const std::atomic<std::int64_t>& last_raw_receive_stamp_ns;
  std::function<ProductionMppiSummarySources()> summary;
};

struct ProductionMppiDiagnosticsPublishers {
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
};

class ProductionMppiDiagnostics final {
public:
  ProductionMppiDiagnostics(const ProductionMppiConfig& config,
                            rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger,
                            ProductionMppiDiagnosticsPublishers publishers,
                            ProductionMppiDiagnosticsSources sources);
  ~ProductionMppiDiagnostics();

  ProductionMppiDiagnostics(const ProductionMppiDiagnostics&) = delete;
  ProductionMppiDiagnostics& operator=(const ProductionMppiDiagnostics&) = delete;
  ProductionMppiDiagnostics(ProductionMppiDiagnostics&&) = delete;
  ProductionMppiDiagnostics& operator=(ProductionMppiDiagnostics&&) = delete;

  // The sink the planning tick records into and enqueues its snapshots on.
  [[nodiscard]] NavigationDiagnosticsSink& sink() noexcept {
    return *sink_;
  }

  void publishSummary();

private:
  void process(const ProductionMppiDiagnosticsSnapshot& snapshot);
  void writeFileRecord(const DiagnosticsTickView& view,
                       const NavigationDiagnosticsFileRecordDecision& file_record);
  void logEvents(const ProductionMppiDiagnosticsSnapshot& snapshot,
                 const ConstrainedRouteObservation& route_constraint);
  void publishRviz(const ProductionMppiDiagnosticsSnapshot& snapshot);

  const ProductionMppiConfig& config_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  ProductionMppiDiagnosticsPublishers publishers_;
  ProductionMppiDiagnosticsSources sources_;
  std::int64_t last_info_stamp_ns_{0};
  std::int64_t last_summary_stamp_ns_{0};
  std::optional<ConstrainedRouteObservation> last_route_constraint_observation_;
  std::unique_ptr<NavigationDiagnosticsSink> sink_;
};

} // namespace drone_city_nav
