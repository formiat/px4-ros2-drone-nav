#include "drone_city_nav/autopilot_state.hpp"
#include "drone_city_nav/autopilot_state_source.hpp"
#include "drone_city_nav/footprint_geometry_3d.hpp"
#include "drone_city_nav/msg/latest_sensor_obstacle_scan.hpp"
#include "drone_city_nav/msg/navigation_progress.hpp"
#include "drone_city_nav/msg/raw_obstacle_delta3_d.hpp"
#include "drone_city_nav/msg/raw_obstacle_snapshot3_d.hpp"
#include "drone_city_nav/operator_command.hpp"
#include "drone_city_nav/point_plane_map_3d.hpp"
#include "drone_city_nav/px4_map_frame_transform.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <Eigen/Core>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <future>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "inspection_passes.hpp"
#include "survey_mission.hpp"

namespace drone_city_nav {

// The survey mission's node (roadmap item 34): the memory, the vehicle's pose
// and the clock in, the survey's commands out on the operator's channel (K31),
// where the mission monitor turns them into the planner's objective; the
// monitor stays the one publisher of objectives (item 12). A command is sent
// until the monitor's event echoes it. The survey stops commanding once the
// monitor reports a result or gives the goal up for home itself (K32).
//
// The inspection (roadmap item 47) is its mode: no volume at the launch; the
// operator's `inspect` command, once the monitor echoes it, names the object's
// box and the distance. The survey of the box grown by the distance comes
// first, so that a face the sensor has not seen is looked at, not guessed (a
// survey that finds nothing to fly to from outside that volume begins again at
// the volume's nearest point);
// then the passes: the viewpoints of the object's measured surface
// (inspection_passes.hpp), each flown to by its approach, a frame logged at
// each with the pose and the time; then home. The surface's planes are the
// mission's own map of the depth points the memory takes, as the memory placed
// them (its latest scan: the points in the body's frame and the body's pose).
class SurveyMissionNode final : public rclcpp::Node {
public:
  SurveyMissionNode()
      : Node{"survey_mission_node"} {
    px4_map_transform_ = Px4MapFrameTransform{
        .map_origin = Point3{declare_parameter<double>("px4_local_origin_x_m", 54.0),
                             declare_parameter<double>("px4_local_origin_y_m", 54.0),
                             declare_parameter<double>("px4_local_origin_z_m", 0.0)},
        .m00 = declare_parameter<double>("px4_to_map_m00", 1.0),
        .m01 = declare_parameter<double>("px4_to_map_m01", 0.0),
        .m10 = declare_parameter<double>("px4_to_map_m10", 0.0),
        .m11 = declare_parameter<double>("px4_to_map_m11", 1.0),
    };
    px4_map_transform_.validate();
    SurveyConfig config;
    // The inspection's volume is its command's.
    inspection_ = declare_parameter<bool>("inspection_mission", false);
    if (!inspection_) {
      const std::vector<double> volume = declare_parameter<std::vector<double>>(
          "survey_volume_m", std::vector<double>{});
      if (volume.size() != 6U) {
        throw std::invalid_argument{"survey_volume_m must hold six values"};
      }
      for (const double value : volume) {
        if (!std::isfinite(value)) {
          throw std::invalid_argument{"survey_volume_m must be finite"};
        }
      }
      config.volume_minimum = Point3{volume[0], volume[1], volume[2]};
      config.volume_maximum = Point3{volume[3], volume[4], volume[5]};
      if (volume[0] >= volume[3] || volume[1] >= volume[4] || volume[2] >= volume[5]) {
        throw std::invalid_argument{"survey_volume_m must be a box"};
      }
    }
    config.envelope = FlightEnvelopeConfig{
        .minimum_target_z_m = declare_parameter<double>("minimum_target_z_m", 1.0),
        .maximum_target_z_m = declare_parameter<double>("maximum_target_z_m", 32.0),
    };
    config.body_radius_m = SweptFootprintConfig{}.body_radius_m;
    config.sensor_reach_m = declare_parameter<double>("sensor_reach_m", 6.4);
    config.sensor_horizontal_fov_rad =
        declare_parameter<double>("sensor_horizontal_fov_rad", 2.0944);
    config.sensor_vertical_fov_rad =
        declare_parameter<double>("sensor_vertical_fov_rad", 1.8326);
    config.capture_radius_m =
        declare_parameter<double>("mission_goal_capture_radius_m", 2.0);
    const std::int64_t minimum_cells =
        declare_parameter<std::int64_t>("frontier_cluster_minimum_cells", 8);
    const std::int64_t budget =
        declare_parameter<std::int64_t>("flood_voxel_budget", 20'000'000);
    if (minimum_cells < 1 || budget < 1) {
      throw std::invalid_argument{
          "the cluster's minimum and the flood's budget must be positive"};
    }
    config.cluster_minimum_cells = static_cast<std::size_t>(minimum_cells);
    config.flood_voxel_budget = static_cast<std::size_t>(budget);
    reading_period_s_ = declare_parameter<double>("reading_period_s", 2.0);
    survey_config_ = config;
    passes_.camera_horizontal_fov_rad =
        declare_parameter<double>("inspection_camera_horizontal_fov_rad", 2.0944);
    passes_.camera_vertical_fov_rad =
        declare_parameter<double>("inspection_camera_vertical_fov_rad", 1.8326);
    passes_.camera_height_m =
        declare_parameter<double>("inspection_camera_height_m", 0.0);
    passes_.clearance_m = SweptFootprintConfig{}.radius_m;
    passes_.envelope_lower_m = SweptFootprintConfig{}.lower_extent_m;
    passes_.envelope_upper_m = SweptFootprintConfig{}.upper_extent_m;
    // The approach starts beyond the capture radius (inspection_passes.hpp).
    passes_.approach_m = config.capture_radius_m + 0.5;
    if (!inspection_) {
      mission_ = std::make_unique<SurveyMission>(config);
    }
    RCLCPP_INFO(get_logger(),
                "SURVEY_CONFIG inspection=%s volume=(%.1f,%.1f,%.1f)..(%.1f,%.1f,%.1f) "
                "reach_m=%.1f fov_rad=(%.2f,%.2f) camera_fov_rad=(%.2f,%.2f) "
                "cluster_minimum_cells=%zu budget=%zu",
                inspection_ ? "true" : "false", config.volume_minimum.x,
                config.volume_minimum.y, config.volume_minimum.z,
                config.volume_maximum.x, config.volume_maximum.y,
                config.volume_maximum.z, config.sensor_reach_m,
                config.sensor_horizontal_fov_rad, config.sensor_vertical_fov_rad,
                passes_.camera_horizontal_fov_rad, passes_.camera_vertical_fov_rad,
                config.cluster_minimum_cells, config.flood_voxel_budget);

    const auto px4_qos =
        rclcpp::QoS{rclcpp::KeepLast{10}}.best_effort().durability_volatile();
    autopilot_state_source_ = std::make_unique<AutopilotStateSource>(
        *this, px4_map_transform_,
        AutopilotStateTopics{
            .local_state = declare_parameter<std::string>(
                "px4_local_position_topic", "/fmu/out/vehicle_local_position"),
        },
        px4_qos,
        AutopilotStateCallbacks{
            .local_state =
                [this](const AutopilotLocalState& message) { onLocalState(message); },
        });
    operator_command_pub_ = create_publisher<std_msgs::msg::String>(
        declare_parameter<std::string>("operator_command_topic",
                                       "/drone_city_nav/operator_command"),
        rclcpp::QoS{10}.reliable().transient_local());
    mission_event_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("mission_event_topic",
                                       "/drone_city_nav/mission_events"),
        // Best effort and volatile: compatible with every publisher of the
        // events (r2801: one offered a QoS a reliable subscription refused); a
        // dropped echo is sent again.
        rclcpp::QoS{50}.best_effort().durability_volatile(),
        [this](const std_msgs::msg::String::SharedPtr event) {
          onMissionEvent(event->data);
        });
    memory_snapshot_sub_ = create_subscription<msg::RawObstacleSnapshot3D>(
        declare_parameter<std::string>("raw_obstacle_snapshot_3d_topic",
                                       "/drone_city_nav/raw_obstacle_snapshot_3d"),
        rclcpp::QoS{1}.reliable().transient_local(),
        [this](const msg::RawObstacleSnapshot3D::SharedPtr message) {
          onMemorySnapshot(*message);
        });
    memory_delta_sub_ = create_subscription<msg::RawObstacleDelta3D>(
        declare_parameter<std::string>("raw_obstacle_delta_3d_topic",
                                       "/drone_city_nav/raw_obstacle_delta_3d"),
        rclcpp::QoS{1}.best_effort().transient_local(),
        [this](const msg::RawObstacleDelta3D::SharedPtr message) {
          onMemoryDelta(*message);
        });
    // The planner's route to the goal: NaN while no committed route reaches it.
    navigation_progress_sub_ = create_subscription<msg::NavigationProgress>(
        declare_parameter<std::string>("navigation_progress_topic",
                                       "/drone_city_nav/mppi/navigation_progress"),
        rclcpp::QoS{1}.reliable(),
        [this](const msg::NavigationProgress::SharedPtr progress) {
          const std::int64_t now_ns = now().nanoseconds();
          if (!pending_ && mission_ != nullptr) {
            mission_->recordRoute(std::isfinite(progress->route_remaining_m),
                                  progress->route_remaining_m, now_ns);
          }
          // The route to the goal sent last: the planner's word once it has had
          // the goal for a while (its word just after is on the goal before).
          route_remaining_m_ =
              !pending_ && static_cast<double>(now_ns - goal_accepted_ns_) * 1.0e-9 >=
                               kRouteSettleS
                  ? progress->route_remaining_m
                  : std::numeric_limits<double>::quiet_NaN();
        });
    if (inspection_) {
      scan_sub_ = create_subscription<msg::LatestSensorObstacleScan>(
          declare_parameter<std::string>("latest_sensor_obstacle_scan_topic",
                                         "/drone_city_nav/latest_sensor_obstacle_scan"),
          rclcpp::SensorDataQoS{},
          [this](const msg::LatestSensorObstacleScan::SharedPtr scan) {
            onScan(*scan);
          });
    }
    timer_ = create_timer(std::chrono::milliseconds{500}, [this] { tick(); });
  }

private:
  static void
  applyMemoryChunks(ObservedOccupancyGrid3D& grid,
                    const std::vector<msg::ObservedObstacleChunk3D>& chunks) {
    for (const msg::ObservedObstacleChunk3D& message : chunks) {
      ObservedOccupancyGrid3D::Chunk chunk;
      chunk.observed = message.observed_words;
      chunk.occupied = message.occupied_words;
      static_cast<void>(grid.replaceChunk(
          OccupancyChunkIndex3D{message.x, message.y, message.z}, chunk));
    }
  }

  void onMemorySnapshot(const msg::RawObstacleSnapshot3D& snapshot) {
    const GridBounds3D bounds{
        .origin_x = snapshot.origin_x_m,
        .origin_y = snapshot.origin_y_m,
        .origin_z = snapshot.origin_z_m,
        .resolution_m = snapshot.resolution_m,
        .width_cells = static_cast<int>(snapshot.width_cells),
        .height_cells = static_cast<int>(snapshot.height_cells),
        .depth_cells = static_cast<int>(snapshot.depth_cells),
    };
    if (!std::isfinite(bounds.resolution_m) || bounds.resolution_m <= 0.0 ||
        bounds.width_cells <= 0 || bounds.height_cells <= 0 ||
        bounds.depth_cells <= 0 ||
        static_cast<int>(snapshot.chunk_size_cells) !=
            ObservedOccupancyGrid3D::kChunkSize) {
      return;
    }
    auto grid = std::make_shared<ObservedOccupancyGrid3D>(bounds);
    applyMemoryChunks(*grid, snapshot.chunks);
    memory_ = std::move(grid);
    memory_producer_instance_id_ = snapshot.producer_instance_id;
    memory_base_revision_ = snapshot.obstacle_snapshot_revision;
    if (mission_ != nullptr) {
      mission_->setMemory(memory_);
    }
  }

  void onMemoryDelta(const msg::RawObstacleDelta3D& delta) {
    if (memory_ == nullptr ||
        delta.producer_instance_id != memory_producer_instance_id_ ||
        delta.base_snapshot_revision != memory_base_revision_) {
      return;
    }
    // The reading runs on another thread over a grid of its own: a delta
    // writes a fresh grid object, whose untouched chunks share the storage.
    auto grid = std::make_shared<ObservedOccupancyGrid3D>(*memory_);
    applyMemoryChunks(*grid, delta.chunks);
    memory_ = std::move(grid);
    if (mission_ != nullptr) {
      mission_->setMemory(memory_);
    }
  }

  void onLocalState(const AutopilotLocalState& message) {
    if (!message.position_valid || !message.altitude_valid ||
        !std::isfinite(message.position.x) || !std::isfinite(message.position.y) ||
        !std::isfinite(message.position.z)) {
      return;
    }
    position_ = message.position;
    position_valid_ = true;
    yaw_rad_ = message.yaw_rad;
    heading_valid_ = message.heading_valid && std::isfinite(message.yaw_rad);
    speed_mps_ =
        message.velocity_valid
            ? std::hypot(message.velocity.x, message.velocity.y, message.velocity.z)
            : std::numeric_limits<double>::infinity();
    way_.moved(position_);
    if (mission_ != nullptr) {
      mission_->recordPose(message.position, message.yaw_rad, heading_valid_,
                           now().nanoseconds());
    }
  }

  // The depth points of the memory's latest scan inside the object's box and a
  // metre round it, where the memory placed them, into the mission's planes.
  void onScan(const msg::LatestSensorObstacleScan& scan) {
    if (!inspecting_ || passive_) {
      return;
    }
    const auto& o = scan.frame_origin_map;
    const auto& ax = scan.body_x_axis_map;
    const auto& ay = scan.body_y_axis_map;
    const auto& az = scan.body_z_axis_map;
    std::vector<Eigen::Vector3d> points;
    std::vector<Point3> returns;
    for (const geometry_msgs::msg::Point32& body : scan.hit_points_body_frd) {
      const Eigen::Vector3d point{o.x + body.x * ax.x + body.y * ay.x + body.z * az.x,
                                  o.y + body.x * ax.y + body.y * ay.y + body.z * az.y,
                                  o.z + body.x * ax.z + body.y * ay.z + body.z * az.z};
      if (point.x() >= box_minimum_.x - 1.0 && point.x() <= box_maximum_.x + 1.0 &&
          point.y() >= box_minimum_.y - 1.0 && point.y() <= box_maximum_.y + 1.0 &&
          point.z() >= box_minimum_.z - 1.0 && point.z() <= box_maximum_.z + 1.0) {
        points.push_back(point);
        returns.push_back(Point3{point.x(), point.y(), point.z()});
      }
    }
    const std::int64_t stamp_ns = rclcpp::Time{scan.header.stamp}.nanoseconds();
    planes_.insert(points, scan.sequence, stamp_ns);
    // The object as this scan itself measures it from the vehicle: the box as
    // ordered and a voxel of the memory round it.
    if (memory_ != nullptr) {
      range_m_ = inspectionRange(returns, Point3{o.x, o.y, o.z}, box_minimum_,
                                 box_maximum_, memory_->bounds().resolution_m);
      range_stamp_ns_ = stamp_ns;
    }
  }

  void onMissionEvent(const std::string& event) {
    // The survey starts with the mission: before it the monitor takes no
    // command, and a survey that read and looked on the pad ended there
    // (r2826: SURVEY_DONE at 12 s, before the takeoff's goal was reached).
    if (!inspection_ && !ready_ &&
        (event.starts_with("MISSION_READINESS ready=true") ||
         event.starts_with("SURVEY_GOAL_REACHED"))) {
      ready_ = true;
      RCLCPP_INFO(get_logger(), "SURVEY_STARTED event='%s'", event.c_str());
    }
    // The inspection starts with its command, as the monitor took it.
    if (inspection_ && !inspecting_ && !passive_ &&
        event.starts_with("OPERATOR_COMMAND inspect ")) {
      startInspection(event.substr(std::string{"OPERATOR_COMMAND "}.size()));
      return;
    }
    if (pending_ && event == "OPERATOR_COMMAND " + pending_text_) {
      pending_ = false;
      goal_accepted_ns_ = now().nanoseconds();
      RCLCPP_INFO(get_logger(), "SURVEY_COMMAND accepted='%s'", pending_text_.c_str());
      return;
    }
    if (inspecting_ && !passive_) {
      // The monitor's word that the planner rested at the goal; the vehicle
      // within the capture radius of the goal sent last says it is that one's.
      if (event == "SURVEY_GOAL_REACHED" && !pending_ && position_valid_ &&
          std::hypot(position_.x - goal_.x, position_.y - goal_.y,
                     position_.z - goal_.z) <= survey_config_.capture_radius_m + 0.5) {
        goal_reached_ = true;
      }
      // Another command than the mission's: the operator has taken the
      // vehicle back, and the inspection gives it up.
      if (event.starts_with("OPERATOR_COMMAND ") &&
          event != "OPERATOR_COMMAND " + pending_text_) {
        passive_ = true;
        pending_ = false;
        RCLCPP_WARN(get_logger(), "INSPECTION_STOPPED event='%s'", event.c_str());
        return;
      }
    }
    if (!passive_ && (event.starts_with("MISSION_RESULT") ||
                      event.starts_with("GOAL_UNREACHABLE"))) {
      passive_ = true;
      pending_ = false;
      RCLCPP_WARN(get_logger(), "SURVEY_STOPPED event='%s'", event.c_str());
    }
  }

  void startInspection(const std::string& text) {
    const std::optional<OperatorCommand> command = parseOperatorCommand(text);
    if (!command.has_value() || command->kind != OperatorCommandKind::kInspect) {
      return;
    }
    box_minimum_ = command->box_minimum;
    box_maximum_ = command->box_maximum;
    passes_.distance_m = command->distance_m;
    passes_.face = command->face;
    way_ = InspectionWay{box_minimum_, box_maximum_, command->distance_m};
    // The box grown by the distance: every face's side, where its viewpoints
    // stand, and nothing outside it (F25).
    SurveyConfig config = survey_config_;
    config.frontiers_outside_volume = false;
    const double grow = command->distance_m;
    config.volume_minimum =
        Point3{box_minimum_.x - grow, box_minimum_.y - grow, box_minimum_.z - grow};
    config.volume_maximum =
        Point3{box_maximum_.x + grow, box_maximum_.y + grow, box_maximum_.z + grow};
    beginSurvey(config);
    inspecting_ = true;
    ready_ = true;
    RCLCPP_INFO(
        get_logger(),
        "INSPECTION_STARTED box=(%.2f,%.2f,%.2f)..(%.2f,%.2f,%.2f) distance_m=%.2f "
        "survey_volume=(%.2f,%.2f,%.2f)..(%.2f,%.2f,%.2f) face=%s "
        "normal=(%.3f,%.3f,%.3f) way_bound_m=%.2f",
        box_minimum_.x, box_minimum_.y, box_minimum_.z, box_maximum_.x, box_maximum_.y,
        box_maximum_.z, passes_.distance_m, config.volume_minimum.x,
        config.volume_minimum.y, config.volume_minimum.z, config.volume_maximum.x,
        config.volume_maximum.y, config.volume_maximum.z,
        passes_.face.has_value() ? "named" : "every", passes_.face.value_or(Vec3{}).x,
        passes_.face.value_or(Vec3{}).y, passes_.face.value_or(Vec3{}).z,
        way_.boundM());
  }

  // The survey of the box grown by the distance, from where the vehicle is.
  void beginSurvey(const SurveyConfig& config) {
    mission_ = std::make_unique<SurveyMission>(config);
    if (memory_ != nullptr) {
      mission_->setMemory(memory_);
    }
    if (position_valid_) {
      mission_->recordPose(position_, yaw_rad_, heading_valid_, now().nanoseconds());
    }
  }

  // The survey ended. One that sent no goal from outside its volume saw
  // nothing of the box: the survey flies to vantages in what is known free
  // within the sensor's reach of a frontier in the volume, and a box farther
  // off than that has none (r5034 and r5035: the stereo pair reaches 6.4 m,
  // the box stood 16 m away; one reading, no surface in the memory, home with
  // no frame). The vehicle flies to the volume and the survey begins again
  // there, once; otherwise the passes.
  void endSurvey() {
    const SurveyConfig& config = mission_->config();
    const std::optional<Point3> entry =
        inspectionEntry(config.volume_minimum, config.volume_maximum, position_,
                        config.capture_radius_m);
    if (survey_flew_ || !entry.has_value()) {
      beginPasses();
      return;
    }
    survey_flew_ = true;
    entering_ = true;
    goal_ = *entry;
    goal_reached_ = false;
    goal_sent_ns_ = now().nanoseconds();
    RCLCPP_INFO(get_logger(),
                "INSPECTION_ENTRY position=(%.2f,%.2f,%.2f) goal=(%.2f,%.2f,%.2f)",
                position_.x, position_.y, position_.z, goal_.x, goal_.y, goal_.z);
    sendGoal(goal_);
  }

  // The way to the volume: reached, or given up as a pass's goal is, the
  // survey begins again where the vehicle then is.
  void tickEntry(const std::int64_t now_ns) {
    if (pending_ && static_cast<double>(now_ns - sent_ns_) * 1.0e-9 >= kResendS) {
      send(pending_text_);
      return;
    }
    if (!goal_reached_ &&
        static_cast<double>(now_ns - goal_sent_ns_) * 1.0e-9 < kPassGoalTimeoutS) {
      return;
    }
    entering_ = false;
    const SurveyConfig config = mission_->config();
    beginSurvey(config);
  }

  // The survey of the box is done: the passes.
  void beginPasses() {
    passing_ = true;
    planPasses();
    stage_ = PassStage::kApproach;
    sendPassGoal();
  }

  // The passes planned on the memory's surface in the box and the mission's
  // planes of it as they are now, leaving out what the frames taken saw and
  // what was flown for twice; the first viewpoint is flown, then they are
  // planned again (inspection_passes.hpp).
  void planPasses() {
    again_ = 0U;
    std::vector<InspectionSurfacePoint> surface;
    std::size_t cells{0U};
    std::size_t without_plane{0U};
    if (memory_ != nullptr) {
      for (const InspectionSurfaceCell& cell :
           inspectionSurfaceCells(*memory_, box_minimum_, box_maximum_)) {
        ++cells;
        const Eigen::Vector3d center{cell.center.x, cell.center.y, cell.center.z};
        const Eigen::Vector3d open_side{cell.open_side.x, cell.open_side.y,
                                        cell.open_side.z};
        Eigen::Vector3d point;
        Eigen::Vector3d normal;
        Eigen::Vector3d on_plane;
        if (planes_.nearest(center, kPlaneReachM,
                            std::numeric_limits<std::int64_t>::max(), 1, point,
                            normal) &&
            normal.norm() > 0.0) {
          normal.normalize();
          if (normal.dot(open_side) < 0.0) {
            normal = -normal;
          }
          // The cell's place on its plane.
          on_plane = center - (center - point).dot(normal) * normal;
        } else {
          // No plane near the cell yet (r5030: the lower half of a wall the
          // memory held from before the command, its planes only from the
          // passes): its open side, its centre (inspection_passes.hpp).
          ++without_plane;
          if (const std::optional<InspectionSurfacePoint> held =
                  inspectionSurfacePointWithoutPlane(cell);
              held.has_value()) {
            surface.push_back(*held);
          }
          continue;
        }
        surface.push_back(InspectionSurfacePoint{
            .point = Point3{on_plane.x(), on_plane.y(), on_plane.z()},
            .normal = Vec3{normal.x(), normal.y(), normal.z()}});
      }
      plan_ = planInspection(*memory_, surface, frames_taken_, flown_, closed_faces_,
                             position_, passes_);
    }
    RCLCPP_INFO(get_logger(),
                "INSPECTION_PLAN surface_cells=%zu without_plane=%zu plane_points=%zu "
                "surface_points=%zu framed_points=%zu given_up_points=%zu "
                "uncovered_points=%zu viewpoints=%zu other_face_points=%zu "
                "closed_faces=%zu",
                cells, without_plane, planes_.pointCount(), plan_.surface_points,
                plan_.framed_points, plan_.given_up_points, plan_.uncovered_points,
                plan_.viewpoints.size(), plan_.other_face_points, closed_faces_.size());
    if (!plan_.viewpoints.empty()) {
      const InspectionViewpoint& viewpoint = plan_.viewpoints.front();
      RCLCPP_INFO(get_logger(),
                  "INSPECTION_VIEWPOINT index=%zu position=(%.3f,%.3f,%.3f) "
                  "approach=(%.3f,%.3f,%.3f) normal=(%.3f,%.3f,%.3f)",
                  frames_ + skipped_, viewpoint.position.x, viewpoint.position.y,
                  viewpoint.position.z, viewpoint.approach.x, viewpoint.approach.y,
                  viewpoint.approach.z, viewpoint.normal.x, viewpoint.normal.y,
                  viewpoint.normal.z);
    }
  }

  void sendPassGoal() {
    if (plan_.viewpoints.empty()) {
      RCLCPP_INFO(get_logger(), "INSPECTION_DONE viewpoints=%zu frames=%zu skipped=%zu",
                  frames_ + skipped_, frames_, skipped_);
      passes_done_ = true;
      send("home");
      return;
    }
    const InspectionViewpoint& viewpoint = plan_.viewpoints.front();
    goal_ = stage_ == PassStage::kApproach ? viewpoint.approach : viewpoint.position;
    goal_reached_ = false;
    goal_sent_ns_ = now().nanoseconds();
    route_remaining_m_ = std::numeric_limits<double>::quiet_NaN();
    sendGoal(goal_);
  }

  void tickPasses(const std::int64_t now_ns) {
    if (pending_ && static_cast<double>(now_ns - sent_ns_) * 1.0e-9 >= kResendS) {
      send(pending_text_);
      return;
    }
    if (passes_done_) {
      return;
    }
    if (stage_ != PassStage::kSettle &&
        static_cast<double>(now_ns - goal_sent_ns_) * 1.0e-9 >= kPassGoalTimeoutS) {
      RCLCPP_WARN(get_logger(),
                  "INSPECTION_VIEWPOINT_SKIPPED index=%zu stage=%s reason=time",
                  frames_ + skipped_,
                  stage_ == PassStage::kApproach ? "approach" : "viewpoint");
      ++skipped_;
      // Given up unreached once, it may be planned once more (r5031: the first
      // approach, from outside the hall, took the planner over 300 s, and its
      // footprint, given up for good, was the wall's corner left unframed).
      flown_.push_back(plan_.viewpoints.front());
      planPasses();
      stage_ = PassStage::kApproach;
      sendPassGoal();
      return;
    }
    // The way to the viewpoint against the object's size: a face whose way is
    // longer is closed, its surface planned no more (inspection_passes.hpp).
    if (const std::optional<double> way =
            way_.lengthM(goal_, route_remaining_m_, survey_config_.capture_radius_m);
        stage_ == PassStage::kApproach && !pending_ && way.has_value() &&
        *way > way_.boundM()) {
      const Vec3& normal = plan_.viewpoints.front().normal;
      RCLCPP_WARN(get_logger(),
                  "INSPECTION_VIEWPOINT_SKIPPED index=%zu stage=approach reason=way "
                  "way_m=%.2f flown_m=%.2f route_m=%.2f bound_m=%.2f "
                  "closed_face=(%.3f,%.3f,%.3f)",
                  frames_ + skipped_, *way, way_.flownM(), route_remaining_m_,
                  way_.boundM(), normal.x, normal.y, normal.z);
      ++skipped_;
      closed_faces_.push_back(normal);
      planPasses();
      sendPassGoal();
      return;
    }
    if (stage_ == PassStage::kApproach && goal_reached_) {
      stage_ = PassStage::kViewpoint;
      sendPassGoal();
      return;
    }
    if (stage_ == PassStage::kViewpoint && goal_reached_) {
      stage_ = PassStage::kSettle;
      settle_since_ns_ = now_ns;
      return;
    }
    const double settled_s = static_cast<double>(now_ns - settle_since_ns_) * 1.0e-9;
    const bool settled =
        speed_mps_ <= kSettledSpeedMps &&
        (!heading_valid_ || plan_.viewpoints.empty() ||
         inspectionHeadingError(plan_.viewpoints.front(), yaw_rad_) <= kFacingRad);
    if (stage_ == PassStage::kSettle && settled_s >= kSettleMinimumS &&
        (settled || settled_s >= kSettleMaximumS)) {
      // The distance by the scan itself (specification K132): a vehicle that
      // rested with the object's range off the ordered distance (too near by
      // half the frame's tolerance, too far by the tolerance less an arrival's
      // scatter: inspection_passes.hpp) flies the viewpoint again, set where
      // the range says the distance is, from its approach; twice at the most.
      if (again_ < kAgainMost && range_m_.has_value() &&
          range_stamp_ns_ >= settle_since_ns_ &&
          inspectionRangeOffDistance(*range_m_, passes_) && memory_ != nullptr) {
        if (const std::optional<InspectionViewpoint> again = inspectionViewpointByRange(
                *memory_, plan_.viewpoints.front(), position_, *range_m_, passes_);
            again.has_value()) {
          ++again_;
          RCLCPP_INFO(get_logger(),
                      "INSPECTION_VIEWPOINT_AGAIN index=%zu again=%zu range_m=%.3f "
                      "position=(%.3f,%.3f,%.3f) approach=(%.3f,%.3f,%.3f)",
                      frames_ + skipped_, again_, *range_m_, again->position.x,
                      again->position.y, again->position.z, again->approach.x,
                      again->approach.y, again->approach.z);
          plan_.viewpoints.front() = *again;
          stage_ = PassStage::kApproach;
          sendPassGoal();
          return;
        }
      }
      logFrame(now_ns);
      if (heading_valid_) {
        frames_taken_.push_back(
            InspectionFrame{.position = position_, .yaw_rad = yaw_rad_});
      }
      way_.framed(position_);
      flown_.push_back(plan_.viewpoints.front());
      planPasses();
      stage_ = PassStage::kApproach;
      sendPassGoal();
    }
  }

  // The frame: the pose and the time, the distance from the viewpoint's plane
  // along its normal, the heading's error from facing it, and the range to the
  // object by the last scan's own returns with that scan's age (nan: no
  // return on the object).
  void logFrame(const std::int64_t now_ns) {
    const InspectionViewpoint& viewpoint = plan_.viewpoints.front();
    const Vec3& normal = viewpoint.normal;
    const double distance = (position_.x - viewpoint.surface.x) * normal.x +
                            (position_.y - viewpoint.surface.y) * normal.y +
                            (position_.z - viewpoint.surface.z) * normal.z;
    const double error = inspectionHeadingError(viewpoint, yaw_rad_);
    RCLCPP_INFO(get_logger(),
                "INSPECTION_FRAME index=%zu stamp_ns=%" PRId64
                " position=(%.3f,%.3f,%.3f) yaw_deg=%.1f heading_valid=%s "
                "heading_error_deg=%.1f distance_m=%.3f speed_mps=%.2f "
                "surface=(%.3f,%.3f,%.3f) normal=(%.3f,%.3f,%.3f) range_m=%.3f "
                "range_age_s=%.2f",
                frames_, now_ns, position_.x, position_.y, position_.z,
                yaw_rad_ * 180.0 / std::numbers::pi, heading_valid_ ? "true" : "false",
                error * 180.0 / std::numbers::pi, distance, speed_mps_,
                viewpoint.surface.x, viewpoint.surface.y, viewpoint.surface.z, normal.x,
                normal.y, normal.z,
                range_m_.value_or(std::numeric_limits<double>::quiet_NaN()),
                static_cast<double>(now_ns - range_stamp_ns_) * 1.0e-9);
    ++frames_;
  }

  void sendGoal(const Point3& goal) {
    std::array<char, 96U> text{};
    std::snprintf(text.data(), text.size(), "goal %.3f %.3f %.3f", goal.x, goal.y,
                  goal.z);
    send(text.data());
  }

  void send(std::string text) {
    pending_text_ = std::move(text);
    pending_ = true;
    sent_ns_ = now().nanoseconds();
    std_msgs::msg::String command;
    command.data = pending_text_;
    operator_command_pub_->publish(command);
    RCLCPP_INFO(get_logger(), "SURVEY_COMMAND sent='%s'", pending_text_.c_str());
  }

  void tick() {
    if (!ready_) {
      return;
    }
    const std::int64_t now_ns = now().nanoseconds();
    if (reading_future_.valid() && reading_future_.wait_for(std::chrono::seconds{0}) ==
                                       std::future_status::ready) {
      SurveyReading reading = reading_future_.get();
      RCLCPP_INFO(get_logger(), "%s", summary(reading).c_str());
      mission_->applyReading(std::move(reading));
    }
    if (!reading_future_.valid() && memory_ != nullptr && position_valid_ &&
        !passive_ && !mission_->done() &&
        static_cast<double>(now_ns - last_reading_ns_) * 1.0e-9 >= reading_period_s_) {
      last_reading_ns_ = now_ns;
      const std::shared_ptr<const ObservedOccupancyGrid3D> grid = memory_;
      const Point3 vehicle = position_;
      const SurveyConfig config = mission_->config();
      const SurveyCellSet looked = mission_->looked();
      const SurveyCellSet passed = mission_->passed();
      reading_future_ =
          std::async(std::launch::async, [grid, vehicle, config, looked, passed] {
            return readSurvey(*grid, vehicle, config, looked, passed);
          });
    }
    if (passive_) {
      return;
    }
    if (entering_) {
      tickEntry(now_ns);
      return;
    }
    if (passing_) {
      tickPasses(now_ns);
      return;
    }
    const SurveyStep step = mission_->step(now_ns);
    for (const std::string& event : step.events) {
      RCLCPP_INFO(get_logger(), "%s", event.c_str());
    }
    if (step.command == SurveyCommand::kGoal) {
      survey_flew_ = true;
      sendGoal(step.goal);
    } else if (step.command == SurveyCommand::kHome && inspecting_) {
      endSurvey();
    } else if (step.command == SurveyCommand::kHome) {
      send("home");
    } else if (pending_ &&
               static_cast<double>(now_ns - sent_ns_) * 1.0e-9 >= kResendS) {
      // The monitor takes commands once the mission is ready: sent again until echoed.
      send(pending_text_);
    }
  }

  static constexpr double kResendS{2.0};
  // The planner's route length is taken as the new goal's this long after the
  // goal was taken: until then it may still be the goal before's.
  static constexpr double kRouteSettleS{0.5};
  // A cell's plane: the nearest of the mission's planes within this of its
  // centre (the reach the cell planes were measured at, inspection_plane.md).
  static constexpr double kPlaneReachM{0.6};
  // A pass's goal not reached in this long is given up: the planner's first
  // route to a goal has waited up to 66 s (the register's slow search), and
  // the first approach from where the survey left the vehicle, 36 m off, took
  // a detour of some 160 s (r5030, whose 120 s gave up three goals there).
  static constexpr double kPassGoalTimeoutS{300.0};
  // The frame at a viewpoint: the vehicle rested a second, below this speed
  // and facing the surface within this angle, or five seconds whatever its
  // speed and heading. The hold at the captured viewpoint finishes the turn
  // the leg in began and closes the heading to within 0.1 rad of the one it
  // names (K121); taken on the speed alone, 42 frames of 64 looked 20 to 47
  // degrees past the surface and 71 points were given up unframed (r5318).
  static constexpr double kSettleMinimumS{1.0};
  static constexpr double kSettledSpeedMps{0.2};
  static constexpr double kFacingRad{10.0 * std::numbers::pi / 180.0};
  static constexpr double kSettleMaximumS{5.0};
  // A viewpoint is flown again for its distance this often at the most: the
  // second arrival is off the first one's place by the planner's own scatter
  // (a quarter metre at the 95th percentile; r5703, r5704), not by where the
  // memory held the surface.
  static constexpr std::size_t kAgainMost{2U};

  enum class PassStage : std::uint8_t {
    kApproach,
    kViewpoint,
    kSettle
  };

  Px4MapFrameTransform px4_map_transform_{};
  std::unique_ptr<SurveyMission> mission_;
  double reading_period_s_{2.0};
  std::unique_ptr<AutopilotStateSource> autopilot_state_source_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr operator_command_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mission_event_sub_;
  rclcpp::Subscription<msg::NavigationProgress>::SharedPtr navigation_progress_sub_;
  rclcpp::Subscription<msg::RawObstacleSnapshot3D>::SharedPtr memory_snapshot_sub_;
  rclcpp::Subscription<msg::RawObstacleDelta3D>::SharedPtr memory_delta_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<const ObservedOccupancyGrid3D> memory_;
  std::uint64_t memory_producer_instance_id_{0U};
  std::uint64_t memory_base_revision_{0U};
  std::future<SurveyReading> reading_future_;
  std::int64_t last_reading_ns_{0};
  Point3 position_{};
  bool position_valid_{false};
  double yaw_rad_{0.0};
  bool heading_valid_{false};
  double speed_mps_{std::numeric_limits<double>::infinity()};
  bool inspection_{false};
  bool inspecting_{false};
  bool survey_flew_{false};
  bool entering_{false};
  bool passing_{false};
  bool passes_done_{false};
  SurveyConfig survey_config_{};
  InspectionPassConfig passes_{};
  Point3 box_minimum_{};
  Point3 box_maximum_{};
  PointPlaneMap3D planes_{PointPlaneMapConfig3D{}};
  rclcpp::Subscription<msg::LatestSensorObstacleScan>::SharedPtr scan_sub_;
  InspectionPlan plan_{};
  std::vector<InspectionFrame> frames_taken_;
  std::vector<InspectionViewpoint> flown_;
  std::vector<Vec3> closed_faces_;
  InspectionWay way_;
  std::optional<double> range_m_;
  std::int64_t range_stamp_ns_{0};
  std::size_t again_{0U};
  double route_remaining_m_{std::numeric_limits<double>::quiet_NaN()};
  std::int64_t goal_accepted_ns_{0};
  PassStage stage_{PassStage::kApproach};
  Point3 goal_{};
  bool goal_reached_{false};
  std::int64_t goal_sent_ns_{0};
  std::int64_t settle_since_ns_{0};
  std::size_t frames_{0U};
  std::size_t skipped_{0U};
  bool ready_{false};
  bool passive_{false};
  bool pending_{false};
  std::string pending_text_;
  std::int64_t sent_ns_{0};
};

} // namespace drone_city_nav

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<drone_city_nav::SurveyMissionNode>());
  rclcpp::shutdown();
  return 0;
}
