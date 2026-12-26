#include "drone_city_nav/mppi/mppi_control_sequence.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <span>
#include <thread>
#include <utility>

#include "execution_horizon_assembler_3d.hpp"
#include "mppi_controller_3d.hpp"
#include "planning_cycle_coordinator_3d.hpp"
#include "production_mppi_diagnostics.hpp"
#include "production_mppi_execution_holds.hpp"
#include "production_mppi_mission_flow.hpp"
#include "production_mppi_node.hpp"
#include "production_mppi_world_inputs.hpp"

namespace drone_city_nav {
namespace {

[[nodiscard]] double distance3(const mppi::State& first, const mppi::State& second) {
  return std::hypot(std::hypot(static_cast<double>(first.x - second.x),
                               static_cast<double>(first.y - second.y)),
                    static_cast<double>(first.z - second.z));
}

[[nodiscard]] mppi::State interpolateState(const mppi::State& first,
                                           const mppi::State& second,
                                           const double ratio) {
  const float clamped = static_cast<float>(std::clamp(ratio, 0.0, 1.0));
  return mppi::State{
      .x = std::lerp(first.x, second.x, clamped),
      .y = std::lerp(first.y, second.y, clamped),
      .z = std::lerp(first.z, second.z, clamped),
      .vx = std::lerp(first.vx, second.vx, clamped),
      .vy = std::lerp(first.vy, second.vy, clamped),
      .vz = std::lerp(first.vz, second.vz, clamped),
      .yaw = std::lerp(first.yaw, second.yaw, clamped),
      .yaw_rate = std::lerp(first.yaw_rate, second.yaw_rate, clamped),
  };
}

[[nodiscard]] mppi::State sampleState(const std::span<const mppi::State> states,
                                      const double offset_steps) {
  if (states.empty()) {
    return {};
  }
  const double source =
      std::clamp(offset_steps, 0.0, static_cast<double>(states.size() - 1U));
  const std::size_t lower = static_cast<std::size_t>(std::floor(source));
  const std::size_t upper = std::min(lower + 1U, states.size() - 1U);
  return interpolateState(states[lower], states[upper],
                          source - static_cast<double>(lower));
}

} // namespace

void ProductionMppiNode::requestRouteRelease(const RouteReleaseReason3D reason,
                                             const std::uint64_t route_generation) {
  requestStaticRouteReplan(reason, route_generation);
}

void ProductionMppiNode::handlePhysicalTrajectoryCollision(
    const std::uint64_t route_generation,
    const std::shared_ptr<const VersionedObservedRawWorld3D>& observed_raw_world,
    const std::string_view source,
    const ProductionMppiPhysicalTrajectoryAuthority authority) {
  if (route_generation == 0U) {
    return;
  }

  if (physicalCollisionAction(authority) ==
      ProductionMppiPhysicalCollisionAction::kRejectCandidate) {
    RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "TRAJECTORY_COLLISION_CANDIDATE source=%.*s route_generation=%" PRIu64
        " action=reject_candidate_and_retain_resident_owner",
        static_cast<int>(source.size()), source.data(), route_generation);
    return;
  }

  std::uint64_t collision_raw_revision{0U};
  if (observed_raw_world != nullptr && observed_raw_world->valid()) {
    collision_raw_revision = observed_raw_world->version().revision;
    std::uint64_t blocked_raw_revision =
        observed_route_blocked_raw_revision_.load(std::memory_order_relaxed);
    while (blocked_raw_revision < collision_raw_revision &&
           !observed_route_blocked_raw_revision_.compare_exchange_weak(
               blocked_raw_revision, collision_raw_revision, std::memory_order_release,
               std::memory_order_relaxed)) {
    }
  }

  bool first_request_for_route{false};
  std::uint64_t requested_generation =
      physical_trajectory_replan_route_generation_.load(std::memory_order_relaxed);
  while (requested_generation < route_generation) {
    if (physical_trajectory_replan_route_generation_.compare_exchange_weak(
            requested_generation, route_generation, std::memory_order_acq_rel,
            std::memory_order_relaxed)) {
      first_request_for_route = true;
      break;
    }
  }
  if (!first_request_for_route) {
    return;
  }

  RCLCPP_WARN(get_logger(),
              "TRAJECTORY_COLLISION_REPLAN source=%.*s route_generation=%" PRIu64
              " raw_revision=%" PRIu64
              " action=retain_certified_owner_and_request_successor",
              static_cast<int>(source.size()), source.data(), route_generation,
              collision_raw_revision);
  requestRouteRelease(RouteReleaseReason3D::kBlocked, route_generation);
}

ProductionMppiStability
ProductionMppiNode::compareWithPrevious(const mppi::MppiTickResult& result) const {
  ProductionMppiStability stability;
  if (!previous_result_.has_value() || result.controls.empty() ||
      previous_result_->controls.size() < 2U || result.horizon.empty() ||
      previous_result_->horizon.size() < 2U) {
    return stability;
  }
  const mppi::Control& current = result.controls.front();
  const double offset_steps = result.warm_start_shift_s /
                              static_cast<double>(config_.control.mppi.dynamics.dt_s);
  const std::vector<mppi::Control> shifted_controls = mppi::shiftControlSequence(
      previous_result_->controls, config_.control.mppi.dynamics.dt_s,
      result.warm_start_shift_s);
  const mppi::Control& previous = shifted_controls.front();
  stability.first_control_delta =
      std::hypot(std::hypot(current.ax - previous.ax, current.ay - previous.ay),
                 current.az - previous.az);
  const std::size_t count = result.horizon.size();
  double squared_sum = 0.0;
  for (std::size_t index = 0U; index < count; ++index) {
    const mppi::State previous_state = sampleState(
        previous_result_->horizon, offset_steps + static_cast<double>(index));
    const double difference = distance3(result.horizon[index], previous_state);
    squared_sum += difference * difference;
    stability.position_max_m = std::max(stability.position_max_m, difference);
  }
  stability.position_rms_m = std::sqrt(squared_sum / static_cast<double>(count));
  stability.terminal_shift_m =
      distance3(result.horizon.back(), previous_result_->horizon.back());
  stability.valid = true;
  return stability;
}

bool ProductionMppiNode::holdInput(const std::int64_t stamp_ns,
                                   std::function<void()> read) {
  if (step_acknowledger_ == nullptr || !step_acknowledger_->enabled()) {
    return false;
  }
  const std::lock_guard<std::mutex> lock(held_inputs_mutex_);
  held_inputs_.push_back(HeldInput{.stamp_ns = stamp_ns, .read = std::move(read)});
  return true;
}

// The held inputs stamped a step before the tick or earlier, read in the order
// they arrived.
void ProductionMppiNode::releaseHeldInputs(const std::int64_t tick_entry_ns) {
  std::vector<std::function<void()>> due;
  {
    const std::lock_guard<std::mutex> lock(held_inputs_mutex_);
    const std::int64_t limit_ns = tick_entry_ns - step_period_ns_;
    for (auto it = held_inputs_.begin(); it != held_inputs_.end();) {
      if (it->stamp_ns <= limit_ns) {
        due.push_back(std::move(it->read));
        it = held_inputs_.erase(it);
      } else {
        ++it;
      }
    }
  }
  for (const std::function<void()>& read : due) {
    read();
  }
}

// Roadmap item 36: under the step acknowledgement the tick reads a world built
// from everything the step brought, not whichever build has finished by the
// tick: with every input held to the step, one twin's first tick read a contact
// distance of 0.144 m and the other's 0.247 (r2912, r2913), the world's lanes
// still building. The route search's lane is waited for the same way.
void ProductionMppiNode::waitForPoolsIdle() {
  if (step_acknowledger_ == nullptr || !step_acknowledger_->enabled()) {
    return;
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
  while (std::chrono::steady_clock::now() < deadline) {
    bool idle = true;
    for (const auto* pool : {planning_worker_pool_.get(), world_worker_pool_.get()}) {
      for (const auto& lane : pool->snapshot().lanes) {
        if (lane.pending != 0U || lane.started != lane.completed) {
          idle = false;
        }
      }
    }
    if (idle) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{1});
  }
}

void ProductionMppiNode::startPlanningTimer() {
  planning_timer_ = create_timer(
      std::chrono::duration<double>{1.0 / config_.planning.tick_rate_hz},
      [this]() {
        releaseHeldInputs(get_clock()->now().nanoseconds());
        waitForPoolsIdle();
        planningTick();
      },
      planning_callback_group_);
  // Roadmap item 36: the step acknowledgement follows the tick (its group) and
  // waits for the worker pools' queues to be empty (a running task ends in
  // milliseconds; a lane's long-lived task held it for the five-second cap).
  if (step_acknowledger_ == nullptr) {
    step_period_ns_ =
        static_cast<std::int64_t>(declare_parameter<int>("step_period_ms", 20)) *
        1'000'000;
    step_acknowledger_ = std::make_unique<StepAcknowledger>(
        *this, "planner", planning_callback_group_, [this] {
          for (const auto* pool :
               {planning_worker_pool_.get(), world_worker_pool_.get()}) {
            for (const auto& lane : pool->snapshot().lanes) {
              if (lane.pending != 0U) {
                return false;
              }
            }
          }
          return true;
        });
  }
}

ProductionMppiNode::~ProductionMppiNode() {
  if (diagnostics_ != nullptr) {
    diagnostics_->sink().stop();
  }
  if (route_lifecycle_coordinator_ != nullptr) {
    route_lifecycle_coordinator_->stop();
  }
  if (world_inputs_ != nullptr) {
    world_inputs_->pipeline().stop();
  }
  if (diagnostics_ != nullptr) {
    diagnostics_->publishSummary();
  }
}

} // namespace drone_city_nav
