#include "drone_city_nav/persistent_dstar_lite_planner_3d.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "persistent_dstar_lite_planner_3d_internal.hpp"
#include "persistent_dstar_lite_planner_3d_test_support.hpp"

namespace drone_city_nav {
namespace {

TEST(PersistentDStarLitePlanner3DTest,
     CoordinatorPublishesAndContinuesTheIndependentUpdateAxes) {
  PlannerUpdate3D update;
  update.input_status = PlannerInputStatus3D::kAccepted;
  update.progress = SearchProgress3D::kRunning;

  PlannerDispatch3D dispatch = coordinatePlannerUpdate3D(update);
  EXPECT_FALSE(dispatch.publish_incumbent);
  EXPECT_TRUE(dispatch.continue_search);
  EXPECT_FALSE(dispatch.terminal);

  update.improved_incumbent = SpatialRouteCandidate3D{
      .points = {{0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}},
      .source = SpatialRouteCandidateSource3D::kFeasibilitySearch,
      .path_length_m = 1.0,
      .estimated_execution_time_s = 1.0,
      .estimated_translation_time_s = 1.0,
      .estimated_stationary_turn_time_s = 0.0,
  };
  dispatch = coordinatePlannerUpdate3D(update);
  EXPECT_TRUE(dispatch.publish_incumbent);
  EXPECT_TRUE(dispatch.continue_search);
  EXPECT_FALSE(dispatch.terminal);

  update.progress = SearchProgress3D::kConverged;
  dispatch = coordinatePlannerUpdate3D(update);
  EXPECT_TRUE(dispatch.publish_incumbent);
  EXPECT_FALSE(dispatch.continue_search);
  EXPECT_TRUE(dispatch.terminal);
}

TEST(PersistentDStarLitePlanner3DTest, AReversalHasToEarnItsReplacement) {
  const auto route = [](const double second_x, const double second_y,
                        const double objective_s) {
    SpatialRouteCandidate3D candidate{
        .points = {{0.0, 0.0, 1.0}, {second_x, second_y, 1.0}, {20.0, 0.0, 1.0}},
        .source = SpatialRouteCandidateSource3D::kFeasibilitySearch,
        .path_length_m = 20.0,
        .estimated_execution_time_s = objective_s,
        .estimated_translation_time_s = objective_s,
        .estimated_stationary_turn_time_s = 0.0,
    };
    return candidate;
  };
  constexpr double kMargin{1.0};

  // A candidate continuing the same heading replaces the incumbent as soon as
  // it is better at all.
  {
    detail::AnytimePlannerCoordinator3D coordinator{kMargin};
    ASSERT_TRUE(coordinator.consider(route(1.0, 0.0, 10.0)).has_value());
    EXPECT_TRUE(coordinator.consider(route(1.0, 0.0, 9.9)).has_value());
  }
  // One that turns the vehicle around does not, until it is better by the
  // margin.
  {
    detail::AnytimePlannerCoordinator3D coordinator{kMargin};
    ASSERT_TRUE(coordinator.consider(route(1.0, 0.0, 10.0)).has_value());
    EXPECT_FALSE(coordinator.consider(route(-1.0, 0.0, 9.9)).has_value());
    EXPECT_TRUE(coordinator.consider(route(-1.0, 0.0, 8.5)).has_value());
  }
  // A zero margin restores the plain best-objective rule.
  {
    detail::AnytimePlannerCoordinator3D coordinator{0.0};
    ASSERT_TRUE(coordinator.consider(route(1.0, 0.0, 10.0)).has_value());
    EXPECT_TRUE(coordinator.consider(route(-1.0, 0.0, 9.9)).has_value());
  }
}

TEST(PersistentDStarLitePlanner3DTest, CandidatesCompeteOnTheRankedExecutionTime) {
  SpatialRouteCandidate3D plain{
      .points = {{0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}},
      .source = SpatialRouteCandidateSource3D::kFeasibilitySearch,
      .path_length_m = 1.0,
      .estimated_execution_time_s = 1.0,
      .estimated_translation_time_s = 1.0,
      .estimated_stationary_turn_time_s = 0.0,
  };
  EXPECT_TRUE(plain.valid());
  EXPECT_DOUBLE_EQ(plain.objectiveS(), 1.0);
  SpatialRouteCandidate3D ranked = plain;
  ranked.ranked_execution_time_s = 4.0;
  EXPECT_TRUE(ranked.valid());
  EXPECT_DOUBLE_EQ(ranked.objectiveS(), 4.0);
  ranked.ranked_execution_time_s = -1.0;
  EXPECT_FALSE(ranked.valid());
}

TEST(PersistentDStarLitePlanner3DTest, ANewSessionReceivesTheResidentIncumbent) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 12, 12, 8});
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{10.5, 10.5, 5.5};
  PersistentPlannerRequest3D first_session = request(start, goal, world(occupancy, 1U));
  first_session.session_id = 1U;

  const PlannerUpdate3D converged = planner.plan(first_session);
  ASSERT_TRUE(converged.publishable());
  EXPECT_EQ(converged.progress, SearchProgress3D::kConverged);
  const std::vector<Point3> route = candidate(converged).points;

  // The same session already holds the incumbent: nothing new to publish.
  const PlannerUpdate3D same_session = planner.plan(first_session);
  EXPECT_FALSE(same_session.publishable());
  EXPECT_EQ(same_session.progress, SearchProgress3D::kConverged);

  // A new session of the same mission holds no route of this search yet, so
  // the retained incumbent is delivered to it without any improvement.
  PersistentPlannerRequest3D second_session = first_session;
  second_session.session_id = 2U;
  const PlannerUpdate3D new_session = planner.plan(second_session);
  ASSERT_TRUE(new_session.publishable());
  EXPECT_TRUE(new_session.telemetry.incumbent_retained);
  expectSamePath(candidate(new_session).points, route);
  EXPECT_FALSE(planner.plan(second_session).publishable());
}

TEST(PersistentDStarLitePlanner3DTest,
     ARejectedIncumbentIsDroppedAndTheSearchRestartsFromTheVehicle) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 12, 12, 8});
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{10.5, 10.5, 5.5};
  PersistentPlannerRequest3D session = request(start, goal, world(occupancy, 1U));
  session.session_id = 1U;
  ASSERT_TRUE(planner.plan(session).publishable());

  // The consumer could not enter the delivered incumbent and the vehicle now
  // waits elsewhere: the continuation carries a newer rejection sequence.
  PersistentPlannerRequest3D rejected = session;
  rejected.start = Point3{1.5, 6.5, 4.5};
  rejected.incumbent_rejection_sequence = 1U;
  const PlannerUpdate3D restarted = planner.plan(rejected);

  ASSERT_TRUE(restarted.publishable());
  EXPECT_FALSE(restarted.telemetry.incumbent_retained);
  EXPECT_DOUBLE_EQ(candidate(restarted).points.front().x, rejected.start.x);
  EXPECT_DOUBLE_EQ(candidate(restarted).points.front().y, rejected.start.y);
  EXPECT_DOUBLE_EQ(candidate(restarted).points.front().z, rejected.start.z);
  // The same sequence applies once; an unchanged request publishes nothing new.
  EXPECT_FALSE(planner.plan(rejected).publishable());
}

TEST(PersistentDStarLitePlanner3DTest, ARejectedIncumbentKeepsTheFeasibilityLabels) {
  // The consumer could not enter the delivered incumbent on evidence the
  // planner's world does not carry yet. The incumbent is dropped, but the
  // feasibility labels are kept and re-validated lazily: the next candidate
  // is extracted from what was explored, not searched for from nothing.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 18, 8});
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 16.5, 6.5};
  PersistentPlannerRequest3D session = request(start, goal, world(occupancy, 1U));
  session.session_id = 1U;
  PlannerUpdate3D update = planner.plan(session);
  for (int attempt = 0; attempt < 20 && !update.telemetry.feasibility_route_found;
       ++attempt) {
    update = planner.plan(session);
  }
  ASSERT_TRUE(update.telemetry.feasibility_route_found);
  const std::size_t explored_before = update.telemetry.feasibility_explored_nodes;
  ASSERT_GT(explored_before, 0U);

  PersistentPlannerRequest3D rejected = session;
  rejected.incumbent_rejection_sequence = 1U;
  update = planner.plan(rejected);
  EXPECT_FALSE(update.telemetry.incumbent_retained);
  EXPECT_GE(update.telemetry.feasibility_explored_nodes, explored_before)
      << "the labels were dropped instead of being kept";
  for (int attempt = 0; attempt < 3 && !update.publishable(); ++attempt) {
    update = planner.plan(rejected);
  }
  ASSERT_TRUE(update.publishable());
  EXPECT_TRUE(update.telemetry.feasibility_route_found);
  EXPECT_DOUBLE_EQ(candidate(update).points.front().x, start.x);
}

TEST(PersistentDStarLitePlanner3DTest,
     SolvesOneWorldFixedTwentySixConnectedMissionToTheExactGoal) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 12, 12, 8});
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{10.5, 10.5, 5.5};

  const PlannerUpdate3D result =
      planner.plan(request(start, goal, world(occupancy, 1U)));

  ASSERT_TRUE(result.publishable());
  EXPECT_EQ(result.input_status, PlannerInputStatus3D::kAccepted);
  EXPECT_EQ(result.progress, SearchProgress3D::kConverged);
  EXPECT_FALSE(result.telemetry.search_state_reused);
  EXPECT_EQ(result.telemetry.search_generation, 1U);
  EXPECT_DOUBLE_EQ(candidate(result).points.front().x, start.x);
  EXPECT_DOUBLE_EQ(candidate(result).points.front().y, start.y);
  EXPECT_DOUBLE_EQ(candidate(result).points.front().z, start.z);
  EXPECT_DOUBLE_EQ(candidate(result).points.back().x, goal.x);
  EXPECT_DOUBLE_EQ(candidate(result).points.back().y, goal.y);
  EXPECT_DOUBLE_EQ(candidate(result).points.back().z, goal.z);
  EXPECT_GT(candidate(result).estimated_translation_time_s, 0.0);
  EXPECT_GE(candidate(result).estimated_execution_time_s,
            candidate(result).estimated_translation_time_s);
  expectRawValid(candidate(result).points, *occupancy,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     UsesWorldFixedMultiresolutionEdgesWithoutChangingTheExactMissionPath) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 48, 12, 8});
  const Point3 start{0.5, 4.5, 4.5};
  const Point3 goal{40.5, 4.5, 4.5};
  PersistentPlannerConfig3D adaptive_config = testConfig();
  adaptive_config.maximum_adaptive_lattice_level = 2U;
  PersistentDStarLitePlanner3D adaptive{adaptive_config};
  PersistentPlannerConfig3D fixed_config = adaptive_config;
  fixed_config.maximum_adaptive_lattice_level = 0U;
  PersistentDStarLitePlanner3D fixed{fixed_config};

  const PlannerUpdate3D adaptive_result =
      adaptive.plan(request(start, goal, world(occupancy, 1U)));
  const PlannerUpdate3D fixed_result =
      fixed.plan(request(start, goal, world(occupancy, 1U)));

  ASSERT_TRUE(adaptive_result.publishable());
  ASSERT_TRUE(fixed_result.publishable());
  expectSamePath(candidate(adaptive_result).points, candidate(fixed_result).points);
  EXPECT_DOUBLE_EQ(candidate(adaptive_result).path_length_m,
                   candidate(fixed_result).path_length_m);
  EXPECT_GT(adaptive_result.telemetry.adaptive_edge_queries, 0U);
  EXPECT_GT(adaptive_result.telemetry.adaptive_edges_in_extracted_path, 0U);
  EXPECT_EQ(adaptive_result.telemetry.maximum_queried_lattice_level, 2U);
  EXPECT_EQ(fixed_result.telemetry.adaptive_edge_queries, 0U);
  EXPECT_EQ(fixed_result.telemetry.maximum_queried_lattice_level, 0U);
}

TEST(PersistentDStarLitePlanner3DTest,
     FreeUnknownRelabelPreservesPathCostAndIncrementalSearchState) {
  auto first = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 12, 8, 6});
  static_cast<void>(first->setState(GridIndex3D{3, 3, 2}, ObservedVoxelState::kFree));
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{1.5, 3.5, 2.5};
  const Point3 goal{10.5, 3.5, 2.5};
  const PlannerUpdate3D initial = planner.plan(request(start, goal, world(first, 1U)));
  ASSERT_TRUE(initial.publishable());

  auto relabeled = std::make_shared<ObservedOccupancyGrid3D>(*first);
  static_cast<void>(
      relabeled->setState(GridIndex3D{3, 3, 2}, ObservedVoxelState::kUnknown));
  static_cast<void>(
      relabeled->setState(GridIndex3D{8, 4, 2}, ObservedVoxelState::kFree));
  const PlannerUpdate3D updated = planner.plan(
      request(start, goal,
              world(relabeled, 2U,
                    {ObservedOccupancyGrid3D::chunkIndex(GridIndex3D{3, 3, 2})})));

  EXPECT_FALSE(updated.publishable());
  EXPECT_TRUE(updated.telemetry.search_state_reused);
  EXPECT_TRUE(updated.telemetry.occupied_world_unchanged);
  EXPECT_EQ(updated.telemetry.changed_occupied_voxels, 0U);
  EXPECT_EQ(updated.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_TRUE(updated.telemetry.incumbent_retained);
  EXPECT_TRUE(updated.telemetry.incumbent_available);
  EXPECT_EQ(updated.progress, SearchProgress3D::kConverged);
}

TEST(PersistentDStarLitePlanner3DTest, ARefinedDepartureLeavesAPocketNoNodeReaches) {
  // A corridor with an alcove off it, and a lattice twice as coarse as the
  // map. The alcove is one cell wide and its column carries no canonical
  // lattice node. The corridor node beside it is placed into the alcove, so
  // the vehicle resting inside reaches a node; but every lattice edge out of
  // that node clips a jamb of the mouth, so the node alone leads nowhere. The
  // departure walks on to the corridor nodes, which it reaches in two legs --
  // straight out of the mouth, then across -- and the route leaves the pocket.
  constexpr int kWidth = 16;
  constexpr int kHeight = 9;
  constexpr int kDepth = 5;
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, kWidth, kHeight, kDepth});
  for (int x = 0; x < kWidth; ++x) {
    for (int z = 0; z < kDepth; ++z) {
      // South wall of the corridor, and its north wall with the alcove mouth.
      ASSERT_TRUE(occupancy->setState({x, 1, z}, ObservedVoxelState::kOccupied));
      if (x != 2) {
        ASSERT_TRUE(occupancy->setState({x, 4, z}, ObservedVoxelState::kOccupied));
      }
      // Everything north of the mouth except the alcove column itself.
      if (x != 2) {
        ASSERT_TRUE(occupancy->setState({x, 5, z}, ObservedVoxelState::kOccupied));
      }
      for (int y = 6; y < kHeight; ++y) {
        ASSERT_TRUE(occupancy->setState({x, y, z}, ObservedVoxelState::kOccupied));
      }
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.minimum_horizontal_step_m = 2.0;
  config.minimum_vertical_step_m = 2.0;
  config.physical_footprint.radius_m = 0.4;
  config.physical_footprint.perimeter_samples = 8U;
  config.physical_footprint.radial_rings = 1U;
  config.physical_footprint.axial_samples = 1U;
  // The feasibility-first branch is the one that closes a component and
  // walks the departure on; the plain spatial search never gives up an anchor.
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 4096U;
  config.maximum_feasibility_compute_time_ms = 500.0;
  // One route piece per lattice step: the jambs clip the straight edges out
  // of the placed node as the route validators sweep them.
  config.route_sampling_step_m = 2.0;
  const Point3 start{2.5, 5.5, 2.5};
  const Point3 goal{14.5, 2.5, 2.5};

  PersistentDStarLitePlanner3D refined{config};
  PlannerUpdate3D update = refined.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 24 && !update.publishable(); ++attempt) {
    update = refined.plan(request(start, goal, world(occupancy, 1U)));
  }

  EXPECT_NE(update.input_status, PlannerInputStatus3D::kStartUnavailable);
  ASSERT_TRUE(update.publishable())
      << "refined departure did not recover a pocket the placed node could not leave";
  EXPECT_TRUE(update.telemetry.departure_waypoint_used);
  const std::vector<Point3>& points = candidate(update).points;
  ASSERT_GE(points.size(), 2U);
  EXPECT_NEAR(points.front().x, start.x, 1.0e-9);
  EXPECT_NEAR(points.front().y, start.y, 1.0e-9);
  expectRawValid(points, *occupancy, refined.config().physical_footprint,
                 refined.config().route_sampling_step_m);
}

TEST(PersistentDStarLitePlanner3DTest,
     AVanishedCellRepricesOnlyBlockedEdgesAndRestoresTheDirectRoute) {
  auto open_occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 10, 6});
  PersistentPlannerConfig3D config = testConfig();
  config.physical_footprint.radius_m = 0.4;
  config.physical_footprint.perimeter_samples = 8U;
  config.physical_footprint.radial_rings = 1U;
  config.physical_footprint.axial_samples = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 5.5, 2.5};
  const Point3 goal{12.5, 5.5, 2.5};
  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(open_occupancy, 1U)));
  ASSERT_TRUE(initial.publishable());

  auto blocked = std::make_shared<ObservedOccupancyGrid3D>(*open_occupancy);
  const GridIndex3D obstacle{7, 5, 2};
  ASSERT_TRUE(blocked->setState(obstacle, ObservedVoxelState::kOccupied));
  const PlannerUpdate3D detoured = planner.plan(
      request(start, goal,
              world(blocked, 2U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)})));
  ASSERT_TRUE(detoured.publishable());
  // The cell that appeared can only block clear edges; every priced edge it
  // touches was clear, so all of them are forgotten.
  EXPECT_GT(detoured.telemetry.schedule_edges_forgotten, 0U);
  EXPECT_GT(candidate(detoured).path_length_m, candidate(initial).path_length_m);

  // A cell that vanishes can only unblock blocked edges: the detour's edges
  // beside the obstacle stay priced, and the direct route comes back.
  auto reopened = std::make_shared<ObservedOccupancyGrid3D>(*blocked);
  ASSERT_TRUE(reopened->setState(obstacle, ObservedVoxelState::kFree));
  const PlannerUpdate3D restored = planner.plan(
      request(start, goal,
              world(reopened, 3U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)})));
  ASSERT_TRUE(restored.publishable());
  EXPECT_TRUE(restored.telemetry.search_state_reused);
  EXPECT_GT(restored.telemetry.schedule_edges_forgotten, 0U);
  EXPECT_LE(restored.telemetry.schedule_edges_forgotten,
            detoured.telemetry.schedule_edges_forgotten);
  EXPECT_NEAR(candidate(restored).path_length_m, candidate(initial).path_length_m,
              1.0e-6);
  expectRawValid(candidate(restored).points, *reopened,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     AChangeOutsideTheBodyReachSchedulesNoRepairUntilTheSearchConsultsIt) {
  // One lattice row under a low flight envelope: labels live on the route
  // line and one vertical step above it. A cell six metres above the highest
  // label is only stamped for the lazy clearance check; a cell within the
  // body reach forgets edges and repairs them.
  auto open_occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 1, 12});
  // One occupied cell beyond every label's reach keeps the chunk ranked, so
  // the labels cache their clearances instead of skipping the ranking.
  ASSERT_TRUE(open_occupancy->setState({0, 0, 11}, ObservedVoxelState::kOccupied));
  PersistentPlannerConfig3D config = testConfig();
  config.clearance_ranking_weight = 1.5;
  config.clearance_ranking_distance_m = 6.0;
  config.flight_envelope.maximum_target_z_m = 3.9;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 0.5, 2.5};
  const Point3 goal{12.5, 0.5, 2.5};
  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(open_occupancy, 1U)));
  ASSERT_TRUE(initial.publishable());

  auto far_cell = std::make_shared<ObservedOccupancyGrid3D>(*open_occupancy);
  const GridIndex3D far{7, 0, 9};
  ASSERT_TRUE(far_cell->setState(far, ObservedVoxelState::kOccupied));
  const PlannerUpdate3D cached = planner.plan(request(
      start, goal, world(far_cell, 2U, {ObservedOccupancyGrid3D::chunkIndex(far)})));
  // Nothing to repair: the session keeps its incumbent and converges at once.
  EXPECT_FALSE(cached.publishable());
  EXPECT_TRUE(cached.telemetry.incumbent_retained);
  EXPECT_EQ(cached.progress, SearchProgress3D::kConverged);
  EXPECT_EQ(cached.telemetry.changed_occupied_voxels, 1U);
  EXPECT_EQ(cached.telemetry.schedule_edges_forgotten, 0U);
  EXPECT_EQ(cached.telemetry.affected_lattice_states, 0U);

  // At the level of the highest label the cell touches its edges: they are
  // forgotten, re-priced, and the moved clearance repairs the labels.
  auto near_cell = std::make_shared<ObservedOccupancyGrid3D>(*open_occupancy);
  const GridIndex3D near{7, 0, 3};
  ASSERT_TRUE(near_cell->setState(near, ObservedVoxelState::kOccupied));
  PersistentDStarLitePlanner3D fresh{config};
  ASSERT_TRUE(
      fresh.plan(request(start, goal, world(open_occupancy, 1U))).publishable());
  const PlannerUpdate3D repaired = fresh.plan(request(
      start, goal, world(near_cell, 2U, {ObservedOccupancyGrid3D::chunkIndex(near)})));
  EXPECT_GT(repaired.telemetry.schedule_edges_forgotten, 0U);
  EXPECT_GT(repaired.telemetry.affected_lattice_states, 0U);
  EXPECT_GT(repaired.telemetry.schedule_clearances_rederived, 0U);
}

TEST(PersistentDStarLitePlanner3DTest,
     RepairsTheResidentSearchAfterAnOccupiedCellAppearsOnItsPath) {
  auto initial_occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 10, 6});
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{1.5, 5.5, 2.5};
  const Point3 goal{12.5, 5.5, 2.5};
  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(initial_occupancy, 1U)));
  ASSERT_TRUE(initial.publishable());

  auto changed = std::make_shared<ObservedOccupancyGrid3D>(*initial_occupancy);
  const GridIndex3D obstacle{7, 5, 2};
  ASSERT_TRUE(changed->setState(obstacle, ObservedVoxelState::kOccupied));
  const PlannerUpdate3D repaired = planner.plan(
      request(start, goal,
              world(changed, 2U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)})));

  ASSERT_TRUE(repaired.publishable());
  EXPECT_TRUE(repaired.telemetry.search_state_reused);
  EXPECT_EQ(repaired.telemetry.changed_occupied_voxels, 1U);
  EXPECT_GT(repaired.telemetry.affected_lattice_states, 0U);
  EXPECT_GT(repaired.telemetry.adaptive_edge_queries, 0U);
  EXPECT_EQ(repaired.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_EQ(repaired.telemetry.repair_generation, 1U);
  EXPECT_GT(candidate(repaired).path_length_m, candidate(initial).path_length_m);
  expectRawValid(candidate(repaired).points, *changed,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     MissingIncrementalPredecessorRepairsFromAnExactGridDifference) {
  auto initial_occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 10, 6});
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{1.5, 5.5, 2.5};
  const Point3 goal{12.5, 5.5, 2.5};
  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(initial_occupancy, 1U)));
  ASSERT_TRUE(initial.publishable());

  auto changed = std::make_shared<ObservedOccupancyGrid3D>(*initial_occupancy);
  const GridIndex3D obstacle{7, 5, 2};
  ASSERT_TRUE(changed->setState(obstacle, ObservedVoxelState::kOccupied));
  PersistentPlannerWorld3D skipped_predecessor =
      world(changed, 3U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)});
  skipped_predecessor.incremental_parent_revision = 2U;
  const PlannerUpdate3D repaired =
      planner.plan(request(start, goal, std::move(skipped_predecessor)));

  // The incomplete dirty-chunk delta is replaced by an exact comparison of the
  // two resident grids, so the search keeps its labels and repairs locally.
  ASSERT_TRUE(repaired.publishable());
  EXPECT_TRUE(repaired.telemetry.search_state_reused);
  EXPECT_EQ(repaired.telemetry.changed_occupied_voxels, 1U);
  EXPECT_EQ(repaired.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_GT(candidate(repaired).path_length_m, candidate(initial).path_length_m);
  expectRawValid(candidate(repaired).points, *changed,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     BoundedWorldRepairResumesBeforeContinuingTheShortestPathSearch) {
  auto initial_occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 10, 6});
  PersistentPlannerConfig3D config = testConfig();
  config.maximum_expansions_per_update = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 5.5, 2.5};
  const Point3 goal{12.5, 5.5, 2.5};
  PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(initial_occupancy, 1U)));
  for (std::size_t attempt = 0U; attempt < 5000U && !initial.publishable(); ++attempt) {
    initial = planner.plan(request(start, goal, world(initial_occupancy, 1U)));
  }
  ASSERT_TRUE(initial.publishable());

  auto changed = std::make_shared<ObservedOccupancyGrid3D>(*initial_occupancy);
  const GridIndex3D obstacle{7, 5, 2};
  ASSERT_TRUE(changed->setState(obstacle, ObservedVoxelState::kOccupied));
  PlannerUpdate3D repaired = planner.plan(
      request(start, goal,
              world(changed, 2U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)})));

  EXPECT_TRUE(repaired.telemetry.search_state_reused);
  EXPECT_EQ(repaired.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_EQ(repaired.telemetry.repair_generation, 1U);
  EXPECT_GT(repaired.telemetry.affected_lattice_states, 1U);
  EXPECT_EQ(repaired.telemetry.repair_lattice_states_processed, 1U);
  EXPECT_TRUE(repaired.telemetry.repair_pending);
  EXPECT_GT(repaired.telemetry.repair_lattice_states_pending, 0U);
  EXPECT_EQ(repaired.telemetry.expansions, 0U);

  for (std::size_t attempt = 0U; attempt < 5000U && !repaired.publishable();
       ++attempt) {
    repaired = planner.plan(
        request(start, goal,
                world(changed, 2U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)})));
  }

  ASSERT_TRUE(repaired.publishable());
  EXPECT_FALSE(repaired.telemetry.repair_pending);
  EXPECT_EQ(repaired.telemetry.repair_lattice_states_pending, 0U);
  expectRawValid(candidate(repaired).points, *changed,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     PropagatesANewlyOpenedAdaptiveEdgeIntoPreviouslyUnseenStates) {
  auto blocked = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 10, 6});
  for (int z = 0; z < 6; ++z) {
    for (int y = 0; y < 10; ++y) {
      static_cast<void>(
          blocked->setState(GridIndex3D{7, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 start{2.5, 5.5, 2.5};
  const Point3 goal{11.5, 5.5, 2.5};
  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(blocked, 1U)));
  ASSERT_EQ(initial.progress, SearchProgress3D::kNoRoute);

  auto opened = std::make_shared<ObservedOccupancyGrid3D>(*blocked);
  const GridIndex3D opening{7, 5, 2};
  ASSERT_TRUE(opened->setState(opening, ObservedVoxelState::kUnknown));
  const PlannerUpdate3D repaired = planner.plan(request(
      start, goal, world(opened, 2U, {ObservedOccupancyGrid3D::chunkIndex(opening)})));

  ASSERT_TRUE(repaired.publishable());
  EXPECT_TRUE(repaired.telemetry.search_state_reused);
  EXPECT_EQ(repaired.telemetry.changed_occupied_voxels, 1U);
  EXPECT_GT(repaired.telemetry.affected_lattice_states, 0U);
  EXPECT_EQ(repaired.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_EQ(repaired.telemetry.repair_generation, 1U);
  expectRawValid(candidate(repaired).points, *opened,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     ExecutionTimeRefinementPrefersFewerStopsOverTheShortestZigzag) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 9, 3});
  for (int z = 0; z < 3; ++z) {
    for (int y = 0; y < 9; ++y) {
      for (int x = 0; x < 14; ++x) {
        ASSERT_TRUE(
            occupancy->setState(GridIndex3D{x, y, z}, ObservedVoxelState::kOccupied));
      }
    }
  }
  const auto open = [&](const int x, const int y) {
    static_cast<void>(
        occupancy->setState(GridIndex3D{x, y, 1}, ObservedVoxelState::kUnknown));
  };

  // The lower corridor is shorter but forces a repeated stop-and-turn zigzag.
  for (int x = 1; x <= 3; ++x) {
    open(x, 3);
  }
  for (int x = 3; x <= 5; ++x) {
    open(x, 2);
  }
  for (int x = 5; x <= 7; ++x) {
    open(x, 3);
  }
  for (int x = 7; x <= 9; ++x) {
    open(x, 2);
  }
  for (int x = 9; x <= 12; ++x) {
    open(x, 3);
  }

  // The upper corridor is longer but has only two right-angle stops.
  for (int y = 3; y <= 7; ++y) {
    open(1, y);
    open(12, y);
  }
  for (int x = 1; x <= 12; ++x) {
    open(x, 7);
  }

  PersistentPlannerConfig3D timed_config = testConfig();
  timed_config.maximum_adaptive_lattice_level = 0U;
  timed_config.time_model.maximum_horizontal_acceleration_mps2 = 0.75;
  timed_config.time_model.maximum_vertical_acceleration_mps2 = 0.75;
  timed_config.time_model.maximum_control_jerk_mps3 = 1.5;
  timed_config.time_model.maximum_yaw_rate_radps = 0.5;
  timed_config.time_model.maximum_yaw_acceleration_radps2 = 0.5;
  PersistentDStarLitePlanner3D timed_planner{timed_config};
  const Point3 start{1.5, 3.5, 1.5};
  const Point3 goal{12.5, 3.5, 1.5};

  const PlannerUpdate3D timed =
      timed_planner.plan(request(start, goal, world(occupancy, 1U)));

  ASSERT_TRUE(timed.publishable());
  EXPECT_TRUE(timed.telemetry.execution_time_search_complete);
  EXPECT_EQ(timed.progress, SearchProgress3D::kConverged);
  EXPECT_GT(timed.telemetry.execution_time_search_expansions, 0U);
  EXPECT_GT(timed.telemetry.execution_time_search_objective_s, 0.0);
  EXPECT_TRUE(std::ranges::any_of(candidate(timed).points,
                                  [](const Point3& point) { return point.y > 6.5; }));
  EXPECT_GT(candidate(timed).estimated_stationary_turn_time_s, 0.0);

  PersistentPlannerConfig3D translation_only_config = timed_config;
  translation_only_config.minimum_continuous_turn_alignment = -1.0;
  PersistentDStarLitePlanner3D translation_only_planner{translation_only_config};
  const PlannerUpdate3D translation_only =
      translation_only_planner.plan(request(start, goal, world(occupancy, 1U)));

  ASSERT_TRUE(translation_only.publishable());
  EXPECT_LT(candidate(translation_only).path_length_m, candidate(timed).path_length_m);
  EXPECT_FALSE(std::ranges::any_of(candidate(translation_only).points,
                                   [](const Point3& point) { return point.y > 6.5; }));
  expectRawValid(candidate(timed).points, *occupancy,
                 timed_planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     MovingStartReusesTheBackwardSearchAndMayPublishAStrictImprovement) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 16, 8, 6});
  PersistentDStarLitePlanner3D planner{testConfig()};
  const Point3 first_start{1.5, 3.5, 2.5};
  const Point3 moved_start{5.5, 3.5, 2.5};
  const Point3 goal{14.5, 3.5, 2.5};
  PersistentPlannerRequest3D initial_request =
      request(first_start, goal, world(occupancy, 1U));
  initial_request.session_id = 1U;
  const PlannerUpdate3D initial = planner.plan(initial_request);
  ASSERT_TRUE(initial.publishable());

  // The incumbent is rebased where the moved start lies on it, which is the
  // straight remainder already: nothing strictly better is left to publish in
  // the same session, and a session the consumer opens receives it.
  PersistentPlannerRequest3D moved_request =
      request(moved_start, goal, world(occupancy, 1U));
  moved_request.session_id = 1U;
  EXPECT_FALSE(planner.plan(moved_request).publishable());
  moved_request.session_id = 2U;
  const PlannerUpdate3D moved = planner.plan(moved_request);

  ASSERT_TRUE(moved.publishable());
  EXPECT_TRUE(moved.telemetry.search_state_reused);
  EXPECT_EQ(moved.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_TRUE(moved.telemetry.incumbent_retained);
  EXPECT_TRUE(moved.telemetry.incumbent_available);
  EXPECT_DOUBLE_EQ(candidate(moved).points.front().x, moved_start.x);
  EXPECT_DOUBLE_EQ(candidate(moved).points.front().y, moved_start.y);
  EXPECT_DOUBLE_EQ(candidate(moved).points.front().z, moved_start.z);
  EXPECT_LT(candidate(moved).path_length_m, candidate(initial).path_length_m);
}

TEST(PersistentDStarLitePlanner3DTest,
     MovingTransientDepartureEvidenceDoesNotResetThePersistentRawSearch) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 18, 8});
  PersistentPlannerConfig3D config = testConfig();
  config.maximum_expansions_per_update = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 16.5, 6.5};
  const ProprioceptiveFreeSpaceSeed3D initial_seed{
      .position = start,
      .body_axis = FootprintBodyAxis{},
      .footprint = SweptFootprintConfig{},
  };
  const LaunchSupportContact3D initial_support{
      .seed = initial_seed,
      .contact_cells = {AxisAlignedBox3D{
          .minimum = Point3{1.0, 1.0, 1.0},
          .maximum = Point3{2.0, 2.0, 2.0},
      }},
      .occupied_evidence_cells = 0U,
      .evidence_source = LaunchSupportEvidenceSource::kVehicleLandDetector,
      .maximum_lateral_departure_m = 1.0,
      .minimum_axial_departure_m = 0.0,
      .maximum_axial_settling_m = 1.0,
  };
  ASSERT_TRUE(launchSupportContactValid3D(initial_support));
  PersistentPlannerWorld3D initial_world = world(occupancy, 1U);
  initial_world.proprioceptive_free_space_seed = initial_seed;
  initial_world.launch_support_contact = initial_support;

  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, std::move(initial_world)));
  ASSERT_EQ(initial.progress, SearchProgress3D::kRunning);
  ASSERT_FALSE(initial.telemetry.search_state_reused);

  ProprioceptiveFreeSpaceSeed3D moved_seed = initial_seed;
  moved_seed.position.x += 0.25;
  LaunchSupportContact3D moved_support = initial_support;
  moved_support.seed = moved_seed;
  ASSERT_TRUE(launchSupportContactValid3D(moved_support));
  PersistentPlannerWorld3D refreshed_world = world(occupancy, 1U);
  refreshed_world.proprioceptive_free_space_seed = moved_seed;
  refreshed_world.launch_support_contact = moved_support;
  const PlannerUpdate3D refreshed =
      planner.plan(request(start, goal, std::move(refreshed_world)));

  EXPECT_TRUE(refreshed.telemetry.search_state_reused);
  EXPECT_TRUE(refreshed.telemetry.occupied_world_unchanged);
  EXPECT_EQ(refreshed.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_GE(refreshed.telemetry.records, initial.telemetry.records);
}

TEST(PersistentDStarLitePlanner3DTest,
     BoundedSearchPublishesTheSpatialIncumbentBeforeTimeOptimality) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 18, 8});
  PersistentPlannerConfig3D config = testConfig();
  config.maximum_expansions_per_update = 4U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 16.5, 6.5};

  PlannerUpdate3D result = planner.plan(request(start, goal, world(occupancy, 1U)));
  ASSERT_EQ(result.progress, SearchProgress3D::kRunning);
  EXPECT_FALSE(result.improved_incumbent.has_value());
  const std::uint64_t generation = result.telemetry.search_generation;
  for (std::size_t attempt = 0U; attempt < 5000U && !result.publishable(); ++attempt) {
    result = planner.plan(request(start, goal, world(occupancy, 1U)));
  }

  ASSERT_TRUE(result.publishable())
      << "spatial_expansions=" << result.telemetry.expansions
      << " time_expansions=" << result.telemetry.execution_time_search_expansions
      << " time_records=" << result.telemetry.execution_time_search_records;
  EXPECT_TRUE(result.telemetry.search_state_reused);
  EXPECT_EQ(result.telemetry.search_generation, generation);
  EXPECT_FALSE(result.telemetry.execution_time_search_complete);
  EXPECT_EQ(result.progress, SearchProgress3D::kRunning);
  // Anytime publications are shortcut-simplified like converged ones; the
  // refinement still continues afterwards.
  expectRawValid(candidate(result).points, *occupancy,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     LongAnisotropicUnknownMissionPublishesAnAnytimeRouteWithinTheHealthBudget) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{-30.0, -30.0, 0.0, 0.25, 1380, 2100, 160});
  PersistentPlannerConfig3D config = testConfig();
  config.minimum_horizontal_step_m = 2.0;
  config.minimum_vertical_step_m = 1.0;
  config.maximum_adaptive_lattice_level = 2U;
  config.time_model.maximum_horizontal_speed_mps = 6.567;
  config.time_model.maximum_vertical_speed_mps = 5.0;
  config.time_model.maximum_translational_speed_mps = 6.567;
  config.goal_tolerance_m = 2.0;
  config.feasibility_first_enabled = true;
  config.maximum_compute_time_ms = 150.0;
  config.flight_envelope.minimum_target_z_m = 1.0;
  config.flight_envelope.maximum_target_z_m = 39.0;
  PersistentDStarLitePlanner3D planner{config};

  PlannerUpdate3D result = planner.plan(request(
      Point3{54.0, 54.0, 18.0}, Point3{216.0, 378.0, 18.0}, world(occupancy, 1U)));
  std::size_t slices = 1U;
  // A slice's telemetry is its own: a route the feasibility search found as a
  // slice's budget ran out is published by the next, which expands nothing
  // (the gate beside another build, 2026-12-22: two slices of 150 ms).
  std::size_t feasibility_expansions = result.telemetry.feasibility_expansions;
  for (; slices < 30U && !result.publishable(); ++slices) {
    result = planner.plan(request(Point3{54.0, 54.0, 18.0}, Point3{216.0, 378.0, 18.0},
                                  world(occupancy, 1U)));
    feasibility_expansions += result.telemetry.feasibility_expansions;
  }

  EXPECT_TRUE(result.publishable())
      << "slices=" << slices << " records=" << result.telemetry.records
      << " open=" << result.telemetry.open_entries
      << " expansions=" << result.telemetry.expansions
      << " time_expansions=" << result.telemetry.execution_time_search_expansions
      << " search_ms=" << result.telemetry.search_ms;
  // The anytime route comes from whichever search reaches the goal first
  // within the health budget: the feasibility-first search, or the persistent
  // search itself once its vertex maintenance leaves it enough of the budget.
  EXPECT_LE(slices, 10U);
  EXPECT_TRUE(result.telemetry.feasibility_attempted ||
              candidate(result).source ==
                  SpatialRouteCandidateSource3D::kExecutionTimeRefinement);
  if (candidate(result).source == SpatialRouteCandidateSource3D::kFeasibilitySearch) {
    EXPECT_TRUE(result.telemetry.feasibility_route_found);
    EXPECT_GT(feasibility_expansions, 0U);
  }
  EXPECT_FALSE(result.telemetry.execution_time_search_complete);
  EXPECT_EQ(result.progress, SearchProgress3D::kRunning);
  expectRawValid(candidate(result).points, *occupancy,
                 planner.config().physical_footprint);
}

// A route through a passage only a placed node reaches stays raw-valid when
// the passage closes: the change has to forget the edges of the placed node,
// whose points stand off the cells the reach is measured from.
TEST(PersistentDStarLitePlanner3DTest, AClosedPlacedPassageForgetsItsEdges) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 0.25, 96, 48, 24});
  PersistentPlannerConfig3D config = testConfig();
  config.minimum_horizontal_step_m = 2.0;
  config.minimum_vertical_step_m = 2.0;
  config.physical_footprint.radius_m = 0.4;
  config.physical_footprint.perimeter_samples = 8U;
  config.physical_footprint.radial_rings = 1U;
  config.physical_footprint.axial_samples = 1U;
  config.physical_footprint.sweep_step_m = 0.1;
  config.flight_envelope.maximum_target_z_m = 4.0;
  config.feasibility_first_enabled = true;
  // A wall across x in [10, 11), pierced by a lane at y in [5.2, 6.4): the
  // lane lies between the lattice rows on the odd metres, so only a placed
  // node stands in it.
  const auto fill = [&](const int x, const int y) {
    for (int z = 0; z < 24; ++z) {
      if (!occupancy->setState({x, y, z}, ObservedVoxelState::kOccupied)) {
        throw std::logic_error{"fixture cell outside the grid"};
      }
    }
  };
  for (int x = 40; x < 42; ++x) {
    for (int y = 0; y < 48; ++y) {
      if (y >= 21 && y < 26) {
        continue;
      }
      fill(x, y);
    }
  }
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{3.0, 5.8, 1.0};
  const Point3 goal{19.0, 5.8, 1.0};
  PlannerUpdate3D update;
  for (int attempt = 0; attempt < 40 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.publishable()) << "no route through the placed lane";
  expectRawValid(candidate(update).points, *occupancy,
                 planner.config().physical_footprint);

  // The lane closes. Whatever the search offers next must be valid on the
  // world it was planned on -- never the remembered way through.
  auto closed = std::make_shared<ObservedOccupancyGrid3D>(*occupancy);
  std::vector<OccupancyChunkIndex3D> dirty;
  for (int x = 40; x < 42; ++x) {
    for (int y = 21; y < 26; ++y) {
      for (int z = 0; z < 24; ++z) {
        static_cast<void>(closed->setState({x, y, z}, ObservedVoxelState::kOccupied));
        dirty.push_back(ObservedOccupancyGrid3D::chunkIndex(GridIndex3D{x, y, z}));
      }
    }
  }
  std::ranges::sort(dirty, [](const OccupancyChunkIndex3D& first,
                              const OccupancyChunkIndex3D& second) {
    return std::tie(first.x, first.y, first.z) < std::tie(second.x, second.y, second.z);
  });
  dirty.erase(std::ranges::unique(dirty,
                                  [](const OccupancyChunkIndex3D& first,
                                     const OccupancyChunkIndex3D& second) {
                                    return first.x == second.x && first.y == second.y &&
                                           first.z == second.z;
                                  })
                  .begin(),
              dirty.end());
  for (int attempt = 0; attempt < 20; ++attempt) {
    const PlannerUpdate3D after =
        planner.plan(request(start, goal, world(closed, 2U, dirty)));
    if (after.improved_incumbent.has_value()) {
      expectRawValid(candidate(after).points, *closed,
                     planner.config().physical_footprint);
    }
  }
}

// A vehicle with no route of its own is given the shortened update whatever
// the search session still holds: the incumbent the session keeps improving
// is a route the executor has already lost, and every full-budget update it
// spends is time the vehicle stands without one.
TEST(PersistentDStarLitePlanner3DTest, AVehicleWithoutARouteGetsTheShortenedUpdate) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 0.25, 240, 240, 40});
  PersistentPlannerConfig3D config = testConfig();
  config.minimum_horizontal_step_m = 2.0;
  config.maximum_compute_time_ms = 150.0;
  config.maximum_no_route_compute_time_ms = 60.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{2.0, 2.0, 1.0};
  const Point3 goal{56.0, 56.0, 1.0};

  const PlannerUpdate3D first =
      planner.plan(request(start, goal, world(occupancy, 1U)));
  EXPECT_DOUBLE_EQ(first.telemetry.compute_budget_ms,
                   config.maximum_no_route_compute_time_ms)
      << "the first update of a session holds no incumbent";

  int attempt = 0;
  for (; attempt < 40; ++attempt) {
    const PlannerUpdate3D holding =
        planner.plan(request(start, goal, world(occupancy, 1U)));
    if (holding.telemetry.compute_budget_ms == config.maximum_compute_time_ms) {
      break;
    }
  }
  ASSERT_LT(attempt, 40) << "the search never took an incumbent";

  PersistentPlannerRequest3D lost = request(start, goal, world(occupancy, 1U));
  lost.vehicle_route_available = false;
  const PlannerUpdate3D without_route = planner.plan(lost);
  EXPECT_DOUBLE_EQ(without_route.telemetry.compute_budget_ms,
                   config.maximum_no_route_compute_time_ms);
}

// A cell beside a climbing edge touches the upright body where the body is
// within its height of the cell, not where the cell is nearest the edge in
// 3D. The edge the cell touches is forgotten before either search runs on
// the new world, so the search never extracts a path through it: r718 stood
// without a route home while the feasibility search kept extracting edges the
// update's own changes had closed, and the acceptance refused them one by one.
TEST(PersistentDStarLitePlanner3DTest, ACellBesideAClimbingEdgeForgetsTheEdge) {
  auto open = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 0.25, 24, 12, 20});
  PersistentPlannerConfig3D config = testConfig();
  config.minimum_horizontal_step_m = 2.0;
  config.physical_footprint.radius_m = 0.82;
  config.physical_footprint.lower_extent_m = 0.23;
  config.physical_footprint.upper_extent_m = 0.35;
  config.physical_footprint.perimeter_samples = 12U;
  config.physical_footprint.radial_rings = 2U;
  config.physical_footprint.axial_samples = 3U;
  config.physical_footprint.sweep_step_m = 0.25;
  config.feasibility_first_enabled = true;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.0, 1.0, 1.5};
  const Point3 goal{3.0, 1.0, 2.5};
  PlannerUpdate3D update;
  for (int attempt = 0; attempt < 20 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(open, 1U)));
  }
  ASSERT_TRUE(update.publishable());
  ASSERT_EQ(candidate(update).points.size(), 2U) << "the climb is one edge";

  // Above and behind the body halfway up the climb: the station nearest the
  // cell in 3D is where the body has already climbed past it.
  auto touched = std::make_shared<ObservedOccupancyGrid3D>(*open);
  const std::array<GridIndex3D, 2> cells{GridIndex3D{4, 3, 9}, GridIndex3D{4, 4, 9}};
  std::vector<OccupancyChunkIndex3D> dirty;
  for (const GridIndex3D cell : cells) {
    ASSERT_TRUE(touched->setState(cell, ObservedVoxelState::kOccupied));
    dirty.push_back(ObservedOccupancyGrid3D::chunkIndex(cell));
  }
  dirty.erase(std::ranges::unique(dirty,
                                  [](const OccupancyChunkIndex3D& first,
                                     const OccupancyChunkIndex3D& second) {
                                    return first.x == second.x && first.y == second.y &&
                                           first.z == second.z;
                                  })
                  .begin(),
              dirty.end());
  bool published{false};
  for (int attempt = 0; attempt < 20; ++attempt) {
    const PlannerUpdate3D after =
        planner.plan(request(start, goal, world(touched, 2U, dirty)));
    EXPECT_EQ(after.telemetry.feasibility_last_invalid_segment, 0U)
        << "a path through the touched edge was extracted";
    if (after.improved_incumbent.has_value()) {
      published = true;
      expectRawValid(candidate(after).points, *touched,
                     planner.config().physical_footprint);
    }
  }
  EXPECT_TRUE(published);
}

} // namespace
} // namespace drone_city_nav
