#include "drone_city_nav/persistent_dstar_lite_planner_3d.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "persistent_dstar_lite_planner_3d_test_support.hpp"

namespace drone_city_nav {
namespace {

// The route the persistent session resolves is a route the vehicle can fly.
// Held only as the refinement's anytime bound it reached nobody, and a vehicle
// with no route waited on the feasibility search while D* already had one.
TEST(PersistentDStarLitePlanner3DTest,
     TheResolvedSpatialRouteIsPublishedWithNoIncumbent) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 16, 6, 8});
  for (int x = 0; x < 16; ++x) {
    for (int y = 0; y < 6; ++y) {
      ASSERT_TRUE(occupancy->setState({x, y, 0}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  // No feasibility branch: whatever is published came from the session itself.
  config.feasibility_first_enabled = false;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 2.5, 3.5};
  const Point3 goal{14.5, 2.5, 3.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 8 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }

  ASSERT_TRUE(update.publishable());
  EXPECT_FALSE(update.telemetry.feasibility_attempted);
  const SpatialRouteCandidate3D& published = candidate(update);
  EXPECT_EQ(published.source, SpatialRouteCandidateSource3D::kSpatialSearch);
  expectRawValid(published.points, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     TheFeasibilityFirstRouteClimbsOutOfAMetreItCouldOnlyCrawlAlong) {
  // A known floor two cells thick under a corridor: the unranked feasibility
  // search would fly the lowest level right above it. Ranked within its short
  // reach, the tube law prices that level by the crawl execution would have
  // to make there — half a metre of clearance over a 0.5 s response admits
  // 1 m/s against a cruise of 5 — and the search lifts the interior of the
  // route to where the tube admits cruise.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 3, 8});
  for (int x = 0; x < 14; ++x) {
    for (int y = 0; y < 3; ++y) {
      for (int z = 0; z < 2; ++z) {
        ASSERT_TRUE(occupancy->setState({x, y, z}, ObservedVoxelState::kOccupied));
      }
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.clearance_ranking_weight = 1.5;
  config.clearance_ranking_distance_m = 6.0;
  config.tracking_error_tube = TrackingErrorTubeConfig3D{
      .response_time_s = 0.5, .minimum_progress_speed_mps = 0.5};
  config.feasibility_clearance_ranking_distance_m = 2.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 2.5};
  const Point3 goal{12.5, 1.5, 2.5};
  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 8 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.publishable());
  EXPECT_TRUE(update.telemetry.feasibility_route_found);
  const std::vector<Point3>& points = candidate(update).points;
  ASSERT_GE(points.size(), 3U);
  double interior_minimum_z = std::numeric_limits<double>::infinity();
  for (std::size_t index = 1U; index + 1U < points.size(); ++index) {
    interior_minimum_z = std::min(interior_minimum_z, points[index].z);
  }
  // Node centres at z = 2.5 sit half a metre above the floor's top at 2.0;
  // the ranked search climbs at least one level, where the tube admits more.
  EXPECT_GE(interior_minimum_z, 3.4) << "interior minimum z " << interior_minimum_z;
  expectRawValid(points, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     TheRankedFeasibilitySearchStaysDirectedAcrossAnOpenWorld) {
  // A ranking curve that charged open space would loosen the unranked
  // heuristic and turn the first search into a breadth-first sweep; scaled to
  // its reach it prices only the band near occupied evidence, so a far goal
  // across an open world is reached within a few thousand explored nodes.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 120, 120, 16});
  for (int x = 0; x < 120; ++x) {
    for (int y = 0; y < 120; ++y) {
      ASSERT_TRUE(occupancy->setState({x, y, 0}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.clearance_ranking_weight = 1.5;
  config.clearance_ranking_distance_m = 6.0;
  config.feasibility_clearance_ranking_distance_m = 2.0;
  config.maximum_compute_time_ms = 2000.0;
  config.maximum_no_route_compute_time_ms = 2000.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{2.5, 2.5, 5.5};
  const Point3 goal{117.5, 117.5, 5.5};
  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 4 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.publishable());
  EXPECT_TRUE(update.telemetry.feasibility_route_found);
  EXPECT_LT(update.telemetry.feasibility_explored_nodes, 60000U)
      << "explored " << update.telemetry.feasibility_explored_nodes;
  expectRawValid(candidate(update).points, *occupancy,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     PreparatoryVerticalMotionPassesThroughTheOnlyLowerOpening) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 10, 8});
  for (int z = 3; z < 8; ++z) {
    for (int y = 0; y < 10; ++y) {
      static_cast<void>(
          occupancy->setState(GridIndex3D{6, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 100000U;
  config.maximum_feasibility_compute_time_ms = 900.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{2.5, 5.5, 5.5};
  const Point3 goal{11.5, 5.5, 5.5};

  const PlannerUpdate3D result =
      planner.plan(request(start, goal, world(occupancy, 1U)));

  ASSERT_TRUE(result.publishable());
  EXPECT_TRUE(result.telemetry.feasibility_route_found);
  EXPECT_LT(std::ranges::min_element(candidate(result).points, {}, &Point3::z)->z,
            start.z);
  expectRawValid(candidate(result).points, *occupancy,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     TheFeasibilitySearchKeepsItsLabelsBeyondAnEdgeAChangeBlocked) {
  // A long corridor ends at a junction with a short exit and a long one. The
  // feasibility search reaches the goal through the short exit; a change then
  // blocks that exit. The labels along the corridor and into the long exit
  // survive the change, so the search re-routes with a fraction of the
  // expansions a search that starts over on the changed world needs.
  const auto corridorWorld = [] {
    auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
        GridBounds3D{0.0, 0.0, 0.0, 1.0, 120, 10, 3});
    for (int z = 0; z < 3; ++z) {
      for (int y = 0; y < 10; ++y) {
        for (int x = 0; x < 120; ++x) {
          static_cast<void>(
              occupancy->setState(GridIndex3D{x, y, z}, ObservedVoxelState::kOccupied));
        }
      }
    }
    const auto open = [&](const int x, const int y) {
      static_cast<void>(
          occupancy->setState(GridIndex3D{x, y, 1}, ObservedVoxelState::kUnknown));
    };
    for (int x = 1; x <= 100; ++x) {
      open(x, 1);
    }
    // The short exit: north from the junction, then east to the goal.
    for (int y = 2; y <= 8; ++y) {
      open(100, y);
    }
    for (int x = 101; x <= 110; ++x) {
      open(x, 8);
    }
    // The long exit: east past the junction, north, then back west.
    for (int x = 101; x <= 118; ++x) {
      open(x, 1);
    }
    for (int y = 2; y <= 8; ++y) {
      open(118, y);
    }
    for (int x = 111; x <= 117; ++x) {
      open(x, 8);
    }
    return occupancy;
  };
  const auto blockShortExit = [](ObservedOccupancyGrid3D& occupancy) {
    for (int y = 3; y <= 5; ++y) {
      static_cast<void>(
          occupancy.setState(GridIndex3D{100, y, 1}, ObservedVoxelState::kOccupied));
    }
  };
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 100000U;
  config.maximum_feasibility_compute_time_ms = 900.0;
  config.maximum_expansions_per_update = 8U;
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{110.5, 8.5, 1.5};
  const auto planUntilPublishable =
      [&](PersistentDStarLitePlanner3D& planner,
          const std::shared_ptr<ObservedOccupancyGrid3D>& occupancy,
          const std::uint64_t revision, std::size_t& feasibility_expansions) {
        PlannerUpdate3D update;
        for (int attempt = 0; attempt < 12; ++attempt) {
          update = planner.plan(request(start, goal, world(occupancy, revision)));
          feasibility_expansions += update.telemetry.feasibility_expansions;
          if (update.publishable()) {
            break;
          }
        }
        return update;
      };

  auto occupancy = corridorWorld();
  PersistentDStarLitePlanner3D planner{config};
  std::size_t initial_expansions = 0U;
  PlannerUpdate3D update =
      planUntilPublishable(planner, occupancy, 1U, initial_expansions);
  ASSERT_TRUE(update.publishable());
  ASSERT_TRUE(update.telemetry.feasibility_route_found);
  EXPECT_LT(std::ranges::max_element(candidate(update).points, {}, &Point3::x)->x,
            115.0);
  const std::size_t explored_before_change =
      update.telemetry.feasibility_explored_nodes;

  auto blocked_occupancy = std::make_shared<ObservedOccupancyGrid3D>(*occupancy);
  blockShortExit(*blocked_occupancy);
  std::size_t continued_expansions = 0U;
  update = planUntilPublishable(planner, blocked_occupancy, 2U, continued_expansions);
  ASSERT_TRUE(update.publishable());
  EXPECT_TRUE(update.telemetry.feasibility_route_found);
  EXPECT_GT(update.telemetry.feasibility_invalidated_labels, 0U);
  EXPECT_GT(update.telemetry.feasibility_explored_nodes, explored_before_change / 2U)
      << "labels " << update.telemetry.feasibility_explored_nodes << " of "
      << explored_before_change << " survived the change";
  EXPECT_GT(std::ranges::max_element(candidate(update).points, {}, &Point3::x)->x,
            117.0);
  expectRawValid(candidate(update).points, *blocked_occupancy,
                 planner.config().physical_footprint);

  auto changed_occupancy = corridorWorld();
  blockShortExit(*changed_occupancy);
  PersistentDStarLitePlanner3D fresh_planner{config};
  std::size_t fresh_expansions = 0U;
  const PlannerUpdate3D fresh =
      planUntilPublishable(fresh_planner, changed_occupancy, 1U, fresh_expansions);
  ASSERT_TRUE(fresh.publishable());
  ASSERT_TRUE(fresh.telemetry.feasibility_route_found);
  EXPECT_LT(2U * continued_expansions, fresh_expansions)
      << "continued " << continued_expansions << " fresh " << fresh_expansions;
}

TEST(PersistentDStarLitePlanner3DTest,
     FeasibilityIncumbentDoesNotStopTheAnytimeSessionBeforeConvergence) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 18, 8});
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 64U;
  config.maximum_expansions_per_update = 4U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 16.5, 6.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  ASSERT_TRUE(update.publishable());
  ASSERT_EQ(candidate(update).source,
            SpatialRouteCandidateSource3D::kFeasibilitySearch);
  ASSERT_EQ(update.progress, SearchProgress3D::kRunning);
  double best_objective_s = candidate(update).estimated_execution_time_s;
  std::size_t refinement_expansions = update.telemetry.execution_time_search_expansions;

  for (std::size_t continuation = 0U;
       continuation < 5000U && update.progress == SearchProgress3D::kRunning;
       ++continuation) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
    refinement_expansions += update.telemetry.execution_time_search_expansions;
    if (update.publishable()) {
      EXPECT_LT(candidate(update).estimated_execution_time_s, best_objective_s);
      best_objective_s = candidate(update).estimated_execution_time_s;
    }
  }

  EXPECT_EQ(update.progress, SearchProgress3D::kConverged);
  EXPECT_TRUE(update.telemetry.execution_time_search_complete);
  EXPECT_TRUE(update.telemetry.incumbent_available);
  EXPECT_GT(refinement_expansions, 0U);
}

TEST(PersistentDStarLitePlanner3DTest,
     FeasibilityFirstSearchUsesTheFull3DTimeObjectiveForARawValidDetour) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 30, 20, 5});
  for (int z = 0; z < 5; ++z) {
    for (int y = 3; y < 20; ++y) {
      ASSERT_TRUE(
          occupancy->setState(GridIndex3D{12, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.physical_footprint.radius_m = 0.4;
  config.physical_footprint.lower_extent_m = 0.2;
  config.physical_footprint.upper_extent_m = 0.2;
  config.physical_footprint.perimeter_samples = 8U;
  config.physical_footprint.radial_rings = 1U;
  config.physical_footprint.axial_samples = 3U;
  config.physical_footprint.sweep_step_m = 0.25;
  const Point3 start{2.5, 3.5, 2.5};
  const Point3 goal{27.5, 17.5, 2.5};
  ASSERT_FALSE(validateRawSweptFootprint(*occupancy, start, FootprintBodyAxis{}, goal,
                                         FootprintBodyAxis{}, config.physical_footprint)
                   .accepted());

  PersistentDStarLitePlanner3D planner{config};
  const PlannerUpdate3D result =
      planner.plan(request(start, goal, world(occupancy, 1U)));

  ASSERT_TRUE(result.publishable());
  EXPECT_TRUE(result.telemetry.feasibility_attempted);
  EXPECT_TRUE(result.telemetry.feasibility_route_found)
      << "feasibility_expansions=" << result.telemetry.feasibility_expansions
      << " raw_checks=" << result.telemetry.raw_edge_validation_checks
      << " graph_expansions=" << result.telemetry.expansions
      << " records=" << result.telemetry.records
      << " open=" << result.telemetry.open_entries
      << " search_ms=" << result.telemetry.search_ms;
  EXPECT_GT(result.telemetry.feasibility_expansions, 1U);
  EXPECT_GT(candidate(result).points.size(), 2U);
  expectRawValid(candidate(result).points, *occupancy,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     ExhaustedFeasibilitySliceStillAdvancesTheResidentOptimalSearch) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 24, 16, 5});
  for (int z = 0; z < 5; ++z) {
    for (int y = 2; y < 16; ++y) {
      ASSERT_TRUE(
          occupancy->setState(GridIndex3D{11, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 1U;
  config.maximum_expansions_per_update = 4U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{2.5, 3.5, 2.5};
  const Point3 goal{21.5, 13.5, 2.5};

  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(occupancy, 1U)));
  ASSERT_EQ(initial.progress, SearchProgress3D::kRunning);
  EXPECT_TRUE(initial.telemetry.feasibility_attempted);
  EXPECT_FALSE(initial.telemetry.feasibility_route_found);
  EXPECT_EQ(initial.telemetry.feasibility_expansions, 1U);
  EXPECT_GT(initial.telemetry.expansions, 0U);

  const PlannerUpdate3D continued =
      planner.plan(request(start, goal, world(occupancy, 1U)));
  EXPECT_TRUE(continued.telemetry.search_state_reused);
  EXPECT_EQ(continued.telemetry.search_generation, initial.telemetry.search_generation);
  EXPECT_GE(continued.telemetry.records, initial.telemetry.records);
  EXPECT_GT(continued.telemetry.expansions, 0U);
}

TEST(PersistentDStarLitePlanner3DTest,
     FeasibilityFirstFrontierSurvivesBoundedContinuationSlices) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 32, 24, 5});
  for (int z = 0; z < 5; ++z) {
    for (int y = 0; y <= 20; ++y) {
      ASSERT_TRUE(
          occupancy->setState(GridIndex3D{14, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.maximum_adaptive_lattice_level = 0U;
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 64U;
  config.maximum_expansions_per_update = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{2.5, 4.5, 2.5};
  const Point3 goal{29.5, 4.5, 2.5};

  PlannerUpdate3D result;
  for (std::size_t slice = 0U;
       slice < 128U && !result.telemetry.feasibility_route_found; ++slice) {
    result = planner.plan(request(start, goal, world(occupancy, 1U)));
  }

  ASSERT_TRUE(result.telemetry.feasibility_route_found)
      << "records=" << result.telemetry.records
      << " open=" << result.telemetry.open_entries;
  ASSERT_TRUE(result.publishable());
  EXPECT_EQ(candidate(result).source,
            SpatialRouteCandidateSource3D::kFeasibilitySearch);
  EXPECT_TRUE(result.telemetry.search_state_reused);
  EXPECT_GT(candidate(result).points.size(), 2U);
  expectRawValid(candidate(result).points, *occupancy,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     FeasibilityFirstSearchReplacesAnIncumbentBlockedByNewRawEvidence) {
  auto initial_occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 22, 12, 5});
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 5.5, 2.5};
  const Point3 goal{20.5, 5.5, 2.5};
  const PlannerUpdate3D initial =
      planner.plan(request(start, goal, world(initial_occupancy, 1U)));
  ASSERT_TRUE(initial.publishable());
  ASSERT_TRUE(initial.telemetry.feasibility_route_found);

  auto changed = std::make_shared<ObservedOccupancyGrid3D>(*initial_occupancy);
  const GridIndex3D obstacle{11, 5, 2};
  ASSERT_TRUE(changed->setState(obstacle, ObservedVoxelState::kOccupied));
  const PlannerUpdate3D replacement = planner.plan(
      request(start, goal,
              world(changed, 2U, {ObservedOccupancyGrid3D::chunkIndex(obstacle)})));

  ASSERT_TRUE(replacement.publishable());
  EXPECT_FALSE(replacement.telemetry.incumbent_retained);
  EXPECT_TRUE(replacement.telemetry.feasibility_attempted);
  EXPECT_TRUE(replacement.telemetry.feasibility_route_found);
  EXPECT_GT(candidate(replacement).points.size(), candidate(initial).points.size());
  expectRawValid(candidate(replacement).points, *changed,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     TheFeasibilitySearchTakesTheUpdateBeyondThePersistentSessionReserve) {
  using std::chrono::milliseconds;
  // The session keeps its configured reserve, at most a third of the update.
  EXPECT_EQ(feasibilitySearchBudget3D(milliseconds{150}, milliseconds{140}, true),
            milliseconds{100});
  EXPECT_EQ(feasibilitySearchBudget3D(milliseconds{150}, milliseconds{140}, false),
            milliseconds{150});
  EXPECT_EQ(feasibilitySearchBudget3D(milliseconds{150}, milliseconds{40}, true),
            milliseconds{110});
  EXPECT_EQ(feasibilitySearchBudget3D(milliseconds{60}, milliseconds{50}, true),
            milliseconds{40});
  EXPECT_EQ(feasibilitySearchBudget3D(milliseconds{-5}, milliseconds{140}, true),
            milliseconds{0});
  EXPECT_EQ(feasibilitySearchBudget3D(milliseconds{150}, milliseconds{-1}, true),
            milliseconds{150});
}

TEST(PersistentDStarLitePlanner3DTest,
     AStartInContactWithObservedEvidenceStillAnchorsTheSearch) {
  // Observed evidence closed in on the vehicle's own cell. Without the
  // proprioceptive seed no departure validates and the planner reports the
  // start unavailable; with it the departure to a free anchor is contact
  // evidence and the search proceeds from the vehicle's true pose.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 18, 8});
  ASSERT_TRUE(occupancy->setState(GridIndex3D{1, 1, 1}, ObservedVoxelState::kOccupied));
  PersistentPlannerConfig3D config = testConfig();
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 16.5, 6.5};

  const PlannerUpdate3D unseeded =
      planner.plan(request(start, goal, world(occupancy, 1U)));
  EXPECT_EQ(unseeded.input_status, PlannerInputStatus3D::kStartUnavailable);

  PersistentPlannerWorld3D seeded_world = world(occupancy, 1U);
  seeded_world.proprioceptive_free_space_seed = ProprioceptiveFreeSpaceSeed3D{
      .position = start,
      .body_axis = FootprintBodyAxis{},
      .footprint = config.physical_footprint,
      .contact_tolerance_m = 0.5,
  };
  const PlannerUpdate3D seeded =
      planner.plan(request(start, goal, std::move(seeded_world)));
  ASSERT_EQ(seeded.input_status, PlannerInputStatus3D::kAccepted);
  EXPECT_NE(seeded.progress, SearchProgress3D::kInvalidated);
  ASSERT_TRUE(seeded.improved_incumbent.has_value());
  const std::vector<Point3>& path = candidate(seeded).points;
  ASSERT_GE(path.size(), 2U);
  EXPECT_NEAR(path.front().x, start.x, 1.0e-9);
  EXPECT_NEAR(path.front().y, start.y, 1.0e-9);
  EXPECT_NEAR(path.front().z, start.z, 1.0e-9);
  EXPECT_NEAR(path.back().x, goal.x, 1.0e-9);
  EXPECT_NEAR(path.back().y, goal.y, 1.0e-9);
  EXPECT_NEAR(path.back().z, goal.z, 1.0e-9);
}

// r5396: the search was anchored on the ground before the take-off and kept
// its anchor through the climb, 0.8 m under the hover; the first route went
// back down to it, and the vehicle followed it into the floor.
TEST(PersistentDStarLitePlanner3DTest,
     ASearchTheVehicleClimbedAwayFromIsAnchoredAgain) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 16, 6, 8});
  // A wall with its opening at the top: no straight connector reaches the
  // goal, and one expansion an update keeps the search going.
  for (int y = 0; y < 6; ++y) {
    for (int z = 0; z < 7; ++z) {
      ASSERT_TRUE(occupancy->setState({8, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.maximum_feasibility_expansions_per_update = 1U;
  config.maximum_expansions_per_update = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 goal{14.5, 2.5, 2.5};
  const auto anchor_z = [&](const double start_z) {
    const PlannerUpdate3D update =
        planner.plan(request(Point3{1.5, 2.5, start_z}, goal, world(occupancy, 1U)));
    EXPECT_TRUE(update.telemetry.feasibility_attempted);
    EXPECT_FALSE(update.publishable());
    return update.telemetry.feasibility_anchor.z;
  };
  EXPECT_NEAR(anchor_z(1.5), 1.5, 1.0e-9);
  // A drift keeps it, nearer the node above as the vehicle is.
  EXPECT_NEAR(anchor_z(2.1), 1.5, 1.0e-9);
  // A climb does not.
  EXPECT_NEAR(anchor_z(2.3), 2.5, 1.0e-9);
}

TEST(PersistentDStarLitePlanner3DTest, AStaleSeedIsReanchoredAtTheRequestStart) {
  // The request's seed was captured a continuation earlier, two metres from
  // where the vehicle now stands in contact with observed evidence. The seed
  // is the vehicle's own pose, so the planner re-anchors it at the start and
  // the departure validates as it does for the node's own validators; the
  // telemetry reports how far the copy had lagged.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 18, 8});
  ASSERT_TRUE(occupancy->setState(GridIndex3D{1, 1, 1}, ObservedVoxelState::kOccupied));
  PersistentPlannerConfig3D config = testConfig();
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 16.5, 6.5};

  PersistentPlannerWorld3D stale_world = world(occupancy, 1U);
  stale_world.proprioceptive_free_space_seed = ProprioceptiveFreeSpaceSeed3D{
      .position = Point3{3.5, 1.5, 1.5},
      .body_axis = FootprintBodyAxis{},
      .footprint = config.physical_footprint,
      .contact_tolerance_m = 0.5,
  };
  const PlannerUpdate3D update =
      planner.plan(request(start, goal, std::move(stale_world)));

  ASSERT_EQ(update.input_status, PlannerInputStatus3D::kAccepted);
  EXPECT_NEAR(update.telemetry.departure_seed_distance_m, 2.0, 1.0e-9);
  EXPECT_NEAR(update.telemetry.departure_seed_contact_tolerance_m, 0.5, 1.0e-9);
  ASSERT_TRUE(update.improved_incumbent.has_value());
  const std::vector<Point3>& path = candidate(update).points;
  ASSERT_GE(path.size(), 2U);
  EXPECT_NEAR(path.front().x, start.x, 1.0e-9);
  EXPECT_NEAR(path.front().y, start.y, 1.0e-9);
}

TEST(PersistentDStarLitePlanner3DTest,
     AnExhaustedPocketIsNotExploredAgainFromAnotherAnchorInsideIt) {
  // The vehicle stands in a closed room: every reachable anchor is inside it,
  // and a search from any of them exhausts the same room. Once exhausted on
  // a world that does not change, the search is not run again from the next
  // anchor of the walk; a world that opens the room runs it, and the route
  // is found.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 20, 10, 4});
  const auto set = [&occupancy](const int x, const int y, const int z) {
    if (occupancy->state(GridIndex3D{x, y, z}) != ObservedVoxelState::kOccupied) {
      ASSERT_TRUE(occupancy->setState({x, y, z}, ObservedVoxelState::kOccupied));
    }
  };
  for (int x = 0; x < 20; ++x) {
    for (int y = 0; y < 10; ++y) {
      set(x, y, 0);
      set(x, y, 3);
    }
  }
  for (int y = 0; y < 10; ++y) {
    for (int z = 0; z < 4; ++z) {
      set(0, y, z);
      set(9, y, z);
      set(19, y, z);
    }
  }
  for (int x = 0; x < 20; ++x) {
    for (int z = 0; z < 4; ++z) {
      set(x, 0, z);
      set(x, 9, z);
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.feasibility_goal_connector_reach_m = 2.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{4.5, 4.5, 1.5};
  const Point3 goal{15.5, 4.5, 1.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  int exhausted_at = -1;
  for (int attempt = 0; attempt < 8; ++attempt) {
    if (update.telemetry.feasibility_frontier_exhausted) {
      exhausted_at = attempt;
      break;
    }
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_GE(exhausted_at, 0);
  ASSERT_FALSE(update.telemetry.feasibility_route_found);

  std::size_t skipped_updates = 0U;
  for (int attempt = 0; attempt < 6; ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
    ASSERT_FALSE(update.telemetry.feasibility_route_found);
    if (update.telemetry.feasibility_anchor_in_closed_component) {
      EXPECT_FALSE(update.telemetry.feasibility_attempted);
      ++skipped_updates;
    }
  }
  EXPECT_GE(skipped_updates, 4U);

  // The wall opens: the search runs on the changed world and finds the way.
  auto opened = std::make_shared<ObservedOccupancyGrid3D>(*occupancy);
  for (int z = 1; z < 3; ++z) {
    ASSERT_TRUE(opened->setState({9, 4, z}, ObservedVoxelState::kFree));
    ASSERT_TRUE(opened->setState({9, 5, z}, ObservedVoxelState::kFree));
  }
  update = planner.plan(request(start, goal, world(opened, 2U)));
  for (int attempt = 0; attempt < 20 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(opened, 2U)));
  }
  ASSERT_TRUE(update.publishable());
  expectRawValid(candidate(update).points, *opened,
                 planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     AGoalWhoseAnchorIsWalledInIsReachedAtANodeWithinTheTolerance) {
  // The goal sits on a lattice node that occupied evidence has walled in on
  // every side: admissible, so the goal connection anchors there, but no
  // lattice edge leads to it. The node two metres before the wall is inside
  // the goal tolerance, and the search ends on it instead of exhausting the
  // corridor around the anchor it cannot reach.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 20, 5, 3});
  const Point3 goal{17.5, 2.5, 1.5};
  for (int x = 16; x <= 18; ++x) {
    for (int y = 1; y <= 3; ++y) {
      for (int z = 0; z <= 2; ++z) {
        if (x == 17 && y == 2 && z == 1) {
          continue;
        }
        ASSERT_TRUE(
            occupancy->setState(GridIndex3D{x, y, z}, ObservedVoxelState::kOccupied));
      }
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.feasibility_goal_connector_reach_m = 2.0;
  config.goal_tolerance_m = 2.5;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 2.5, 1.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 40 && !update.telemetry.feasibility_route_found;
       ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }

  ASSERT_TRUE(update.telemetry.feasibility_route_found)
      << "closest_goal_m=" << update.telemetry.feasibility_closest_goal_distance_m
      << " restarts=" << update.telemetry.feasibility_restarts
      << " exhausted=" << update.telemetry.feasibility_frontier_exhausted;
  EXPECT_EQ(update.telemetry.feasibility_restarts, 0U);
  EXPECT_FALSE(update.telemetry.feasibility_frontier_exhausted);
  const std::vector<Point3>& path = candidate(update).points;
  ASSERT_GE(path.size(), 2U);
  EXPECT_LE(distance3D(path.back(), goal), config.goal_tolerance_m);
  EXPECT_GT(distance3D(path.back(), goal), 1.0);
  expectRawValid(path, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     AGoalBehindAWallIsReachedItselfNotAtTheTolerancesEdge) {
  // A wall three cells wide stands between the approach and the goal. The
  // first node the search expands inside the goal tolerance is before the
  // wall, three metres from the goal with no straight connector to it, and
  // the search used to end there. Going on round the wall's end it reaches
  // the goal itself. The backward search is given one expansion an update,
  // so the route is the forward search's own and not a meeting of the two.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 22, 9, 3});
  for (int z = 0; z <= 2; ++z) {
    for (int y = 3; y <= 5; ++y) {
      ASSERT_TRUE(
          occupancy->setState(GridIndex3D{15, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.feasibility_goal_connector_reach_m = 3.2;
  config.goal_tolerance_m = 3.2;
  config.maximum_feasibility_expansions_per_update = 100000U;
  config.maximum_feasibility_compute_time_ms = 900.0;
  config.maximum_expansions_per_update = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 4.5, 1.5};
  const Point3 goal{17.5, 4.5, 1.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 40 && !update.telemetry.feasibility_route_found;
       ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }

  ASSERT_TRUE(update.telemetry.feasibility_route_found)
      << "closest_goal_m=" << update.telemetry.feasibility_closest_goal_distance_m;
  EXPECT_EQ(update.telemetry.feasibility_meetings, 0U);
  const std::vector<Point3>& path = candidate(update).points;
  ASSERT_GE(path.size(), 2U);
  EXPECT_LT(distance3D(path.back(), goal), 0.1)
      << "expansions=" << update.telemetry.feasibility_expansions;
  expectRawValid(path, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest, AGoalTheBodyCannotOccupyIsReachedAtItsAnchor) {
  // The goal sits a hand's width from the corridor wall: a point the body
  // cannot occupy, so no straight connector to it clears, while its anchor
  // -- the nearest admissible lattice node -- is reached by lattice edges.
  // The search must end on the anchor instead of exhausting the corridor and
  // restarting around a goal it stands a metre from.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 4, 3});
  // A wall along the whole corridor at y in [0, 1].
  for (int x = 0; x < 18; ++x) {
    for (int z = 0; z < 3; ++z) {
      ASSERT_TRUE(
          occupancy->setState(GridIndex3D{x, 0, z}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.feasibility_goal_connector_reach_m = 2.0;
  config.goal_tolerance_m = 2.0;
  // A body of 0.4 m: the node a cell away from the wall face is admissible,
  // a point a hand's width from it is not.
  config.physical_footprint.radius_m = 0.4;
  config.physical_footprint.body_radius_m = 0.4;
  config.physical_footprint.lower_extent_m = 0.2;
  config.physical_footprint.upper_extent_m = 0.2;
  config.physical_footprint.body_lower_extent_m = 0.2;
  config.physical_footprint.body_upper_extent_m = 0.2;
  config.physical_footprint.perimeter_samples = 8U;
  config.physical_footprint.radial_rings = 1U;
  config.physical_footprint.axial_samples = 1U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 2.5, 1.5};
  const Point3 goal{16.5, 1.10, 1.5};
  ASSERT_FALSE(validateRawFootprintAt(*occupancy, goal, FootprintBodyAxis{},
                                      config.physical_footprint)
                   .accepted());

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 40 && !update.telemetry.feasibility_route_found;
       ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }

  ASSERT_TRUE(update.telemetry.feasibility_route_found)
      << "closest_goal_m=" << update.telemetry.feasibility_closest_goal_distance_m
      << " restarts=" << update.telemetry.feasibility_restarts
      << " exhausted=" << update.telemetry.feasibility_frontier_exhausted;
  EXPECT_EQ(update.telemetry.feasibility_restarts, 0U);
  const std::vector<Point3>& path = candidate(update).points;
  ASSERT_GE(path.size(), 2U);
  // The route ends on the anchor, within the tolerance, not on the goal.
  EXPECT_LE(distance3D(path.back(), goal), config.goal_tolerance_m);
  EXPECT_GT(distance3D(path.back(), goal), 0.2);
  expectRawValid(path, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     AGoalConnectorAcrossOpenSpaceIsPricedFromClearancesInsteadOfSwept) {
  // An open hall above a known floor, the goal thirteen metres from the
  // start and the connector reach ten. Every expanded node in reach used to
  // sweep the straight connector to the goal; the endpoint clearances now
  // answer for them across open space (both are capped at the six-metre
  // ranking reach, which covers half a ten-metre connector plus the body),
  // so the route is found with at most the sweep of the candidate being
  // extracted.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 20, 12, 16});
  for (int x = 0; x < 20; ++x) {
    for (int y = 0; y < 12; ++y) {
      ASSERT_TRUE(occupancy->setState({x, y, 0}, ObservedVoxelState::kOccupied));
    }
  }
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.clearance_ranking_weight = 1.5;
  config.clearance_ranking_distance_m = 6.0;
  config.feasibility_clearance_ranking_distance_m = 6.0;
  config.feasibility_goal_connector_reach_m = 10.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{2.5, 5.5, 8.5};
  const Point3 goal{15.5, 6.5, 8.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 20 && !update.telemetry.feasibility_route_found;
       ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.telemetry.feasibility_route_found);
  EXPECT_LE(update.telemetry.feasibility_connector_sweeps, 2U);
  const std::vector<Point3>& points = candidate(update).points;
  ASSERT_GE(points.size(), 2U);
  EXPECT_NEAR(distance3D(points.back(), goal), 0.0, 1.0e-6);
  expectRawValid(points, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest,
     ALabelDroppedNearTheAnchorReparentsTheExploredTreeInsteadOfDroppingIt) {
  // A corridor explored end to end; then occupied evidence closes its second
  // cross-section except one corner cell. Every chain beyond the closure
  // breaks near the anchor. The labels behind it are re-parented through
  // the intact corner instead of being dropped and rebuilt one by one.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 18, 3, 3});
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  // A short goal connector keeps the route on lattice nodes all the way.
  config.feasibility_goal_connector_reach_m = 2.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 1.5, 1.5};
  const Point3 goal{16.5, 1.5, 1.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 20 && !update.telemetry.feasibility_route_found;
       ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.telemetry.feasibility_route_found);
  const std::size_t explored_before = update.telemetry.feasibility_explored_nodes;
  ASSERT_GT(explored_before, 30U);

  auto changed = std::make_shared<ObservedOccupancyGrid3D>(*occupancy);
  for (int y = 0; y < 3; ++y) {
    for (int z = 0; z < 3; ++z) {
      if (y == 0 && z == 0) {
        continue;
      }
      ASSERT_TRUE(
          changed->setState(GridIndex3D{2, y, z}, ObservedVoxelState::kOccupied));
    }
  }

  update = planner.plan(request(start, goal, world(changed, 2U)));
  for (int attempt = 0; attempt < 20 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(changed, 2U)));
  }
  ASSERT_TRUE(update.publishable());
  EXPECT_GT(update.telemetry.feasibility_adopted_labels, 0U);
  EXPECT_LT(update.telemetry.feasibility_invalidated_labels, explored_before / 2U);
  for (const Point3& point : candidate(update).points) {
    const std::optional<GridIndex3D> cell = changed->worldToCell(point);
    ASSERT_TRUE(cell.has_value());
    EXPECT_NE(changed->state(*cell), ObservedVoxelState::kOccupied);
  }
}

TEST(PersistentDStarLitePlanner3DTest,
     EveryPlannerCallReturnsWithinItsBudgetUnderOccupiedChurnAroundTheAnchor) {
  // Occupied evidence flickers around the anchor on every call while the
  // search runs on a bounded budget: no call may hold the thread beyond a
  // small multiple of that budget, whatever the labels behind the churn do.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 24, 12, 6});
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.feasibility_goal_connector_reach_m = 2.0;
  config.maximum_compute_time_ms = 20.0;
  config.maximum_feasibility_compute_time_ms = 8.0;
  config.maximum_expansions_per_update = 400U;
  config.maximum_feasibility_expansions_per_update = 400U;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{1.5, 5.5, 2.5};
  const Point3 goal{22.5, 5.5, 2.5};

  std::uint64_t revision{1U};
  std::uint32_t state{12345U};
  const auto next_random = [&state]() noexcept {
    state = state * 1664525U + 1013904223U;
    return state >> 8U;
  };
  double worst_call_ms{0.0};
  for (int call = 0; call < 200; ++call) {
    auto changed = std::make_shared<ObservedOccupancyGrid3D>(*occupancy);
    for (int toggle = 0; toggle < 6; ++toggle) {
      const GridIndex3D cell{2 + static_cast<int>(next_random() % 6U),
                             static_cast<int>(next_random() % 12U),
                             static_cast<int>(next_random() % 6U)};
      if (distance3D(changed->cellCenter(cell), start) < 1.0) {
        continue;
      }
      const bool occupied = changed->state(cell) == ObservedVoxelState::kOccupied;
      static_cast<void>(changed->setState(
          cell, occupied ? ObservedVoxelState::kFree : ObservedVoxelState::kOccupied));
    }
    occupancy = std::move(changed);
    const auto started = std::chrono::steady_clock::now();
    const PlannerUpdate3D update =
        planner.plan(request(start, goal, world(occupancy, ++revision)));
    const double call_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - started)
                               .count();
    worst_call_ms = std::max(worst_call_ms, call_ms);
    ASSERT_NE(update.input_status, PlannerInputStatus3D::kInvalidInput);
    ASSERT_LT(call_ms, 500.0) << "call " << call << " took " << call_ms << " ms";
  }
  EXPECT_LT(worst_call_ms, 500.0);
}

TEST(PersistentDStarLitePlanner3DTest,
     AGoalInsideOccupiedEvidenceIsReachedWithinItsTolerance) {
  // The goal's own cell is occupied — a floor the lidar has only just seen
  // under a goal set a hand's breadth above it. No node reaches the goal, but
  // the free space around it is within the goal tolerance: the search ends at
  // the nearest such point instead of reporting the goal unavailable.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 14, 6, 6});
  const Point3 start{1.5, 2.5, 2.5};
  const Point3 goal{12.5, 2.5, 2.5};
  ASSERT_TRUE(
      occupancy->setState(GridIndex3D{12, 2, 2}, ObservedVoxelState::kOccupied));
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  config.goal_tolerance_m = 2.0;
  config.departure_refinement_subdivisions = 4U;
  config.maximum_departure_refinement_probes = 512U;
  PersistentDStarLitePlanner3D planner{config};
  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 64 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_EQ(update.input_status, PlannerInputStatus3D::kAccepted);
  EXPECT_TRUE(update.telemetry.goal_refined);
  ASSERT_TRUE(update.publishable());
  const std::vector<Point3>& points = candidate(update).points;
  ASSERT_GE(points.size(), 2U);
  const Point3& endpoint = points.back();
  EXPECT_GT(distance3D(endpoint, goal), 0.0);
  // The route ends inside the goal tolerance -- on the refined point or on a
  // node the search reached within it -- never on the occupied goal itself.
  EXPECT_LE(distance3D(endpoint, goal), config.goal_tolerance_m);
  EXPECT_LE(distance3D(update.telemetry.search_goal, goal), config.goal_tolerance_m);
  expectRawValid(points, *occupancy, planner.config().physical_footprint);

  // A goal in free space is reached exactly, without refinement.
  PersistentDStarLitePlanner3D exact_planner{config};
  const Point3 free_goal{12.5, 4.5, 2.5};
  PlannerUpdate3D exact =
      exact_planner.plan(request(start, free_goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 64 && !exact.publishable(); ++attempt) {
    exact = exact_planner.plan(request(start, free_goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(exact.publishable());
  EXPECT_FALSE(exact.telemetry.goal_refined);
  EXPECT_NEAR(distance3D(candidate(exact).points.back(), free_goal), 0.0, 1.0e-9);
}

} // namespace

// A goal walled off by observed evidence leaves the frontier exhausted with
// no route. The vehicle is given the route to the closest label the search
// reached instead of nothing: standing still observes nothing new, and the
// exhausted component stops the search from running again until the world
// changes.
TEST(PersistentDStarLitePlanner3DTest,
     TheFirstRouteJoinsTheForwardSearchToTheBackwardOneWhereTheirFrontsMeet) {
  // The start stands in a cup whose mouth faces away from the goal, and the
  // goal in a cup whose mouth faces away from the start. A best-first search
  // with the straight line for its estimate floods against the back of the
  // far cup: the forward search round the goal's, the backward one round the
  // start's, and each has the other's far end labelled long before. The first
  // route is the forward search's chain to a node the backward search has
  // labelled and that search's descent from it.
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 1.0, 40, 21, 3});
  const auto wall = [&occupancy](const int x_first, const int x_last, const int y_first,
                                 const int y_last) {
    for (int x = x_first; x <= x_last; ++x) {
      for (int y = y_first; y <= y_last; ++y) {
        for (int z = 0; z < 3; ++z) {
          if (!occupancy->setState({x, y, z}, ObservedVoxelState::kOccupied)) {
            throw std::logic_error{"fixture cell outside the grid"};
          }
        }
      }
    }
  };
  wall(12, 12, 7, 14);
  wall(5, 11, 7, 7);
  wall(5, 11, 14, 14);
  wall(27, 27, 7, 14);
  wall(28, 34, 7, 7);
  wall(28, 34, 14, 14);
  PersistentPlannerConfig3D config = testConfig();
  config.feasibility_first_enabled = true;
  // Neither search crosses the world inside one update.
  config.maximum_expansions_per_update = 40U;
  config.maximum_feasibility_expansions_per_update = 40U;
  // A short goal connector: the forward search ends only beside the goal.
  config.feasibility_goal_connector_reach_m = 2.0;
  PersistentDStarLitePlanner3D planner{config};
  const Point3 start{8.5, 10.5, 1.5};
  const Point3 goal{31.5, 10.5, 1.5};

  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  int updates = 1;
  for (; updates < 400 && !update.telemetry.feasibility_route_found; ++updates) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.telemetry.feasibility_route_found)
      << "closest_goal_m=" << update.telemetry.feasibility_closest_goal_distance_m;
  EXPECT_EQ(update.telemetry.feasibility_meetings, 1U)
      << "the first route did not come by a meeting";
  // The forward search had not yet come round the goal's cup to its mouth.
  EXPECT_GT(update.telemetry.feasibility_closest_goal_distance_m, 4.5)
      << "updates=" << updates
      << " explored=" << update.telemetry.feasibility_explored_nodes;
  const std::vector<Point3>& points = candidate(update).points;
  ASSERT_GE(points.size(), 2U);
  EXPECT_NEAR(distance3D(points.back(), goal), 0.0, 1.0e-6);
  expectRawValid(points, *occupancy, planner.config().physical_footprint);
}

TEST(PersistentDStarLitePlanner3DTest, AnExhaustedSearchOffersItsClosestApproach) {
  auto occupancy = std::make_shared<ObservedOccupancyGrid3D>(
      GridBounds3D{0.0, 0.0, 0.0, 0.25, 96, 40, 24});
  PersistentPlannerConfig3D config = testConfig();
  config.minimum_horizontal_step_m = 2.0;
  config.minimum_vertical_step_m = 2.0;
  config.feasibility_first_enabled = true;
  config.physical_footprint.radius_m = 0.4;
  config.physical_footprint.body_radius_m = 0.4;
  config.physical_footprint.perimeter_samples = 8U;
  config.physical_footprint.radial_rings = 1U;
  config.physical_footprint.axial_samples = 1U;
  config.physical_footprint.sweep_step_m = 0.1;
  config.flight_envelope.maximum_target_z_m = 6.0;
  config.maximum_compute_time_ms = 60.0;
  config.maximum_feasibility_compute_time_ms = 25.0;
  config.maximum_feasibility_expansions_per_update = 100000U;
  config.escape_search_maximum_probes_per_update = 1U << 16U;
  // A wall across the world with no opening at all: the goal beyond it is
  // unreachable, and the closest the search can come to it is the wall.
  for (int y = 0; y < 40; ++y) {
    for (int z = 0; z < 24; ++z) {
      ASSERT_TRUE(occupancy->setState({48, y, z}, ObservedVoxelState::kOccupied));
    }
  }
  const Point3 start{3.0, 5.0, 3.0};
  const Point3 goal{20.0, 5.0, 3.0};
  PersistentDStarLitePlanner3D planner{config};
  PlannerUpdate3D update = planner.plan(request(start, goal, world(occupancy, 1U)));
  for (int attempt = 0; attempt < 120 && !update.publishable(); ++attempt) {
    update = planner.plan(request(start, goal, world(occupancy, 1U)));
  }
  ASSERT_TRUE(update.publishable())
      << "the vehicle is left with no route at all: exhausted="
      << update.telemetry.feasibility_frontier_exhausted
      << " escape_exhausted=" << update.telemetry.escape_search_exhausted
      << " closest=" << update.telemetry.feasibility_closest_goal_distance_m;
  EXPECT_TRUE(update.telemetry.feasibility_closest_approach_published);
  const std::vector<Point3>& points = candidate(update).points;
  ASSERT_GE(points.size(), 2U);
  // The route stops short of the wall and closes distance on the goal.
  EXPECT_LT(points.back().x, 12.0);
  EXPECT_GT(points.back().x, start.x + config.minimum_horizontal_step_m);
  EXPECT_LT(distance3D(points.back(), goal) + config.minimum_horizontal_step_m,
            distance3D(start, goal) + 1.0e-9);
  expectRawValid(points, *occupancy, planner.config().physical_footprint);
}

} // namespace drone_city_nav
