"""Roadmap item 21: the warm bodies that walk through the location (scripts/moving_bodies.py)."""

import math
import sys
import unittest
from pathlib import Path

REPOSITORY = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPOSITORY / "scripts"))

import moving_bodies as bodies  # noqa: E402


class MovingBodiesTest(unittest.TestCase):
    def test_a_body_walks_back_and_forth_at_its_speed(self) -> None:
        walk = bodies.Walk(0.0, 0.0, 4.0, 3.0, 1.0, 1.25, phase=0.0)
        self.assertEqual(5.0, walk.length_m)
        self.assertEqual((0.0, 0.0), walk.state(0.0)[:2])
        x, y, vx, vy = walk.state(2.0)
        self.assertAlmostEqual(2.0, x)
        self.assertAlmostEqual(1.5, y)
        self.assertAlmostEqual(1.25, math.hypot(vx, vy))
        self.assertGreater(vx, 0.0)
        x, y, vx, vy = walk.state(6.0)  # 7.5 m walked: 2.5 m back from the far end
        self.assertAlmostEqual(2.0, x)
        self.assertAlmostEqual(1.5, y)
        self.assertLess(vx, 0.0)
        self.assertEqual(walk.state(1.0), walk.state(1.0 + 8.0), "one round takes 8 s")

    def test_the_seed_draws_where_each_walk_starts_and_a_standing_body_stands(self) -> None:
        text = "0,0,10,0,1,1.2; 5,5,5,9,2,1.0"
        first, second = bodies.parse_walks(text, 7), bodies.parse_walks(text, 7)
        self.assertEqual(first, second)
        self.assertNotEqual([w.phase for w in first], [w.phase for w in bodies.parse_walks(text, 8)])
        self.assertTrue(all(0.0 <= walk.phase < 1.0 for walk in first))
        standing = bodies.parse_walks("3,4,3,4,1,0", 1)[0]
        self.assertEqual((3.0, 4.0, 0.0, 0.0), standing.state(12.0))
        with self.assertRaises(ValueError):
            bodies.parse_walks("0,0,10,0,1", 1)
        with self.assertRaises(ValueError):
            bodies.parse_walks("0,0,10,0,1,9", 1)

    def test_the_body_is_a_person_sized_warm_dynamic_model(self) -> None:
        sdf = bodies.body_sdf(2, 1.0, 2.0, 3.0, Path("/tmp/texture.png"))
        self.assertIn('<model name="walking_body_2"><static>false</static>', sdf)
        self.assertIn("<pose>1.0 2.0 3.85 0 0 0</pose>", sdf)
        self.assertIn("<cylinder><radius>0.25</radius><length>1.7</length></cylinder>", sdf)
        self.assertIn("<temperature>307.0</temperature>", sdf)
        self.assertIn('<collision name="body">', sdf)

    def test_the_walks_stay_in_the_evaluation_component(self) -> None:
        # The walks never leave the process: the runtime starts it on MOVING_BODIES, the variable reaches the
        # container and the manifest, and no production source or launch file names it.
        runtime = (REPOSITORY / "scripts" / "runtime_evidence_runtime.sh").read_text()
        self.assertIn('if [[ -n "${MOVING_BODIES:-}" ]]; then', runtime)
        # With the equals sign: a walk that begins at a negative x is no option.
        self.assertIn('--bodies="${MOVING_BODIES}"', runtime)
        self.assertIn('--seed "${MOVING_BODY_SEED:-${IMPERFECTION_SEED:-0}}"', runtime)
        self.assertIn("    MOVING_BODIES MOVING_BODY_SEED SCENARIO_OBJECTS \\\n    HEAT_SOURCES", runtime)
        container = (REPOSITORY / "scripts" / "container_run.sh").read_text()
        self.assertIn("  MOVING_BODIES\n  MOVING_BODY_SEED\n", container)
        production = [*(REPOSITORY / "drone_city_nav" / "src").rglob("*.[ch]pp"),
                      *(REPOSITORY / "drone_city_nav" / "include").rglob("*.hpp"),
                      *(REPOSITORY / "drone_city_nav" / "launch").glob("*.py")]
        self.assertGreater(len(production), 100)
        for source in production:
            text = source.read_text()
            self.assertNotIn("MOVING_BODIES", text, source.name)
            self.assertNotIn("moving_bodies", text, source.name)
            self.assertNotIn("walking_body", text, source.name)


class BodyEncountersTest(unittest.TestCase):
    def setUp(self) -> None:
        sys.path.insert(0, str(REPOSITORY / "tools"))
        import body_encounters  # noqa: PLC0415
        self.tool = body_encounters

    def test_the_distance_is_to_the_bodys_surface(self) -> None:
        body = (10.0, 5.0, 1.0)  # its axis and the floor it stands on
        distance, gap, over = self.tool.body_distance((12.25, 5.0, 2.0), body)
        self.assertAlmostEqual(2.0, distance)
        self.assertAlmostEqual(2.0, gap)
        self.assertLess(over, 0.0)
        distance, gap, over = self.tool.body_distance((10.1, 5.0, 3.3), body)
        self.assertAlmostEqual(0.6, distance)
        self.assertEqual(0.0, gap)
        self.assertAlmostEqual(0.6, over)

    def test_the_bodys_place_is_read_between_the_rows_of_its_truth(self) -> None:
        # A body walks 1.2 m/s at a vehicle that stands at its own height; the body's truth is written every
        # 0.15 s, the vehicle's every 0.02 s. The two close at the body's walk and no faster: read at the row
        # after each of the vehicle's samples the distance fell in steps of 0.18 m, and the fastest half second
        # read 1.44 m/s (r4795: 1.60 m/s read where the two closed at 1.38, and a margin of -0.01 m for +0.17).
        body = [(0.15 * k, 12.0 - 1.2 * 0.15 * k, 0.0, 0.0) for k in range(60)]
        stamps = [row[0] for row in body]
        self.assertAlmostEqual(12.0 - 1.2 * 1.0, self.tool.place_between(body, stamps, 1.0)[1])
        truth = [(0.02 * k, 0.0, 0.0, 1.0) for k in range(400)]
        met = self.tool.meeting(truth, body)
        self.assertAlmostEqual(1.2, met["closing_mps"], places=6)
        closest_m = 12.0 - 1.2 * truth[-1][0] - self.tool.BODY_RADIUS_M
        self.assertAlmostEqual(closest_m, met["distance_m"], places=6)
        self.assertAlmostEqual(closest_m - self.tool.VEHICLE_RADIUS_M - self.tool.stop_way_m(1.2),
                               met["margin_m"], places=6)

    def test_the_sweep_ahead_of_the_body_is_no_trace(self) -> None:
        import numpy as np  # noqa: PLC0415
        # A body at (40, -16) walking 1.2 m/s along +y: its rows a fifth of a second apart.
        body = [(0.2 * k, 40.0, -18.0 + 0.24 * k, 1.0) for k in range(20)]
        stamps = [row[0] for row in body]
        place = self.tool.at(body, stamps, 1.67)
        walk = self.tool.walk_at(body, stamps, 1.67)
        self.assertAlmostEqual(0.0, walk[0])
        self.assertAlmostEqual(1.2, walk[1])
        centres = np.array([[40.0, place[2] + 1.8, 2.0],   # ahead, within 1.5 s of the walk: the sweep
                            [40.0, place[2] - 1.8, 2.0],   # behind: a trace
                            [40.0, place[2] + 4.0, 2.0],   # ahead beyond the sweep: a trace
                            [42.0, place[2] + 1.0, 2.0]])  # beside the walk: a trace
        self.assertEqual([True, False, False, False],
                         list(self.tool.in_the_sweep(centres, place, walk, 0.25)))
        self.assertFalse(self.tool.in_the_sweep(centres, place, (0.0, 0.0), 0.25).any())

    def test_a_place_the_memory_keeps_is_no_trace(self) -> None:
        import numpy as np  # noqa: PLC0415
        centres = np.array([[40.0, -13.0, 2.0],   # 3 m beside a body read with no walk measured: its place
                            [40.0, -11.0, 2.0],   # 5 m: beyond it
                            [42.0, -16.0, 2.0],   # 2 m ahead of one that walks along +x: its way
                            [38.0, -16.0, 2.0]])  # 2 m behind it: a trace
        standing = [(40.0, -16.0, 0.3, 0.0, 0.0, "warm", 0.0)]
        self.assertEqual([True, False, True, True],
                         list(self.tool.in_a_kept_place(centres, standing, (30.0, -16.0), 0.25)))
        walking = [(40.0, -16.0, 0.3, 1.2, 0.0, "warm", 0.0)]
        self.assertEqual([False, False, True, False],
                         list(self.tool.in_a_kept_place(centres, walking, (25.0, -16.0), 0.25)))
        # Within the rise's distance of the vehicle the stretch to it is the walking body's too.
        self.assertEqual([True, False, True, True],
                         list(self.tool.in_a_kept_place(centres, walking, (30.0, -16.0), 0.25)))
        # Unseen it keeps its place every way; a cluster seen to step keeps its way only within a walk of the
        # vehicle.
        self.assertEqual([True, False, True, True],
                         list(self.tool.in_a_kept_place(centres, [(40.0, -16.0, 0.3, 1.2, 0.0, "warm", 0.4)],
                                                        (30.0, -16.0), 0.25)))
        # Unseen and farther than the rise's distance, the place is carried along the walk last measured too.
        carried = np.array([[45.5, -16.0, 2.0],   # 5.5 m ahead along the walk: the carried place
                            [34.5, -16.0, 2.0]])  # 5.5 m behind: a trace
        self.assertEqual([True, False],
                         list(self.tool.in_a_kept_place(carried, [(40.0, -16.0, 0.3, 1.2, 0.0, "warm", 0.4)],
                                                        (25.0, -16.0), 0.25)))
        stepping = [(40.0, -16.0, 0.3, 1.2, 0.0, "step", 0.0)]
        self.assertFalse(self.tool.in_a_kept_place(centres, stepping, (30.0, -16.0), 0.25).any())
        self.assertEqual([False, False, True, False],
                         list(self.tool.in_a_kept_place(centres, stepping, (37.0, -16.0), 0.25)))
        self.assertFalse(self.tool.in_a_kept_place(centres, [(40.0, -16.0, 0.3, 0.0, 0.0, "step", 0.0)],
                                                   (37.0, -16.0), 0.25).any())
        line = ("[obstacle_memory_3d_node-4] [INFO] [1794650000.5] [obstacle_memory_3d_node]: FOLLOWED_BODIES "
                "followed=1 stepping=1 nearest= [35.8 -16.4 2.2 r0.52 h1.75 v0.00,0.00 n41 a0.0 d5.1 warm u0.0] "
                "[33.4 -15.6 2.4 r0.50 h1.50 v0.39,-0.06 n25 a0.7 d1.7 step u0.0]")
        found = self.tool.READ.search(line)
        self.assertIsNotNone(found)
        self.assertEqual([("35.8", "-16.4", "0.52", "0.00", "0.00", "warm", "0.0"),
                          ("33.4", "-15.6", "0.50", "0.39", "-0.06", "step", "0.0")],
                         self.tool.READ_BODY.findall(found.group(2)))

    def test_a_body_is_seen_in_the_pairs_field_the_cores_or_the_lidars_range(self) -> None:
        vehicle = (0.0, 0.0, 2.0)
        stereo = (self.tool.PAIR_FIELD, self.tool.CORE_FIELD)
        lidar = (self.tool.LIDAR_FIELD,)
        self.assertTrue(self.tool.in_a_field(vehicle, 0.0, (4.0, 0.0, 1.85), stereo))
        self.assertTrue(self.tool.in_a_field(vehicle, 0.0, (15.0, 2.0, 1.85), stereo))     # the core's
        self.assertTrue(self.tool.in_a_field(vehicle, 0.0, (3.0, 3.5, 1.85), stereo))      # 49 degrees off: the pair's
        self.assertFalse(self.tool.in_a_field(vehicle, 0.0, (15.0, 12.0, 1.85), stereo))
        self.assertFalse(self.tool.in_a_field(vehicle, 0.0, (-4.0, 0.0, 1.85), stereo))
        self.assertTrue(self.tool.in_a_field(vehicle, 0.0, (-4.0, 0.0, 1.85), lidar))
        self.assertFalse(self.tool.in_a_field(vehicle, 0.0, (15.0, 0.0, 1.85), lidar))
        # Seen from 10 s to 1 s before the approach: a body that stands ahead all along, nine seconds.
        truth = [(t * 0.1, 0.0, 0.0, 2.0) for t in range(0, 201)]
        ahead = [(t * 0.1, 0.0) for t in range(0, 201)]
        body = [(t * 0.1, 4.0, 0.0, 1.0) for t in range(0, 201)]
        self.assertAlmostEqual(9.0, self.tool.seen_s(truth, ahead, body, 15.0, stereo), delta=0.11)
        turned = [(t * 0.1, math.pi) for t in range(0, 201)]
        self.assertEqual(0.0, self.tool.seen_s(truth, turned, body, 15.0, stereo))

    def test_within_the_rise_a_place_reaches_the_vehicle(self) -> None:
        import numpy as np  # noqa: PLC0415
        centres = np.array([[35.0, -16.0, 2.0],   # midway between a body at 40 and a vehicle at 32
                            [35.0, -11.0, 2.0],   # 5 m beside the stretch
                            [48.0, -16.0, 2.0]])  # 8 m beyond the body
        for word in ("warm", "size"):
            self.assertEqual([True, False, False],
                             list(self.tool.in_a_kept_place(centres, [(40.0, -16.0, 0.3, 0.0, 0.0, word, 0.0)],
                                                            (32.0, -16.0), 0.25)))
        # Farther than the rise's distance a body read by returns keeps its own place and one laid by its size none.
        self.assertFalse(self.tool.in_a_kept_place(centres, [(40.0, -16.0, 0.3, 0.0, 0.0, "warm", 0.0)],
                                                   (25.0, -16.0), 0.25).any())
        near = np.array([[38.0, -16.0, 2.0]])
        self.assertTrue(self.tool.in_a_kept_place(near, [(40.0, -16.0, 0.3, 0.0, 0.0, "warm", 0.0)],
                                                  (25.0, -16.0), 0.25).all())
        self.assertFalse(self.tool.in_a_kept_place(near, [(40.0, -16.0, 0.3, 0.0, 0.0, "size", 0.0)],
                                                   (25.0, -16.0), 0.25).any())

    def test_a_stale_cell_is_one_the_vehicle_could_look_at_since_the_body_left(self) -> None:
        # The body walks from y 0 to 5 and back at 1 m/s; a cell at y 0 is left for 9 s of each ten.
        body = [(t * 0.1, 10.0, 5.0 - abs((t * 0.1) % 10.0 - 5.0), 1.0) for t in range(0, 101)]
        stamps = [row[0] for row in body]
        near = [(t * 0.1, 12.0, 0.0, 2.0) for t in range(0, 101)]
        far = [(t * 0.1, 30.0, 0.0, 2.0) for t in range(0, 101)]
        # The vehicle stands 2 m beyond the cell along x and faces it (pi), or faces away (nought).
        pair = (self.tool.PAIR_FIELD,)
        facing = [(row[0], math.pi) for row in near]
        away = [(row[0], 0.0) for row in near]
        for truth, headings, looked in ((near, facing, True), (near, away, False), (far, facing, False)):
            truth_stamps = [row[0] for row in truth]
            self.assertEqual(looked, self.tool.looked_since_left(body, stamps, truth, truth_stamps, headings,
                                                                 (10.0, 0.0, 2.0), 8.0, pair))
        # Within the layer's life of the body's being away there is nothing yet to look at: three seconds into
        # the walk the body has not been away from the cell at y 5 for longer than the layer lives.
        truth_stamps = [row[0] for row in near]
        self.assertFalse(self.tool.looked_since_left(body, stamps, near, truth_stamps, facing,
                                                     (10.0, 5.0, 2.0), 3.0, pair))
        # A look before the body's last visit is no look at what that visit left: near for the first walk, far
        # once the body has come back and gone again.
        body = [(t * 0.1, 10.0, 5.0 - abs((t * 0.1) % 10.0 - 5.0), 1.0) for t in range(0, 201)]
        stamps = [row[0] for row in body]
        left = [(t * 0.1, 12.0 if t < 100 else 30.0, 0.0, 2.0) for t in range(0, 201)]
        truth_stamps = [row[0] for row in left]
        facing = [(row[0], math.pi) for row in left]
        self.assertTrue(self.tool.looked_since_left(body, stamps, left, truth_stamps, facing,
                                                    (10.0, 0.0, 2.0), 8.0, pair))
        self.assertFalse(self.tool.looked_since_left(body, stamps, left, truth_stamps, facing,
                                                     (10.0, 0.0, 2.0), 18.0, pair))

    def test_a_trace_is_what_a_sensor_could_have_laid_from_the_body(self) -> None:
        # The body walks from y 0 to 5 and back at 1 m/s; the vehicle faces the walk from 4 m and from 8 m.
        body = [(t * 0.1, 10.0, 5.0 - abs((t * 0.1) % 10.0 - 5.0), 1.0) for t in range(0, 101)]
        stamps = [row[0] for row in body]
        for apart_m, laid in ((4.0, True), (8.0, False)):
            truth = [(t * 0.1, 10.0 + apart_m, 0.0, 2.0) for t in range(0, 101)]
            truth_stamps = [row[0] for row in truth]
            facing = [(row[0], math.pi) for row in truth]
            self.assertEqual(laid, self.tool.laid_from_the_body(body, stamps, truth, truth_stamps, facing,
                                                                (10.0, 0.0, 2.0), 8.0, self.tool.PAIR_LAYS))
            # The lidar lays a return to the end of its range.
            self.assertTrue(self.tool.laid_from_the_body(body, stamps, truth, truth_stamps, facing,
                                                         (10.0, 0.0, 2.0), 8.0, self.tool.LIDAR_LAYS))
        # A cell the body never stood on is no trace of it whatever the vehicle saw.
        truth = [(t * 0.1, 14.0, 0.0, 2.0) for t in range(0, 101)]
        self.assertFalse(self.tool.laid_from_the_body(body, stamps, truth, [row[0] for row in truth],
                                                      [(row[0], math.pi) for row in truth], (12.0, 0.0, 2.0), 8.0,
                                                      self.tool.PAIR_LAYS))

    def test_the_stop_way_is_the_reaction_and_the_braking(self) -> None:
        self.assertEqual(0.0, self.tool.stop_way_m(-1.0))
        self.assertAlmostEqual(4.0 * 0.3 + 16.0 / 8.0, self.tool.stop_way_m(4.0))

    def test_a_meeting_is_measured_at_the_closest_approach(self) -> None:
        # The vehicle flies along x at 2 m/s, 2.3 m over the floor; the body stands at x = 20 beside its line.
        truth = [(0.02 * k, 0.04 * k, 1.0, 3.3) for k in range(1000)]
        body = [(0.1 * k, 20.0, 0.0, 1.0) for k in range(200)]
        met = self.tool.meeting(truth, body)
        self.assertAlmostEqual(10.0, met["t_s"], delta=0.05)
        self.assertAlmostEqual(0.75, met["gap_m"], delta=0.01)
        self.assertAlmostEqual(2.0, met["speed_before_mps"], delta=0.05)
        self.assertGreater(met["closing_mps"], 1.5)
        self.assertLess(met["margin_m"], met["distance_m"])

    def test_the_trace_counts_cells_the_body_left_longer_ago_than_the_layer_lives(self) -> None:
        # The walk from y 0 to 5 and back at 1 m/s: at 8 s the body is at y 2; a cell at y 3 was within
        # 0.6 m of it 0.5 s ago (on the way back), the cell at y 0 last at 0.6 s, 7.4 s ago: stale.
        body = [(t * 0.1, 10.0, 5.0 - abs((t * 0.1) % 10.0 - 5.0), 1.0) for t in range(0, 101)]
        stamps = [row[0] for row in body]
        self.assertAlmostEqual(0.0, self.tool.trace_age_s(body, stamps, (10.0, 2.0), 8.0), delta=0.11)
        self.assertAlmostEqual(0.5, self.tool.trace_age_s(body, stamps, (10.0, 3.0), 8.0), delta=0.11)
        self.assertAlmostEqual(7.4, self.tool.trace_age_s(body, stamps, (10.0, 0.0), 8.0), delta=0.11)
        self.assertGreater(self.tool.trace_age_s(body, stamps, (10.0, 0.0), 8.0),
                           self.tool.LAYER_LIFE_S + self.tool.STAMP_SLACK_S)
        # The volume the walk sweeps keeps a wall the walk comes within a quarter metre of outside it,
        # and the floor's own rows under it.
        volume = self.tool.swept_volume(body)
        self.assertAlmostEqual(0.0 - 0.35, volume[1], delta=1e-9)
        self.assertAlmostEqual(5.0 + 0.35, volume[4], delta=1e-9)
        self.assertAlmostEqual(1.5, volume[2], delta=1e-9)

    def test_the_tool_is_recorded(self) -> None:
        readme = (REPOSITORY / "tools/README.md").read_text(encoding="utf-8")
        self.assertIn("| `body_encounters.py` |", readme)
        self.assertIn("| `body_contact_rig.py` |", readme)


if __name__ == "__main__":
    unittest.main()
