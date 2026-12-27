#include "drone_city_nav/local_hold_pin.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace drone_city_nav {

TEST(LocalHoldPin, KeepsThePinWhileTheVehicleStillStandsOnIt) {
  LocalHoldPin pin;
  EXPECT_FALSE(pin.pin().has_value());

  EXPECT_TRUE(pin.acquire(Point3{1.0, 2.0, 3.0}));
  ASSERT_TRUE(pin.pin().has_value());
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 1.0);

  // Held again a few centimetres away, while the hold is in force: same pin.
  EXPECT_FALSE(pin.acquire(Point3{1.05, 2.0, 3.0}));
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 1.0);

  // A horizon took over and left the vehicle within the tolerance: same pin.
  pin.release();
  EXPECT_FALSE(pin.acquire(Point3{1.1, 2.1, 3.0}));
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 1.0);

  // A horizon carried the vehicle away: a new pin where it stands now.
  pin.release();
  EXPECT_TRUE(pin.acquire(Point3{4.0, 2.0, 3.0}));
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 4.0);

  pin.reset();
  EXPECT_FALSE(pin.pin().has_value());
}

TEST(LocalHoldPin, TheHoldDrawsTheVehicleBackFromItsRestToWhereItBegan) {
  LocalHoldPin pin;
  // The hold is taken at speed and in a descent; the brake carries the vehicle
  // 20 m on and 2 m down.
  EXPECT_TRUE(pin.acquire(Point3{0.0, 0.0, 12.0}));
  EXPECT_FALSE(pin.rested());
  EXPECT_DOUBLE_EQ(pin.retreat(1.0).x, 0.0);

  pin.rest(Point3{20.0, 0.0, 10.0});
  EXPECT_TRUE(pin.rested());
  // The retreat begins where the vehicle rests, height and all, and goes a
  // step at a time along the straight way back.
  const Point3 at_rest = pin.retreat(0.0);
  EXPECT_DOUBLE_EQ(at_rest.x, 20.0);
  EXPECT_DOUBLE_EQ(at_rest.z, 10.0);
  const double way_m = std::hypot(20.0, 2.0);
  const Point3 first = pin.retreat(0.5);
  EXPECT_NEAR(first.x, 20.0 - 0.5 * 20.0 / way_m, 1.0e-12);
  EXPECT_NEAR(first.z, 10.0 + 0.5 * 2.0 / way_m, 1.0e-12);
  const Point3 second = pin.retreat(0.5);
  EXPECT_NEAR(second.x, 20.0 - 1.0 * 20.0 / way_m, 1.0e-12);
  // A later rest of the same hold does not move it.
  pin.rest(Point3{25.0, 3.0, 9.0});
  EXPECT_NEAR(pin.retreat(0.0).x, second.x, 1.0e-12);
  // It ends at the pin and stays there.
  EXPECT_DOUBLE_EQ(pin.retreat(30.0).x, 0.0);
  const Point3 there = pin.retreat(1.0);
  EXPECT_DOUBLE_EQ(there.x, 0.0);
  EXPECT_DOUBLE_EQ(there.y, 0.0);
  EXPECT_DOUBLE_EQ(there.z, 12.0);
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 0.0);
}

TEST(LocalHoldPin, AHoldTakenAnewBrakesBeforeItHolds) {
  LocalHoldPin pin;
  EXPECT_TRUE(pin.acquire(Point3{0.0, 0.0, 12.0}));
  pin.rest(Point3{0.1, 0.0, 12.0});
  EXPECT_TRUE(pin.rested());
  // Held again while the hold is in force: still at rest.
  EXPECT_FALSE(pin.acquire(Point3{0.1, 0.0, 12.0}));
  EXPECT_TRUE(pin.rested());
  // A horizon took over and left the vehicle on the pin, perhaps moving: the
  // pin is kept, and the hold begins with its brake.
  pin.release();
  EXPECT_FALSE(pin.acquire(Point3{0.1, 0.0, 12.0}));
  EXPECT_FALSE(pin.rested());
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 0.0);
}

TEST(LocalHoldPin, TheHoldsPlacesGoWithAJumpOfTheAutopilotsFrame) {
  // A hold at rest 2 m past its pin, at 10 m. The autopilot's estimate jumps
  // 5.6 m down and 1 m along x under a vehicle that did not move: the place
  // the hold stands at and the pin it goes back to are both 5.6 m lower in
  // the new frame, and the way back between them is what it was (r4730: the
  // place left at its old height was 5.7 m under the vehicle).
  LocalHoldPin pin;
  ASSERT_TRUE(pin.acquire(Point3{0.0, 0.0, 10.0}));
  pin.rest(Point3{2.0, 0.0, 10.0});
  pin.shift(Vec3{1.0, 0.0, -5.6});
  ASSERT_TRUE(pin.pin().has_value());
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 1.0);
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).z, 4.4);
  const Point3 place = pin.retreat(0.5);
  EXPECT_DOUBLE_EQ(place.x, 2.5);
  EXPECT_DOUBLE_EQ(place.z, 4.4);
  // A pin with no rest yet moves alone, and nothing is made of no pin.
  LocalHoldPin braking;
  braking.shift(Vec3{1.0, 1.0, 1.0});
  EXPECT_FALSE(braking.pin().has_value());
  ASSERT_TRUE(braking.acquire(Point3{0.0, 0.0, 10.0}));
  braking.shift(Vec3{0.0, 3.0, 0.0});
  EXPECT_DOUBLE_EQ(braking.pin().value_or(Point3{}).y, 3.0);
  EXPECT_FALSE(braking.rested());
}

TEST(LocalHoldPin, NothingRestsBeforeAPinIsTaken) {
  LocalHoldPin pin;
  pin.rest(Point3{3.0, 4.0, 5.0});
  EXPECT_FALSE(pin.rested());
  EXPECT_FALSE(pin.pin().has_value());
}

TEST(RestAnchor, ARunOfRestCommandsKeepsItsFirstPlace) {
  RestAnchor anchor;
  // Commands of rest that follow a rising vehicle, five centimetres each:
  // the place stays the first one, whatever the sum of the steps comes to
  // while each command is still within the stationary tolerance of it.
  const Point3 first = anchor.keep(Point3{1.0, 2.0, 5.54});
  EXPECT_DOUBLE_EQ(first.z, 5.54);
  EXPECT_DOUBLE_EQ(anchor.keep(Point3{1.0, 2.0, 5.59}).z, 5.54);
  EXPECT_DOUBLE_EQ(anchor.keep(Point3{1.0, 2.0, 5.69}).z, 5.54);
  EXPECT_DOUBLE_EQ(anchor.keep(Point3{1.0, 2.0, 5.78}).z, 5.54);
  // A command farther off than the tolerance is a new place.
  EXPECT_DOUBLE_EQ(anchor.keep(Point3{1.0, 2.0, 5.90}).z, 5.90);
  EXPECT_DOUBLE_EQ(anchor.keep(Point3{1.1, 2.0, 5.95}).x, 1.0);
  // A command of motion ends the run: the next rest begins where it is sent.
  anchor.release();
  const Point3 after = anchor.keep(Point3{1.2, 2.0, 5.95});
  EXPECT_DOUBLE_EQ(after.x, 1.2);
  EXPECT_DOUBLE_EQ(after.z, 5.95);
}

TEST(RestingEstimate, AnEstimateThatStandsIsNeverMoving) {
  RestingEstimate estimate;
  // A sound start: 0.00 to 0.02 m/s on the pad, and the tolerance itself.
  EXPECT_FALSE(estimate.moving(0, 0.0));
  EXPECT_FALSE(estimate.moving(20'000'000, 0.02));
  EXPECT_FALSE(estimate.moving(40'000'000, kStationaryExecutionHoldSpeedToleranceMps));
}

TEST(RestingEstimate, AnEstimateThatMovedHasToStandForASecond) {
  RestingEstimate estimate;
  // The estimate leaves the pad at 0.5 to 0.8 m/s with the vehicle standing.
  EXPECT_TRUE(estimate.moving(1'000'000'000, 0.5));
  EXPECT_TRUE(estimate.moving(1'020'000'000, 0.8));
  // A speed that crosses nought on its way back is not an estimate at rest.
  EXPECT_TRUE(estimate.moving(1'500'000'000, 0.0));
  EXPECT_TRUE(estimate.moving(2'019'000'000, 0.1));
  EXPECT_FALSE(estimate.moving(2'020'000'000, 0.1));
  // It moves again: the second starts anew.
  EXPECT_TRUE(estimate.moving(2'040'000'000, 0.3));
  EXPECT_TRUE(estimate.moving(3'000'000'000, 0.0));
  EXPECT_FALSE(estimate.moving(3'040'000'000, 0.0));
}

} // namespace drone_city_nav
