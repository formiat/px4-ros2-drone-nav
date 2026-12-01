#include "drone_city_nav/local_hold_pin.hpp"

#include <gtest/gtest.h>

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
  // The hold is taken at speed; the brake carries the vehicle 20 m on.
  EXPECT_TRUE(pin.acquire(Point3{0.0, 0.0, 12.0}));
  EXPECT_FALSE(pin.rested());
  EXPECT_DOUBLE_EQ(pin.retreat(1.0).x, 0.0);

  pin.rest(Point2{20.0, 0.0});
  EXPECT_TRUE(pin.rested());
  // The retreat begins where the vehicle rests, and goes a step at a time, at
  // the height the hold was taken at.
  const Point3 at_rest = pin.retreat(0.0);
  EXPECT_DOUBLE_EQ(at_rest.x, 20.0);
  EXPECT_DOUBLE_EQ(at_rest.z, 12.0);
  EXPECT_DOUBLE_EQ(pin.retreat(0.5).x, 19.5);
  EXPECT_DOUBLE_EQ(pin.retreat(0.5).x, 19.0);
  // A later rest of the same hold does not move it.
  pin.rest(Point2{25.0, 3.0});
  EXPECT_DOUBLE_EQ(pin.retreat(0.0).x, 19.0);
  // It ends at the pin and stays there.
  EXPECT_DOUBLE_EQ(pin.retreat(30.0).x, 0.0);
  EXPECT_DOUBLE_EQ(pin.retreat(1.0).x, 0.0);
  EXPECT_DOUBLE_EQ(pin.retreat(1.0).y, 0.0);
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 0.0);
}

TEST(LocalHoldPin, AHoldTakenAnewBrakesBeforeItHolds) {
  LocalHoldPin pin;
  EXPECT_TRUE(pin.acquire(Point3{0.0, 0.0, 12.0}));
  pin.rest(Point2{0.1, 0.0});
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

TEST(LocalHoldPin, NothingRestsBeforeAPinIsTaken) {
  LocalHoldPin pin;
  pin.rest(Point2{3.0, 4.0});
  EXPECT_FALSE(pin.rested());
  EXPECT_FALSE(pin.pin().has_value());
}

} // namespace drone_city_nav
