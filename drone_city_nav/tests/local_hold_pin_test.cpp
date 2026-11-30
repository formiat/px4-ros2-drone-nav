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

TEST(LocalHoldPin, APinTakenInMotionGoesWithTheVehicleUntilItFirstRests) {
  LocalHoldPin pin;
  // The hold is taken at speed: the brake carries the vehicle on, and the pin
  // with it, at the height the hold was taken at.
  EXPECT_TRUE(pin.acquire(Point3{0.0, 0.0, 12.0}));
  pin.carry(Point2{9.0, 1.0});
  pin.carry(Point2{20.0, 2.0});
  ASSERT_TRUE(pin.pin().has_value());
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 20.0);
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).y, 2.0);
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).z, 12.0);

  // It rests: the pin is where the brake ended, twenty metres on, and an
  // excursion from it no longer moves it.
  pin.rest();
  pin.carry(Point2{20.4, 2.0});
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 20.0);

  // Held again after a horizon that took the vehicle nowhere: the same pin,
  // still the one it rested on.
  pin.release();
  EXPECT_FALSE(pin.acquire(Point3{20.1, 2.0, 12.0}));
  pin.carry(Point2{20.3, 2.0});
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 20.0);

  // A horizon carried the vehicle away and the hold is taken in motion again:
  // the new pin goes with the vehicle until it rests.
  pin.release();
  EXPECT_TRUE(pin.acquire(Point3{40.0, 2.0, 12.0}));
  pin.carry(Point2{43.0, 2.0});
  EXPECT_DOUBLE_EQ(pin.pin().value_or(Point3{}).x, 43.0);
}

TEST(LocalHoldPin, NothingIsCarriedBeforeAPinIsTaken) {
  LocalHoldPin pin;
  pin.carry(Point2{3.0, 4.0});
  EXPECT_FALSE(pin.pin().has_value());
}

} // namespace drone_city_nav
