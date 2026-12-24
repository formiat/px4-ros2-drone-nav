#include "drone_city_nav/landing_contact.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>

namespace drone_city_nav {

constexpr Vec3 kUp{.x = 0.0, .y = 0.0, .z = 1.0};

TEST(LandingContact, ALevelFloorCarriesALanding) {
  const std::array points{
      ContactPoint{.position = {110.4390, 103.4712, -9.3143}, .normal = kUp},
      ContactPoint{.position = {110.5278, 103.2375, -9.3143}, .normal = kUp},
      ContactPoint{.position = {110.5138, 103.2322, -9.3143}, .normal = kUp},
      ContactPoint{.position = {110.4250, 103.4659, -9.3143}, .normal = kUp},
  };
  EXPECT_TRUE(contactOnFloor(points));
}

// The skid's contact of the model dropped where r5792 landed, moved a
// millimetre across the seam of the floor mesh's two triangles: five points
// held by the floor and one on the seam, with the seam's level normal.
TEST(LandingContact, TheSeamOfALevelFloorIsStillTheFloor) {
  const std::array points{
      ContactPoint{.position = {110.7741, 103.3326, -9.3145}, .normal = kUp},
      ContactPoint{.position = {110.7734, 103.3308, -9.3145}, .normal = kUp},
      ContactPoint{.position = {110.7606, 103.3259, -9.3145}, .normal = kUp},
      ContactPoint{.position = {110.6718, 103.5596, -9.3144}, .normal = kUp},
      ContactPoint{.position = {110.6858, 103.5649, -9.3144}, .normal = kUp},
      ContactPoint{.position = {110.7741, 103.3314, -9.3124},
                   .normal = {-0.950, 0.311, 0.001}},
  };
  EXPECT_TRUE(contactOnFloor(points));
}

TEST(LandingContact, AWallBesideTheSkidIsNoFloor) {
  // The skid on the floor and its side against a wall: the wall is met over
  // the skid's 15 mm.
  const std::array points{
      ContactPoint{.position = {1.0, 0.0, 0.000}, .normal = kUp},
      ContactPoint{.position = {1.25, 0.0, 0.000}, .normal = kUp},
      ContactPoint{.position = {1.0, 0.0075, 0.002}, .normal = {0.0, 1.0, 0.0}},
      ContactPoint{.position = {1.25, 0.0075, 0.015}, .normal = {0.0, 1.0, 0.0}},
  };
  EXPECT_FALSE(contactOnFloor(points));
}

TEST(LandingContact, AContactWithNoVerticalNormalIsNoFloor) {
  const std::array wall{
      ContactPoint{.position = {1.0, 0.0, 0.0}, .normal = {1.0, 0.0, 0.0}},
      ContactPoint{.position = {1.0, 0.0, 0.0}, .normal = {-0.950, 0.311, 0.001}},
  };
  EXPECT_FALSE(contactOnFloor(wall));
  // A slope of 30 degrees.
  const std::array slope{
      ContactPoint{.position = {1.0, 0.0, 0.0}, .normal = {0.5, 0.0, 0.866}},
      ContactPoint{.position = {1.2, 0.0, -0.115}, .normal = {0.5, 0.0, 0.866}},
  };
  EXPECT_FALSE(contactOnFloor(slope));
  EXPECT_FALSE(contactOnFloor({}));
}

TEST(LandingContact, ANormalOffTheVerticalWithNoPlaceIsNoFloor) {
  // A contact whose points carry no positions: as before the seam's case,
  // every normal has to be vertical.
  constexpr double kNowhere{std::numeric_limits<double>::quiet_NaN()};
  const std::array level{
      ContactPoint{.position = {kNowhere, kNowhere, kNowhere}, .normal = kUp},
  };
  EXPECT_TRUE(contactOnFloor(level));
  const std::array seam{
      ContactPoint{.position = {kNowhere, kNowhere, kNowhere}, .normal = kUp},
      ContactPoint{.position = {kNowhere, kNowhere, kNowhere},
                   .normal = {1.0, 0.0, 0.0}},
  };
  EXPECT_FALSE(contactOnFloor(seam));
}

} // namespace drone_city_nav
