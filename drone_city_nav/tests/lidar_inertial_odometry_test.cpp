#include "drone_city_nav/lidar_inertial_odometry.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <numbers>
#include <vector>

namespace drone_city_nav {
namespace {

// A room in NED: walls at x and y of +-10 m, the floor at z = 0 and the
// ceiling at z = -6, sampled every quarter metre.
[[nodiscard]] std::vector<Eigen::Vector3d> roomPoints() {
  std::vector<Eigen::Vector3d> points;
  for (int i = -40; i <= 40; ++i) {
    const double a = 0.25 * i;
    for (int j = -24; j <= 0; ++j) {
      const double b = 0.25 * j;
      points.emplace_back(10.0, a, b);
      points.emplace_back(-10.0, a, b);
      points.emplace_back(a, 10.0, b);
      points.emplace_back(a, -10.0, b);
    }
    for (int k = -40; k <= 40; ++k) {
      const double c = 0.25 * k;
      points.emplace_back(a, c, 0.0);
      points.emplace_back(a, c, -6.0);
    }
  }
  return points;
}

// The room as the lidar sees it from a pose: every point in the body frame.
[[nodiscard]] std::vector<Eigen::Vector3d>
scanFrom(const std::vector<Eigen::Vector3d>& room, const Eigen::Vector3d& position,
         const Eigen::Quaterniond& body_to_ned) {
  std::vector<Eigen::Vector3d> scan;
  scan.reserve(room.size());
  const Eigen::Quaterniond ned_to_body = body_to_ned.conjugate();
  for (const Eigen::Vector3d& point : room) {
    scan.push_back(ned_to_body * (point - position));
  }
  return scan;
}

constexpr std::int64_t kSecond{1'000'000'000LL};

// The tests' IMU runs at 100 Hz, so half a second of rest is fifty samples
// here; the vehicle's bridge brings 250 Hz, the default's hundred and
// twenty-five.
// The tests' accelerometer reads gravity and the motion's acceleration and
// no drag of the rotors, so the drag is fused only where a test gives it.
LidarInertialOdometryConfig testConfig() {
  LidarInertialOdometryConfig config;
  config.minimum_rest_samples = 50U;
  config.rotor_drag_1ps = 0.0;
  return config;
}

// At rest the accelerometer reads minus gravity in the body frame.
[[nodiscard]] LidarInertialImuSample
restSample(const std::int64_t stamp_ns, const Eigen::Quaterniond& body_to_ned,
           const Eigen::Vector3d& gyro = Eigen::Vector3d::Zero()) {
  return LidarInertialImuSample{.stamp_ns = stamp_ns,
                                .gyro_radps = gyro,
                                .accelerometer_mps2 =
                                    body_to_ned.conjugate() *
                                    Eigen::Vector3d{0.0, 0.0, -9.80665}};
}

// The level and the gyroscope bias are read from the rest before the first
// scan: a scan that comes with fewer than minimum_rest_samples behind it is
// let go, and the one that comes once they are there registers.
TEST(LidarInertialOdometryTest, TheFirstScanWaitsForARestToLevelBy) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometry odometry{testConfig()};
  const Eigen::Vector3d start{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 10; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  EXPECT_FALSE(odometry.addScan(kSecond / 10, scanFrom(room, start, level)).healthy);
  for (int i = 11; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  EXPECT_TRUE(odometry.addScan(kSecond / 2, scanFrom(room, start, level)).healthy);
}

// The barometer's datum is the rest's: the heights observed while the pose
// stays where the first found it set it, and a height observed in flight is
// read as its change since then. The pose stays here, so the datum is still
// open and the later heights also enter it, at ten against fifty.
TEST(LidarInertialOdometryTest, TheHeightDatumIsTheRests) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometryConfig config = testConfig();
  config.height_prior_share = 1.0;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d start{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeHeight(i * kSecond / 100, 100.0);
  }
  // The first scan at the rest's height, the second with the barometer 0.3 m
  // higher while the scans still show the same room from the same place: the
  // prior pulls z up (NED: down is positive, so z falls), part of the way,
  // within what the estimator's own innovation gate lets a scan move at rest.
  const LidarInertialEstimate first =
      odometry.addScan(kSecond / 2, scanFrom(room, start, level));
  ASSERT_TRUE(first.healthy);
  for (int i = 51; i <= 60; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeHeight(i * kSecond / 100, 100.3);
  }
  const LidarInertialEstimate second =
      odometry.addScan(6 * kSecond / 10, scanFrom(room, start, level));
  ASSERT_TRUE(second.healthy);
  EXPECT_LT(second.position_ned_m.z(), first.position_ned_m.z() - 0.02);
  EXPECT_GT(second.position_ned_m.z(), first.position_ned_m.z() - 0.3);
}

// Specification K133: the magnetometer's field is the outside heading of the
// registration. Its direction at rest, read once a scan has registered, is
// the datum; a field that then stands turned says the pose's heading is off
// by that turn, and the pose turns back by the prior's share of it; a field
// turned farther than a disturbed one's bound is left out; without a field
// nothing is taken.
TEST(LidarInertialOdometryTest,
     TheFieldHoldsTheHeadingAtItsShareAndADisturbedFieldIsLeftOut) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometryConfig config = testConfig();
  config.heading_prior_share = 1.0;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d start{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  const auto heading = [](const LidarInertialEstimate& estimate) {
    const Eigen::Matrix3d turned = estimate.body_to_ned.toRotationMatrix();
    return std::atan2(turned(1, 0), turned(0, 0));
  };
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  const LidarInertialEstimate first =
      odometry.addScan(kSecond / 2, scanFrom(room, start, level));
  ASSERT_TRUE(first.healthy);
  EXPECT_FALSE(first.heading_held);
  // The rest after the first scan: the field's direction there is the datum.
  const Eigen::Vector3d field{0.4, 0.1, 0.9};
  for (int i = 51; i <= 90; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeMagneticField(i * kSecond / 100, field);
  }
  const LidarInertialEstimate held =
      odometry.addScan(9 * kSecond / 10, scanFrom(room, start, level));
  ASSERT_TRUE(held.healthy);
  EXPECT_TRUE(held.heading_held);
  EXPECT_LT(std::abs(heading(held)), 1.0e-3);
  // The field turned five degrees from the frame's x toward its y, as it
  // reads through an attitude whose heading is five degrees too far: the
  // pose turns back, by less than the whole (the points hold it to the map,
  // and the datum, still open at rest, has taken the turned readings too).
  const double five_degrees = 5.0 * std::numbers::pi / 180.0;
  const Eigen::Vector3d turned =
      Eigen::AngleAxisd{five_degrees, Eigen::Vector3d::UnitZ()} * field;
  for (int i = 91; i <= 100; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeMagneticField(i * kSecond / 100, turned);
  }
  const LidarInertialEstimate back =
      odometry.addScan(kSecond, scanFrom(room, start, level));
  ASSERT_TRUE(back.healthy);
  EXPECT_TRUE(back.heading_held);
  EXPECT_LT(heading(back), -0.2 * five_degrees);
  EXPECT_GT(heading(back), -five_degrees);
  // A field forty degrees off its rest's is a disturbed one: not taken.
  for (int i = 101; i <= 110; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeMagneticField(
        i * kSecond / 100,
        Eigen::AngleAxisd{8.0 * five_degrees, Eigen::Vector3d::UnitZ()} * field);
  }
  EXPECT_FALSE(
      odometry.addScan(11 * kSecond / 10, scanFrom(room, start, level)).heading_held);
  // And one older than its age at the scan is none.
  for (int i = 111; i <= 130; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  EXPECT_FALSE(
      odometry.addScan(13 * kSecond / 10, scanFrom(room, start, level)).heading_held);
}

// A barometer that begins after the first scan (a record begun with the bag)
// takes its datum from its own heights and the pose then, from half a second
// of them on, and anchors from there.
TEST(LidarInertialOdometryTest, TheHeightDatumSettlesWhenTheBarometerBeginsLate) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometryConfig config = testConfig();
  config.height_prior_share = 1.0;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d start{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  const LidarInertialEstimate first =
      odometry.addScan(kSecond / 2, scanFrom(room, start, level));
  ASSERT_TRUE(first.healthy);
  for (int i = 51; i <= 80; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeHeight(i * kSecond / 100, 100.0);
  }
  const LidarInertialEstimate settled =
      odometry.addScan(8 * kSecond / 10, scanFrom(room, start, level));
  ASSERT_TRUE(settled.healthy);
  EXPECT_NEAR(settled.position_ned_m.z(), first.position_ned_m.z(), 0.02);
  for (int i = 81; i <= 90; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeHeight(i * kSecond / 100, 100.3);
  }
  const LidarInertialEstimate raised =
      odometry.addScan(9 * kSecond / 10, scanFrom(room, start, level));
  ASSERT_TRUE(raised.healthy);
  EXPECT_LT(raised.position_ned_m.z(), first.position_ned_m.z() - 0.02);
}

TEST(LidarInertialOdometryTest, TracksAStraightFlightThroughARoom) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometry odometry{testConfig()};
  const Eigen::Vector3d start{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  // Constant 1 m/s along x: the IMU sees only gravity, the scans see the walls
  // move; the estimate has to follow the scans.
  LidarInertialEstimate estimate;
  const std::int64_t first_scan = kSecond / 2;
  for (int k = 0; k <= 30; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    const double seconds = 1.0e-9 * static_cast<double>(stamp - first_scan);
    const Eigen::Vector3d truth = start + Eigen::Vector3d{seconds, 0.0, 0.0};
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        odometry.addImu(restSample(stamp - kSecond / 10 + i * kSecond / 100, level));
      }
    }
    estimate = odometry.addScan(stamp, scanFrom(room, truth, level));
    ASSERT_TRUE(estimate.healthy)
        << "scan " << k << " matched " << estimate.matched_fraction << " residual "
        << estimate.residual_rms_m;
    EXPECT_LT((estimate.position_ned_m - truth).norm(), 0.15)
        << "scan " << k << " at " << estimate.position_ned_m.transpose();
  }
  // The vehicle here reaches 1 m/s in no time while the IMU reports no
  // acceleration, a step the Kalman prior rightly doubts; the scans pull
  // the estimate to within the tracking bound above all the same.
  EXPECT_LT((estimate.position_ned_m - (start + Eigen::Vector3d{3.0, 0.0, 0.0})).norm(),
            0.15);
  EXPECT_NEAR(estimate.velocity_ned_mps.x(), 1.0, 0.2);
  EXPECT_GT(estimate.keyframes, 3U);
  EXPECT_GT(estimate.information_per_point,
            LidarInertialOdometryConfig{}.minimum_information_per_point);
}

// An accelerometer that reads a constant too much: the scans take the
// velocity it adds back every interval, and a share of that goes to the
// bias the propagation then takes off (r3914: 4.5 m of slip along a straight
// tunnel in 9.3 s with nothing estimating it).
TEST(LidarInertialOdometryTest, TheScansTeachTheAccelerometersBias) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometry odometry{testConfig()};
  const Eigen::Vector3d position{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  const Eigen::Vector3d bias{0.08, -0.05, 0.0};
  const auto biased = [&level, &bias](const std::int64_t stamp_ns) {
    LidarInertialImuSample sample = restSample(stamp_ns, level);
    sample.accelerometer_mps2 += bias;
    return sample;
  };
  // The rest is read before the bias is there: a bias the rest already
  // carries goes into the level the rest gives, and shows once the body turns.
  odometry.initialize(0, position, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  LidarInertialEstimate estimate;
  const std::int64_t first_scan = kSecond / 2;
  for (int k = 0; k <= 400; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        odometry.addImu(biased(stamp - kSecond / 10 + i * kSecond / 100));
      }
    }
    estimate = odometry.addScan(stamp, scanFrom(room, position, level));
    ASSERT_TRUE(estimate.healthy) << "scan " << k;
  }
  // Forty seconds, two of the gain's time constants at ten scans a second.
  EXPECT_NEAR(estimate.accelerometer_bias_mps2.x(), bias.x(), 0.02);
  EXPECT_NEAR(estimate.accelerometer_bias_mps2.y(), bias.y(), 0.02);
  EXPECT_LT(estimate.velocity_ned_mps.norm(), 0.02);
}

// What the bias is learned for: a corridor closed at one end is observed
// along its axis while the end is in the scan's range, and the vehicle that
// hovers there learns the bias; flown on, the end leaves the range and the
// axis rides the IMU for ten seconds. With the bias taken off the slip stays
// under a metre; the propagation with it carries 0.08 m/s^2 for ten seconds,
// four metres.
TEST(LidarInertialOdometryTest, AnUnobservedAxisRidesTheBiasTheScansTaught) {
  std::vector<Eigen::Vector3d> corridor;
  for (int k = -16; k <= 0; ++k) {
    const double z = 0.25 * k;
    for (int i = -160; i <= 160; ++i) {
      corridor.emplace_back(0.25 * i, 3.0, z);
      corridor.emplace_back(0.25 * i, -3.0, z);
    }
    for (int j = -12; j <= 12; ++j) {
      corridor.emplace_back(-40.0, 0.25 * j, z);
    }
  }
  for (int i = -160; i <= 160; ++i) {
    for (int j = -12; j <= 12; ++j) {
      corridor.emplace_back(0.25 * i, 0.25 * j, 0.0);
      corridor.emplace_back(0.25 * i, 0.25 * j, -4.0);
    }
  }
  LidarInertialOdometryConfig config = testConfig();
  config.maximum_degenerate_dead_reckoning_s = 15.0;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d start{-30.0, 0.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  const Eigen::Vector3d bias{0.08, 0.0, 0.0};
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 100; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  // Forty seconds of hover with the end ten metres behind, two seconds of
  // 1.5 m/s^2, then 3 m/s: the end leaves the 30 m of the scan at x = -10.
  constexpr int kHoverScans{400};
  constexpr double kSpeed{3.0};
  const std::int64_t first_scan = kSecond;
  LidarInertialEstimate estimate;
  Eigen::Vector3d truth = start;
  std::size_t degenerate_scans = 0U;
  for (int k = 0; k <= kHoverScans + 177; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    const auto flown_s = [&first_scan](const std::int64_t at_ns) {
      return 1.0e-9 * static_cast<double>(at_ns - first_scan) - 0.1 * kHoverScans;
    };
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        const std::int64_t imu_stamp = stamp - kSecond / 10 + i * kSecond / 100;
        LidarInertialImuSample sample = restSample(imu_stamp, level);
        sample.accelerometer_mps2 += bias;
        const double seconds = flown_s(imu_stamp);
        sample.accelerometer_mps2.x() +=
            seconds > 0.0 && seconds <= 2.0 ? kSpeed / 2.0 : 0.0;
        odometry.addImu(sample);
      }
    }
    const double seconds = std::max(0.0, flown_s(stamp));
    const double along =
        seconds < 2.0 ? 0.25 * kSpeed * seconds * seconds : kSpeed * (seconds - 1.0);
    truth = start + Eigen::Vector3d{along, 0.0, 0.0};
    std::vector<Eigen::Vector3d> scan;
    for (const Eigen::Vector3d& point : corridor) {
      if ((point - truth).norm() <= 30.0) {
        scan.emplace_back(point - truth);
      }
    }
    estimate = odometry.addScan(stamp, scan);
    ASSERT_TRUE(estimate.healthy) << "scan " << k;
    degenerate_scans += estimate.degenerate_axes > 0U ? 1U : 0U;
  }
  EXPECT_GE(degenerate_scans, 100U);
  EXPECT_NEAR(estimate.accelerometer_bias_mps2.x(), bias.x(), 0.02);
  EXPECT_LT((estimate.position_ned_m - truth).norm(), 1.0);
}

// A stand on an axis nothing observes: the vehicle hovers in a corridor
// whose closed end is in its scans, then the end is out of them (as from
// farther down a tunnel) and the accelerometer's offset has walked 0.015
// m/s^2. On the IMU alone that offset is a velocity of 0.45 m/s and 6.7 m in
// thirty seconds, and no estimate after ten (the corridor tests above). The
// rotors' drag reads no motion in a body that stands, holds the velocity to
// the offset's error over the drag (0.2 m/s) and the estimate stays healthy.
// The corridor of the stands below: 80 m along x, 6 m wide and 4 m high, and
// its closed end at x = -10, which a scan holds or not.
struct Corridor {
  std::vector<Eigen::Vector3d> walls;
  std::vector<Eigen::Vector3d> end;
};

[[nodiscard]] Corridor standCorridor() {
  Corridor corridor;
  for (int k = -16; k <= 0; ++k) {
    const double z = 0.25 * k;
    for (int i = -160; i <= 160; ++i) {
      corridor.walls.emplace_back(0.25 * i, 3.0, z);
      corridor.walls.emplace_back(0.25 * i, -3.0, z);
    }
    for (int j = -12; j <= 12; ++j) {
      corridor.end.emplace_back(-10.0, 0.25 * j, z);
    }
  }
  for (int i = -160; i <= 160; ++i) {
    for (int j = -12; j <= 12; ++j) {
      corridor.walls.emplace_back(0.25 * i, 0.25 * j, 0.0);
      corridor.walls.emplace_back(0.25 * i, 0.25 * j, -4.0);
    }
  }
  return corridor;
}

const Eigen::Vector3d kStandPosition{0.0, 0.0, -2.0};
constexpr int kEndInSightScans{400};
constexpr int kEndOutOfSightScans{300};

// A stand in that corridor: 40 s of scans with the end in them, then 30 s
// without it, the accelerometer's reading along the corridor stepping 0.015
// m/s^2 as the end leaves. `feed`, when given, is called before every scan
// with the scan's stamp and whether the end is in it.
struct Stand {
  LidarInertialEstimate last;
  // The estimate at the last scan with the end in it, and at the first scan
  // that took an outside velocity.
  LidarInertialEstimate at_the_ends_loss;
  LidarInertialEstimate first_fused;
  std::size_t degenerate_scans{0U};
  std::size_t fused_scans{0U};
  bool healthy_throughout{true};
};

[[nodiscard]] Stand standOnAnUnobservedAxis(
    const LidarInertialOdometryConfig& config,
    const std::function<void(LidarInertialOdometry&, std::int64_t, bool)>& feed) {
  const Corridor corridor = standCorridor();
  LidarInertialOdometry odometry{config};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, kStandPosition, 0.0);
  for (int i = 1; i <= 100; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  const std::int64_t first_scan = kSecond;
  Stand stand;
  for (int k = 0; k <= kEndInSightScans + kEndOutOfSightScans; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    const bool observed = k <= kEndInSightScans;
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        LidarInertialImuSample sample =
            restSample(stamp - kSecond / 10 + i * kSecond / 100, level);
        sample.accelerometer_mps2.x() += observed ? 0.05 : 0.065;
        odometry.addImu(sample);
      }
    }
    std::vector<Eigen::Vector3d> scan;
    for (const Eigen::Vector3d& point : corridor.walls) {
      if ((point - kStandPosition).norm() <= 30.0) {
        scan.emplace_back(point - kStandPosition);
      }
    }
    if (observed) {
      for (const Eigen::Vector3d& point : corridor.end) {
        scan.emplace_back(point - kStandPosition);
      }
    }
    if (feed) {
      feed(odometry, stamp, observed);
    }
    stand.last = odometry.addScan(stamp, scan);
    stand.healthy_throughout = stand.healthy_throughout && stand.last.healthy;
    stand.degenerate_scans += stand.last.degenerate_axes > 0U ? 1U : 0U;
    if (stand.last.axis_velocity_fused && stand.fused_scans == 0U) {
      stand.first_fused = stand.last;
    }
    stand.fused_scans += stand.last.axis_velocity_fused ? 1U : 0U;
    if (k == kEndInSightScans) {
      stand.at_the_ends_loss = stand.last;
    }
  }
  return stand;
}

TEST(LidarInertialOdometryTest, AStandOnAnUnobservedAxisRidesTheRotorsDrag) {
  LidarInertialOdometryConfig config = testConfig();
  config.rotor_drag_1ps = LidarInertialOdometryConfig{}.rotor_drag_1ps;
  const Stand stand = standOnAnUnobservedAxis(config, {});
  EXPECT_TRUE(stand.healthy_throughout);
  EXPECT_GE(stand.degenerate_scans, 290U);
  EXPECT_EQ(stand.fused_scans, 0U);
  EXPECT_LT(stand.last.velocity_ned_mps.norm(), 0.3);
  EXPECT_LT((stand.last.position_ned_m - kStandPosition).norm(), 7.0);
}

// A source that observes the axis (specification K129): the stand with no
// drag read, the body's velocity given at every scan. The axis is held by
// it where the IMU alone ends the health after ten seconds.
TEST(LidarInertialOdometryTest, ADegenerateAxisTakesTheOutsideVelocityAlongItself) {
  const LidarInertialOdometryConfig config = testConfig();
  const Stand alone = standOnAnUnobservedAxis(config, {});
  EXPECT_FALSE(alone.healthy_throughout);
  const Stand held = standOnAnUnobservedAxis(
      config, [](LidarInertialOdometry& odometry, const std::int64_t stamp, bool) {
        odometry.observeBodyVelocity(stamp, Eigen::Vector3d::Zero());
      });
  EXPECT_TRUE(held.healthy_throughout);
  EXPECT_GE(held.degenerate_scans, 290U);
  EXPECT_EQ(held.fused_scans, held.degenerate_scans);
  EXPECT_LT(held.last.velocity_ned_mps.norm(), 0.05);
  EXPECT_LT((held.last.position_ned_m - kStandPosition).norm(), 0.5);
}

// Where the scans observe every axis the outside velocity is not read: two
// metres a second of it, given while the end is in the scans, change nothing.
TEST(LidarInertialOdometryTest, AnObservedAxisTakesNoOutsideVelocity) {
  const LidarInertialOdometryConfig config = testConfig();
  const Stand without = standOnAnUnobservedAxis(config, {});
  const Stand with = standOnAnUnobservedAxis(config, [](LidarInertialOdometry& odometry,
                                                        const std::int64_t stamp,
                                                        const bool observed) {
    if (observed) {
      odometry.observeBodyVelocity(stamp, Eigen::Vector3d{2.0, 0.0, 0.0});
    }
  });
  EXPECT_FALSE(with.at_the_ends_loss.axis_velocity_fused);
  EXPECT_EQ(
      (with.at_the_ends_loss.position_ned_m - without.at_the_ends_loss.position_ned_m)
          .norm(),
      0.0);
  EXPECT_EQ((with.at_the_ends_loss.velocity_ned_mps -
             without.at_the_ends_loss.velocity_ned_mps)
                .norm(),
            0.0);
}

// A reading older than the age is none: the axis rides as it does today.
TEST(LidarInertialOdometryTest, AnOutsideVelocityTooOldIsNone) {
  const LidarInertialOdometryConfig config = testConfig();
  const Stand without = standOnAnUnobservedAxis(config, {});
  const Stand old = standOnAnUnobservedAxis(
      config, [](LidarInertialOdometry& odometry, const std::int64_t stamp, bool) {
        odometry.observeBodyVelocity(stamp - kSecond, Eigen::Vector3d{2.0, 0.0, 0.0});
      });
  EXPECT_EQ(old.fused_scans, 0U);
  EXPECT_EQ(old.healthy_throughout, without.healthy_throughout);
  EXPECT_EQ((old.last.position_ned_m - without.last.position_ned_m).norm(), 0.0);
}

// The reading is weighed by its deviation: a metre a second along the axis
// moves the velocity the more the less the source is said to scatter.
TEST(LidarInertialOdometryTest, TheOutsideVelocityIsWeighedByItsDeviation) {
  const auto first = [](const double deviation_mps) {
    LidarInertialOdometryConfig config = testConfig();
    config.axis_velocity_deviation_mps = deviation_mps;
    const Stand stand = standOnAnUnobservedAxis(
        config, [](LidarInertialOdometry& odometry, const std::int64_t stamp,
                   const bool observed) {
          if (!observed) {
            odometry.observeBodyVelocity(stamp, Eigen::Vector3d{1.0, 0.0, 0.0});
          }
        });
    EXPECT_GT(stand.fused_scans, 0U);
    return stand.first_fused.velocity_ned_mps.x();
  };
  const double sure = first(0.2);
  const double unsure = first(2.0);
  EXPECT_GT(unsure, 0.0);
  EXPECT_GT(sure, unsure);
  EXPECT_LT(sure, 1.0);
}

// The corridor of the stand above, 80 m of it, climbing along x at `slope`
// (NED: z falls as x grows), and its closed end at x = -10.
struct Tunnel {
  std::vector<Eigen::Vector3d> corridor;
  std::vector<Eigen::Vector3d> end;
};

[[nodiscard]] Tunnel tunnelPoints(const double slope) {
  Tunnel tunnel;
  for (int k = -16; k <= 0; ++k) {
    const double z = 0.25 * k;
    for (int i = -160; i <= 160; ++i) {
      tunnel.corridor.emplace_back(0.25 * i, 3.0, z - slope * 0.25 * i);
      tunnel.corridor.emplace_back(0.25 * i, -3.0, z - slope * 0.25 * i);
    }
    for (int j = -12; j <= 12; ++j) {
      tunnel.end.emplace_back(-10.0, 0.25 * j, z + slope * 10.0);
    }
  }
  for (int i = -160; i <= 160; ++i) {
    for (int j = -12; j <= 12; ++j) {
      tunnel.corridor.emplace_back(0.25 * i, 0.25 * j, -slope * 0.25 * i);
      tunnel.corridor.emplace_back(0.25 * i, 0.25 * j, -4.0 - slope * 0.25 * i);
    }
  }
  return tunnel;
}

// Forty seconds of a stand in the tunnel with its end in the scans, then
// thirty with the end out of them: the estimate after the last scan, every
// scan healthy. The accelerometer reads `offset_mps2` more along x over the
// second stretch, the outside level is `level_error_rad` off about
// `level_error_about` there, and the barometer reads the stand's height
// throughout.
[[nodiscard]] LidarInertialEstimate
standInTunnel(const Tunnel& tunnel, const double offset_mps2,
              const double level_error_rad,
              const Eigen::Vector3d& level_error_about = Eigen::Vector3d::UnitY()) {
  LidarInertialOdometryConfig config = testConfig();
  config.rotor_drag_1ps = LidarInertialOdometryConfig{}.rotor_drag_1ps;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d position{0.0, 0.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  const Eigen::Quaterniond tilted{
      Eigen::AngleAxisd{level_error_rad, level_error_about}};
  odometry.initialize(0, position, 0.0);
  for (int i = 1; i <= 100; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
    odometry.observeHeight(i * kSecond / 100, 100.0);
  }
  constexpr int kObservedScans{400};
  constexpr int kStandScans{300};
  LidarInertialEstimate estimate;
  for (int k = 0; k <= kObservedScans + kStandScans; ++k) {
    const std::int64_t stamp = kSecond + k * kSecond / 10;
    const bool observed = k <= kObservedScans;
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        const std::int64_t imu_stamp = stamp - kSecond / 10 + i * kSecond / 100;
        LidarInertialImuSample sample = restSample(imu_stamp, level);
        sample.accelerometer_mps2.x() += observed ? 0.05 : 0.05 + offset_mps2;
        odometry.addImu(sample);
        odometry.observeAttitude(imu_stamp, observed ? level : tilted);
        odometry.observeHeight(imu_stamp, 100.0);
      }
    }
    std::vector<Eigen::Vector3d> scan;
    for (const Eigen::Vector3d& point : tunnel.corridor) {
      if ((point - position).norm() <= 30.0) {
        scan.emplace_back(point - position);
      }
    }
    if (observed) {
      for (const Eigen::Vector3d& point : tunnel.end) {
        scan.emplace_back(point - position);
      }
    }
    estimate = odometry.addScan(stamp, scan);
    EXPECT_TRUE(estimate.healthy) << "scan " << k;
    EXPECT_EQ(estimate.degenerate_axes > 0U, !observed) << "scan " << k;
  }
  estimate.position_ned_m -= position;
  return estimate;
}

// The autopilot's level rests on the velocity this estimate gives it, so
// along an axis the scans do not observe it follows the estimate's own
// error (r5112: 2.4 degrees off along a tunnel, the estimate 5 m/s slow and
// 84 m behind in 18 s). Taken as the outside level there, two degrees of it
// left this stand's estimate at 1.0 m/s after thirty seconds, 4 m from
// where the same stand ends without them. A carried axis takes no outside
// level across itself, and the scans hold that level against the map. About
// itself it takes the outside level as any scan does: there the autopilot's
// level rests on the velocity the scans observe, and a tunnel says little
// (r5191: the estimate's level 0.9 to 2.2 degrees off about a tunnel's axis
// within eight seconds, the autopilot's within 0.16 degrees of the truth).
TEST(LidarInertialOdometryTest, ACarriedAxisTakesTheOutsideLevelAboutItselfAlone) {
  const Tunnel tunnel = tunnelPoints(0.0);
  const double two_degrees = 2.0 * std::numbers::pi / 180.0;
  const auto level_of = [](const LidarInertialEstimate& estimate) {
    // The body's down axis in the map: its y is the turn about x, its x the
    // turn about y.
    return Eigen::Vector3d{estimate.body_to_ned * Eigen::Vector3d::UnitZ()};
  };
  const LidarInertialEstimate plain = standInTunnel(tunnel, 0.0, 0.0);
  const LidarInertialEstimate across = standInTunnel(tunnel, 0.0, two_degrees);
  EXPECT_LT(across.velocity_ned_mps.norm(), 0.1);
  EXPECT_LT((across.position_ned_m - plain.position_ned_m).norm(), 0.3);
  EXPECT_LT(std::abs(level_of(across).x()), 0.1 * two_degrees);
  const LidarInertialEstimate about =
      standInTunnel(tunnel, 0.0, two_degrees, Eigen::Vector3d::UnitX());
  EXPECT_GT(std::abs(level_of(about).y()), 0.5 * two_degrees);
}

// A sloped tunnel leaves its axis to the IMU as a level one does, and the
// barometer observes it: a metre along a slope of one in eight is 0.125 m
// of height. The accelerometer's offset that walked 0.015 m/s^2 takes the
// stand's estimate 5.3 m along a level tunnel in thirty seconds; on the
// slope the height that did not change holds the place (0.3 m).
TEST(LidarInertialOdometryTest, ACarriedAxisThatClimbsTakesTheBarometersHeight) {
  const LidarInertialEstimate level = standInTunnel(tunnelPoints(0.0), 0.015, 0.0);
  EXPECT_GT(level.position_ned_m.norm(), 2.0);
  const LidarInertialEstimate sloped = standInTunnel(tunnelPoints(0.125), 0.015, 0.0);
  EXPECT_LT(sloped.velocity_ned_mps.norm(), 0.1);
  EXPECT_LT(sloped.position_ned_m.norm(), 1.0);
}

// The level tunnel flown along at 1 m/s from 5 m before its end: thirty
// seconds with the end in the scans, then two with the end out of them, and the
// estimate's place along the tunnel after the last scan. Over that scan's interval the
// accelerometer reads the drag of a velocity `drag_velocity_shift_mps` away from what
// it read before.
[[nodiscard]] double alongAfterADragReading(const double drag_velocity_shift_mps) {
  const Tunnel tunnel = tunnelPoints(0.0);
  LidarInertialOdometryConfig config = testConfig();
  config.rotor_drag_1ps = LidarInertialOdometryConfig{}.rotor_drag_1ps;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d start{-5.0, 0.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 100; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  // A second of 1 m/s^2, then 1 m/s.
  constexpr double kSpeed{1.0};
  constexpr int kObservedScans{300};
  constexpr int kCarriedScans{20};
  LidarInertialEstimate estimate;
  for (int k = 0; k <= kObservedScans + kCarriedScans; ++k) {
    const std::int64_t stamp = kSecond + k * kSecond / 10;
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        const std::int64_t imu_stamp = stamp - kSecond / 10 + i * kSecond / 100;
        LidarInertialImuSample sample = restSample(imu_stamp, level);
        sample.accelerometer_mps2.x() += imu_stamp <= 2 * kSecond ? kSpeed : 0.0;
        if (k == kObservedScans + kCarriedScans) {
          sample.accelerometer_mps2.x() -=
              config.rotor_drag_1ps * drag_velocity_shift_mps;
        }
        odometry.addImu(sample);
      }
    }
    const double seconds = 0.1 * k;
    const Eigen::Vector3d truth =
        start + Eigen::Vector3d{seconds < 1.0 ? 0.5 * kSpeed * seconds * seconds
                                              : kSpeed * (seconds - 0.5),
                                0.0, 0.0};
    std::vector<Eigen::Vector3d> scan;
    for (const Eigen::Vector3d& point : tunnel.corridor) {
      if ((point - truth).norm() <= 30.0) {
        scan.emplace_back(point - truth);
      }
    }
    if (k <= kObservedScans) {
      for (const Eigen::Vector3d& point : tunnel.end) {
        scan.emplace_back(point - truth);
      }
    }
    estimate = odometry.addScan(stamp, scan);
    EXPECT_TRUE(estimate.healthy) << "scan " << k;
    if (k > kObservedScans) {
      EXPECT_GT(estimate.degenerate_axes, 0U) << "scan " << k;
    }
  }
  return estimate.position_ned_m.x();
}

// The drag's reading scatters scan to scan, a metre a second and more either
// way (r5274: 0.3 and 7.4 m/s against the truth's 4 to 5). Its deviation
// grows with the speed, and the speed is the carried velocity's, not the
// reading's own: by the reading's a reading is trusted the more the lower it
// is, a low one at 0.3 m/s forty times a high one at 7.4 m/s, and the
// estimate falls behind in every tunnel (r5271: two such scans moved it 0.65
// and 1.62 m back, 6.2 m in 4.5 s; the goal acknowledged 5.94 m from it). A
// reading 0.7 m/s under what the axis is carried at moves the estimate as
// far back as one 0.7 m/s over moves it on.
TEST(LidarInertialOdometryTest, ADragReadingUnderTheCarriedVelocityWeighsAsOneOver) {
  const double carried = alongAfterADragReading(0.0);
  const double back = carried - alongAfterADragReading(-0.7);
  const double on = alongAfterADragReading(0.7) - carried;
  EXPECT_GT(back, 1.0e-4);
  EXPECT_GT(on, 1.0e-4);
  EXPECT_NEAR(back, on, 0.2 * on);
}

// A scan that registers far from where the IMU carried the vehicle, beyond
// the spread of both, is no measurement: a registration that slid into
// another fit does not drag the estimate along.
// A very large hall: the near wall gives a few hundred matched points, the far
// walls and the ceiling thousands of points without a plane in the submap. The
// share of matched points falls under 0.3 while the registration is sound
// (r2179: 0.18 of 3 955 points at the pad; r2366: 261 to 407 of 3 000 in the
// climb), so the health reads the count of matched points as well, 200 at
// least.
TEST(LidarInertialOdometryTest, AFewHundredMatchedPointsInAVastHallAreHealthy) {
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  const Eigen::Vector3d start{0.0, 0.0, -1.5};
  LidarInertialOdometryConfig config = testConfig();
  LidarInertialOdometry odometry{config};
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  // The submap: the room, as a smaller hall whose walls the lidar reaches.
  const std::vector<Eigen::Vector3d> room = roomPoints();
  ASSERT_TRUE(odometry.addScan(kSecond / 2, scanFrom(room, start, level)).healthy);
  // The next scan: one wall of the room (a few hundred points on known planes)
  // and far points 25 m out, inside the lidar's reach, where the submap has nothing to
  // match.
  std::vector<Eigen::Vector3d> hall;
  for (const Eigen::Vector3d& point : room) {
    if (point.x() > 9.9) {
      hall.push_back(point);
    }
  }
  const std::size_t near_points = hall.size();
  for (int i = 0; i < 3000; ++i) {
    const double azimuth = 2.0 * std::numbers::pi * i / 3000.0;
    const double elevation = -0.4 + 0.8 * ((i * 37) % 100) / 100.0;
    hall.emplace_back(25.0 * std::cos(elevation) * std::cos(azimuth),
                      25.0 * std::cos(elevation) * std::sin(azimuth),
                      -1.5 - 25.0 * std::sin(elevation));
  }
  for (int i = 51; i <= 70; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  const LidarInertialEstimate estimate =
      odometry.addScan(7 * kSecond / 10, scanFrom(hall, start, level));
  EXPECT_LT(estimate.matched_fraction, 0.3);
  EXPECT_GE(estimate.matched_fraction * static_cast<double>(hall.size()), 200.0)
      << near_points;
  EXPECT_TRUE(estimate.healthy);
  // With the count's floor above what the wall gives, the share alone decides
  // again and the scan is unhealthy, as it was before the floor.
  config.minimum_matched_points = 100000U;
  LidarInertialOdometry strict{config};
  strict.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    strict.addImu(restSample(i * kSecond / 100, level));
  }
  ASSERT_TRUE(strict.addScan(kSecond / 2, scanFrom(room, start, level)).healthy);
  for (int i = 51; i <= 70; ++i) {
    strict.addImu(restSample(i * kSecond / 100, level));
  }
  EXPECT_FALSE(strict.addScan(7 * kSecond / 10, scanFrom(hall, start, level)).healthy);
}

TEST(LidarInertialOdometryTest, ARegistrationFarBeyondThePriorIsNoMeasurement) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometry odometry{testConfig()};
  const Eigen::Vector3d start{-3.0, 1.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  const std::int64_t first_scan = kSecond / 2;
  LidarInertialEstimate estimate;
  for (int k = 0; k <= 30; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        odometry.addImu(restSample(stamp - kSecond / 10 + i * kSecond / 100, level));
      }
    }
    // The vehicle rests; one scan reads as if it stood 0.6 m farther along x.
    const Eigen::Vector3d seen =
        k == 20 ? start + Eigen::Vector3d{0.6, 0.0, 0.0} : start;
    estimate = odometry.addScan(stamp, scanFrom(room, seen, level));
    ASSERT_TRUE(estimate.healthy) << "scan " << k;
    if (k == 20) {
      EXPECT_GT(estimate.gated_axes, 0U);
    }
    EXPECT_LT((estimate.position_ned_m - start).norm(), 0.05) << "scan " << k;
  }
}

TEST(LidarInertialOdometryTest, TracksAYawTurnFromTheGyroscopeAndTheWalls) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometry odometry{testConfig()};
  const Eigen::Vector3d position{0.0, 0.0, -2.0};
  odometry.initialize(0, position, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, Eigen::Quaterniond::Identity()));
  }
  const double rate = 0.3;
  LidarInertialEstimate estimate;
  const std::int64_t first_scan = kSecond / 2;
  for (int k = 0; k <= 20; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    const double seconds = 1.0e-9 * static_cast<double>(stamp - first_scan);
    const Eigen::Quaterniond truth{
        Eigen::AngleAxisd{rate * seconds, Eigen::Vector3d::UnitZ()}};
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        const std::int64_t imu_stamp = stamp - kSecond / 10 + i * kSecond / 100;
        const double imu_seconds = 1.0e-9 * static_cast<double>(imu_stamp - first_scan);
        const Eigen::Quaterniond attitude{
            Eigen::AngleAxisd{rate * imu_seconds, Eigen::Vector3d::UnitZ()}};
        odometry.addImu(
            restSample(imu_stamp, attitude, Eigen::Vector3d{0.0, 0.0, rate}));
      }
    }
    estimate = odometry.addScan(stamp, scanFrom(room, position, truth));
    ASSERT_TRUE(estimate.healthy) << "scan " << k;
  }
  const double yaw =
      std::atan2(2.0 * (estimate.body_to_ned.w() * estimate.body_to_ned.z()),
                 1.0 - 2.0 * estimate.body_to_ned.z() * estimate.body_to_ned.z());
  EXPECT_NEAR(yaw, rate * 2.0, 0.03);
  EXPECT_LT((estimate.position_ned_m - position).norm(), 0.1);
}

// A corridor whose end walls are out of range leaves its own axis free: the
// registration observes nothing along it, says so, and the IMU carries the
// motion there. Flown at 3 m/s with a true IMU the estimate stays within
// half a metre over fifteen seconds; before this the position froze at the
// first scan's velocity and fell forty metres behind.
// A flight along a bare corridor: two seconds of constant acceleration,
// then cruise. The IMU samples every 10 ms, `imu_offset_ns` before the
// scans' own stamps.
void flyTheCorridor(const std::int64_t imu_offset_ns,
                    const double dead_reckoning_bound_s = 60.0) {
  std::vector<Eigen::Vector3d> corridor;
  for (int i = -160; i <= 160; ++i) {
    const double x = 0.25 * i;
    for (int k = -16; k <= 0; ++k) {
      const double z = 0.25 * k;
      corridor.emplace_back(x, 3.0, z);
      corridor.emplace_back(x, -3.0, z);
    }
    for (int j = -12; j <= 12; ++j) {
      const double y = 0.25 * j;
      corridor.emplace_back(x, y, 0.0);
      corridor.emplace_back(x, y, -4.0);
    }
  }
  // The corridor's fifteen seconds measure the IMU's carrying of the axis;
  // the bound on it has its own test.
  LidarInertialOdometryConfig config = testConfig();
  config.maximum_degenerate_dead_reckoning_s = dead_reckoning_bound_s;
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d start{-30.0, 0.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, start, 0.0);
  for (int i = 1; i <= 100; ++i) {
    odometry.addImu(restSample(i * kSecond / 100 - imu_offset_ns, level));
  }
  const double speed = 3.0;
  const std::int64_t first_scan = kSecond;
  LidarInertialEstimate estimate;
  std::size_t degenerate_scans = 0U;
  std::size_t unhealthy_scans = 0U;
  std::int64_t run_start = -1;
  for (int k = 0; k <= 150; ++k) {
    const std::int64_t stamp = first_scan + k * kSecond / 10;
    const double seconds = 1.0e-9 * static_cast<double>(stamp - first_scan);
    const double along =
        seconds < 2.0 ? 0.25 * speed * seconds * seconds : speed * (seconds - 1.0);
    if (k > 0) {
      for (int i = 1; i <= 10; ++i) {
        const std::int64_t imu_stamp =
            stamp - kSecond / 10 + i * kSecond / 100 - imu_offset_ns;
        const double imu_seconds = 1.0e-9 * static_cast<double>(imu_stamp - first_scan);
        LidarInertialImuSample sample = restSample(imu_stamp, level);
        sample.accelerometer_mps2.x() += imu_seconds < 2.0 ? speed / 2.0 : 0.0;
        odometry.addImu(sample);
      }
    }
    const Eigen::Vector3d truth = start + Eigen::Vector3d{along, 0.0, 0.0};
    std::vector<Eigen::Vector3d> scan;
    for (const Eigen::Vector3d& point : corridor) {
      if ((point - truth).norm() <= 30.0) {
        scan.emplace_back(point - truth);
      }
    }
    estimate = odometry.addScan(stamp, scan);
    degenerate_scans += estimate.degenerate_axes > 0U ? 1U : 0U;
    if (dead_reckoning_bound_s < 15.0) {
      // The run of degenerate scans the estimate is in, and how long the IMU
      // has carried the axis: healthy within the bound, not beyond it.
      if (estimate.degenerate_axes > 0U) {
        run_start = run_start < 0 ? stamp : run_start;
        const double carried_s = 1.0e-9 * static_cast<double>(stamp - run_start);
        ASSERT_EQ(estimate.healthy, carried_s <= dead_reckoning_bound_s)
            << "scan " << k;
        unhealthy_scans += estimate.healthy ? 0U : 1U;
      } else if (estimate.healthy) {
        run_start = -1;
      }
      continue;
    }
    ASSERT_TRUE(estimate.healthy) << "scan " << k;
    EXPECT_LT((estimate.position_ned_m - truth).norm(), 0.6) << "scan " << k;
  }
  if (dead_reckoning_bound_s < 15.0) {
    EXPECT_GT(unhealthy_scans, 0U);
    EXPECT_FALSE(estimate.healthy);
    return;
  }
  EXPECT_GT(degenerate_scans, 100U);
  EXPECT_NEAR(estimate.velocity_ned_mps.x(), speed, 0.2);
  // The axis the corridor leaves free carries the dead-reckoned uncertainty,
  // many times the walls' across it.
  EXPECT_GT(estimate.position_variance_m2.x(),
            10.0 * estimate.position_variance_m2.y());
}

TEST(LidarInertialOdometryTest, ACorridorLeavesItsAxisToTheImu) {
  flyTheCorridor(0);
}

// The IMU carries a degenerate axis for so long and no longer: nothing
// corrects the accelerometer's bias along it, and the estimate that ran on
// through a straight tunnel was 99.5 m off after 43 s (r3176).
TEST(LidarInertialOdometryTest, ACorridorLongerThanTheImuCarriesEndsTheHealth) {
  flyTheCorridor(0, 5.0);
}

// The last IMU sample before a scan lies up to a transport period before
// the scan's stamp; the interval is integrated to the stamp all the same,
// or the free axis falls behind by that stretch of motion every scan.
TEST(LidarInertialOdometryTest, TheImuIsIntegratedToTheScanStamp) {
  flyTheCorridor(5'000'000LL);
}

// A scan that matches nothing does not send the estimate away: the
// position holds at the last registered pose while the IMU keeps the
// attitude, and the next scan that fits registers again from there.
TEST(LidarInertialOdometryTest, ALostScanHoldsThePositionUntilOneRegistersAgain) {
  const std::vector<Eigen::Vector3d> room = roomPoints();
  LidarInertialOdometry odometry{testConfig()};
  const Eigen::Vector3d position{1.0, -2.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, position, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  std::int64_t stamp = kSecond / 2;
  for (int k = 0; k < 5; ++k, stamp += kSecond / 10) {
    ASSERT_TRUE(odometry.addScan(stamp, scanFrom(room, position, level)).healthy);
    for (int i = 1; i <= 10; ++i) {
      odometry.addImu(restSample(stamp + i * kSecond / 100, level));
    }
  }
  // Two seconds of scans from nowhere near the room, with an accelerometer
  // that reads a spurious push the whole time.
  const std::vector<Eigen::Vector3d> nowhere{{100.0, 100.0, 100.0},
                                             {101.0, 100.0, 100.0},
                                             {100.0, 101.0, 100.0},
                                             {100.0, 100.0, 101.0}};
  for (int k = 0; k < 20; ++k, stamp += kSecond / 10) {
    const LidarInertialEstimate lost = odometry.addScan(stamp, nowhere);
    EXPECT_FALSE(lost.healthy);
    EXPECT_LT((lost.position_ned_m - position).norm(), 0.2) << "scan " << k;
    for (int i = 1; i <= 10; ++i) {
      LidarInertialImuSample sample = restSample(stamp + i * kSecond / 100, level);
      sample.accelerometer_mps2 += Eigen::Vector3d{2.0, 0.0, 0.0};
      odometry.addImu(sample);
    }
  }
  const LidarInertialEstimate back =
      odometry.addScan(stamp, scanFrom(room, position, level));
  EXPECT_TRUE(back.healthy);
  EXPECT_LT((back.position_ned_m - position).norm(), 0.15);
}

// Two walls at x = +-10 m: a scan taken 0.8 m (two cells) from where the
// filter believes the vehicle is finds no wall within the update's one ring of
// cells, and the recovery finds both within its two (technical_debt.md,
// Localization: the recovery's search reached no further than the update's
// before 2026-10-10).
TEST(LidarInertialOdometryTest, TheRecoverySearchesUpToTheWidenedDistance) {
  std::vector<Eigen::Vector3d> walls;
  for (int i = -40; i <= 40; ++i) {
    const double a = 0.25 * i;
    for (int j = -24; j <= 0; ++j) {
      const double b = 0.25 * j;
      walls.emplace_back(10.0, a, b);
      walls.emplace_back(-10.0, a, b);
    }
  }
  LidarInertialOdometryConfig config = testConfig();
  ASSERT_DOUBLE_EQ(config.maximum_correspondence_m, 1.0);
  ASSERT_DOUBLE_EQ(config.recovery_correspondence_factor, 3.0);
  LidarInertialOdometry odometry{config};
  const Eigen::Vector3d position{0.0, 0.0, -2.0};
  const Eigen::Quaterniond level = Eigen::Quaterniond::Identity();
  odometry.initialize(0, position, 0.0);
  for (int i = 1; i <= 50; ++i) {
    odometry.addImu(restSample(i * kSecond / 100, level));
  }
  std::int64_t stamp = kSecond / 2;
  for (int k = 0; k < 5; ++k, stamp += kSecond / 10) {
    ASSERT_TRUE(odometry.addScan(stamp, scanFrom(walls, position, level)).healthy);
    for (int i = 1; i <= 10; ++i) {
      odometry.addImu(restSample(stamp + i * kSecond / 100, level));
    }
  }
  const Eigen::Vector3d moved = position + Eigen::Vector3d{0.8, 0.0, 0.0};
  const LidarInertialEstimate recovered =
      odometry.addScan(stamp, scanFrom(walls, moved, level));
  EXPECT_TRUE(recovered.healthy);
  // The scan registered 0.8 m from a prior the rest had made tight, so the
  // innovation gate keeps the position where it was; the gate has its own test.
  EXPECT_GT(recovered.gated_axes, 0U);
  EXPECT_LT((recovered.position_ned_m - position).norm(), 0.05);
}

TEST(LidarInertialOdometryTest,
     AnEmptyScanIsNotHealthyAndAnUninitializedEstimatorSaysSo) {
  LidarInertialOdometry odometry{testConfig()};
  EXPECT_FALSE(odometry.initialized());
  EXPECT_FALSE(odometry.addScan(kSecond, {}).healthy);
  odometry.initialize(0, Eigen::Vector3d::Zero(), 0.0);
  EXPECT_TRUE(odometry.initialized());
  EXPECT_FALSE(odometry.addScan(kSecond, {}).healthy);
}

} // namespace
} // namespace drone_city_nav
