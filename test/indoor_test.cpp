#include <gtest/gtest.h>
#include "indoor/imu_gap.hpp"
#include "indoor/high_rate.hpp"
#include "indoor/horizontal_guard.hpp"
#include "indoor/pose_covariance.hpp"
#include "indoor/refiner.hpp"
#include "indoor/scan_weight.hpp"

namespace indoor {
namespace {
constexpr Time ms = 1000000;
const Vec gravity(0, 0, 9.81);

TEST(ScanWeight, LinearCoreAndBoundedInfluence) {
  EXPECT_EQ(scan_sqrt_weight(.08, 0.), 1.);
  EXPECT_EQ(scan_sqrt_weight(0., .02), 1.);
  EXPECT_EQ(scan_sqrt_weight(.02, .02), 1.);
  for (const double e : {.08, -.08, .24}) {
    const double w = scan_sqrt_weight(e, .02);
    EXPECT_NEAR(w*w*e, std::copysign(.02, e), 1.e-12);
  }
}

TEST(Motion, DelayedCorrectionInterpolatesAtScanEnd) {
  Motion motion;
  for (int i = 0; i <= 30; ++i)
    motion.push({5 * i * ms, gravity + Vec::UnitX(), Vec::Zero()});
  State anchor, out;
  anchor.stamp = 47 * ms;
  motion.reset(anchor);
  ASSERT_TRUE(motion.at(143 * ms, out));
  EXPECT_NEAR(out.p.x(), 0.5 * 0.096 * 0.096, 1e-9);
  EXPECT_NEAR(out.v.x(), 0.096, 1e-9);
  ASSERT_TRUE(motion.prediction(out));
  EXPECT_EQ(out.stamp, 150 * ms);
  EXPECT_FALSE(motion.at(151 * ms, out));
  EXPECT_FALSE(motion.push({150 * ms, gravity, Vec::Zero()}));
  EXPECT_FALSE(motion.push({149 * ms, gravity, Vec::Zero()}));
  motion.push({200 * ms, gravity, Vec::Zero()});
  EXPECT_FALSE(motion.prediction(out));
  EXPECT_FALSE(motion.at(170 * ms, out));
}

TEST(Motion, PredictionExpires) {
  Motion motion;
  State anchor, result;
  motion.push({0, gravity, Vec::Zero()});
  motion.reset(anchor);
  for (int i = 1; i <= 51; ++i) motion.push({5 * i * ms, gravity, Vec::Zero()});
  EXPECT_FALSE(motion.prediction(result));
}

Cloud room() {
  Cloud walls;
  for (int i = -60; i <= 60; ++i) {
    walls.emplace_back(3, i * 0.04, 0.3);
    walls.emplace_back(i * 0.04, 3, 0.3);
  }
  return walls;
}

TEST(Refiner, RejectsRawJumpAndKeepsPoseAndCloudTogether) {
  Refiner lio({true, false, 0.41});
  State raw, out;
  auto cloud = room();
  lio.imu({0, gravity, Vec::Zero()});
  lio.correct(raw, cloud, out);
  for (int i = 1; i <= 20; ++i) lio.imu({5 * i * ms, gravity, Vec::Zero()});
  raw.stamp = 100 * ms;
  raw.p.x() = 1.7;
  for (auto &p : cloud) p += raw.p;
  EXPECT_GE(lio.correct(raw, cloud, out), 35);
  EXPECT_LT(out.p.norm(), 0.01);
  EXPECT_LT((cloud[0] - room()[0]).norm(), 0.01);
  EXPECT_EQ(lio.correct(raw, cloud, out), -1);
}

TEST(Refiner, MovingStartAndTiltDoNotCauseRunawayWithSparseScans) {
  Refiner lio({true, false, 0.41});
  State raw, out;
  Cloud sparse;
  lio.imu({0, gravity, Vec::Zero()});
  lio.correct(raw, sparse, out);
  for (int i = 1; i <= 4000; ++i) {
    lio.imu({5 * i * ms, gravity + Vec(1.2, 0, 0), Vec::Zero()});
    if (i % 20 != 0) continue;
    raw.stamp = 5 * i * ms;
    raw.p.x() += 0.04;
    const double previous = out.p.x();
    EXPECT_EQ(lio.correct(raw, sparse, out), 0);
    EXPECT_LT(std::abs(out.p.x() - previous), 0.10);
  }
  EXPECT_LT((out.p - raw.p).norm(), 0.5);
}

TEST(Elevation, PreservesRealRampAndRejectsFalseLevelChange) {
  Cloud floor;
  for (int i = 10; i < 35; ++i)
    for (int j = -15; j < 15; ++j)
      floor.emplace_back(i * 0.05, j * 0.05, -0.41 + 0.1 * i * 0.05);
  EXPECT_TRUE(Elevation::level(floor, 0.41).isApprox(Quat::Identity()));
  Elevation estimator;
  estimator.update(floor, Vec::Zero(), 0, 0.41);
  EXPECT_NEAR(estimator.update(floor, Vec::Zero(), 0.05, 0.41), 0, 0.008);
}
}  // namespace
}  // namespace indoor

TEST(IndoorGeometry, AThousandInliersDoNotMakeOneWallObservable) {
  indoor::Matcher matcher;
  indoor::Cloud wall;
  for (int i = -800; i <= 800; ++i) wall.emplace_back(1.5, .003*i, .5);
  indoor::Vec state = indoor::Vec::Zero();
  matcher.align(wall, state, true);
  EXPECT_GT(matcher.align(wall, state, false), 500);
  EXPECT_LT(matcher.conditioning(), 1e-5);
  EXPECT_GT(std::abs(matcher.weak_direction().y()), .99);
  for (int i = -800; i <= 800; ++i) wall.emplace_back(.003*i, 1.2, .5);
  matcher.align(wall, state, true);
  matcher.align(wall, state, false);
  EXPECT_GT(matcher.conditioning(), .5);
}

TEST(IndoorGeometry, KeepEkfPositionWhenOnlyLevelingIsRequested) {
  indoor::Refiner ref({true, true, .41, true});
  indoor::State raw, out;
  indoor::Cloud wall;
  for (int i=-400; i<=400; ++i) wall.emplace_back(1., i*.004, .4);
  auto pts = wall;
  raw.stamp = 100000000;
  ref.correct(raw, pts, out);
  for (auto &p : wall) p.x() += .04;
  raw.p.x() = .04;
  raw.stamp += 100000000;
  ref.correct(raw, wall, out);
  EXPECT_NEAR(out.p.x(), .04, 1e-9);
  EXPECT_NEAR(wall.front().x(), 1.04, 1e-9);
}

namespace indoor {
namespace {
TEST(HorizontalGuard, RejectsOnlyInconsistentGrossHorizontalMotion) {
  HorizontalGuard guard(1.5);
  const Vec small(.03, 0., 0.), jump(1.7, 0., 0.);
  EXPECT_FALSE(guard.reject(.1, small, jump, gravity));
  guard.begin(0.);
  for (int i = 1; i <= 20; ++i) guard.sample(i * .005);
  EXPECT_TRUE(guard.reject(.1, small, jump, gravity));
  EXPECT_FALSE(guard.reject(.1, small, Vec(.05, .02, 0.), gravity));
  EXPECT_FALSE(guard.reject(.1, jump, jump, gravity));
  EXPECT_FALSE(guard.reject(.1, Vec(.149,0,0), Vec(.151,0,0), gravity));
  // Vertical motion must not trigger the horizontal veto, even if the
  // initial IMU frame isn't level.
  EXPECT_FALSE(guard.reject(.1, small, small + gravity, gravity));
  EXPECT_FALSE(guard.reject(.1, small, jump, Vec::UnitX()));
}

TEST(HorizontalGuard, RequiresContinuousBoundedPrediction) {
  HorizontalGuard guard(1.5), disabled;
  const Vec small(.01, 0., 0.), jump(0., 1.7, 0.);
  for (auto *g : {&guard, &disabled}) {
    g->begin(1.);
    for (int i = 1; i <= 19; ++i) g->sample(1. + i * .005);
    EXPECT_FALSE(g->reject(1.099, small, jump, gravity));
    g->sample(1.10);
    EXPECT_EQ(g->enabled(), g->reject(1.099, small, jump, gravity));
    for (int i = 21; i <= 60; ++i) g->sample(1. + i * .005);
    EXPECT_FALSE(g->reject(1.299, small, jump, gravity));
  }
  guard.begin(2.);
  guard.sample(2.005);
  guard.sample(2.095);
  guard.sample(2.1);
  EXPECT_FALSE(guard.reject(2.1, small, jump, gravity));
  EXPECT_THROW(HorizontalGuard(-.01), std::invalid_argument);
}
}  // namespace
}  // namespace indoor

TEST(IndoorGeometry, GroundHeightCanKeepFullEkfAttitude) {
  indoor::Refiner ref({false, true, .41, true, false});
  indoor::State raw, out;
  raw.q = indoor::rotation(indoor::Vec(.03, -.02, .25));
  indoor::Cloud floor;
  for (int i = 10; i < 35; ++i)
    for (int j = -15; j < 15; ++j)
      floor.emplace_back(i * .05, j * .05, -.41 + .01 * i * .05);
  ASSERT_FALSE(indoor::Elevation::level(floor, .41).isApprox(indoor::Quat::Identity()));
  const indoor::Cloud original = floor;
  raw.stamp = 100000000;
  ref.correct(raw, floor, out);
  EXPECT_TRUE(floor.front().isApprox(original.front()));
  EXPECT_TRUE(out.q.isApprox(raw.q));
  raw.p.z() = .01;
  raw.stamp += 100000000;
  for (auto &point : floor) point.z() += .01;
  ref.correct(raw, floor, out);
  EXPECT_TRUE(out.q.isApprox(raw.q));
  EXPECT_NEAR(out.p.z(), 0., .001);
  EXPECT_TRUE((floor.back() - out.p).isApprox(original.back()));
}

TEST(Odometry, PoseCovarianceInParentFrame) {
  indoor::PoseCovariance input = indoor::PoseCovariance::Zero();
  input.diagonal() << 1., 2., 3., 4., 5., 6.;
  input(0, 3) = input(3, 0) = .2;
  const auto r = indoor::rotation(indoor::Vec(0., 0., std::acos(-1.) / 2.));
  const auto out = indoor::parent_pose_covariance(input, r.toRotationMatrix());
  EXPECT_TRUE(out.isApprox(out.transpose()));
  EXPECT_NEAR(out(0, 0), 1., 1.e-10);
  EXPECT_NEAR(out(3, 3), 5., 1.e-10);
  EXPECT_NEAR(out(4, 4), 4., 1.e-10);
  EXPECT_NEAR(out(0, 4), .2, 1.e-10);
}

TEST(HighRate, DelayedAnchorBiasCorrectionAndGap) {
  indoor::HighRate predictor;
  indoor::State out, anchor;
  indoor::Vec rate;
  const auto sample = [](int i) {
    return indoor::Sample{i * 5000000LL, {.4, 0., 9.81}, {0., 0., .1}};
  };
  for (int i = 0; i <= 9; ++i) EXPECT_FALSE(predictor.push(sample(i), out, rate));
  anchor.v.x() = .5;
  anchor.stamp = 23000000;
  predictor.correct(anchor, {0.,0.,.1}, {.4,0.,0.}, {0.,0.,-9.81}, true, 1.);
  EXPECT_TRUE(predictor.push(sample(10), out, rate));
  EXPECT_NEAR(out.p.x(), .0135, 1e-10);
  EXPECT_LT(rate.norm(), 1e-10);
  EXPECT_NEAR(out.q.w(), 1., 1e-10);
  EXPECT_FALSE(predictor.push(sample(10), out, rate));
  for (int i=11; i<=54; ++i) EXPECT_TRUE(predictor.push(sample(i), out, rate));
  EXPECT_FALSE(predictor.push(sample(55), out, rate));
  EXPECT_FALSE(predictor.push(sample(65), out, rate));
  EXPECT_FALSE(predictor.push(sample(66), out, rate));
}

TEST(ImuGap, MeasuredBracketsOnly)
{
    EXPECT_NEAR(indoor::gapFraction(20.300615821, 20.321578571, 20.424783038, 20.430429839),
                0.124167217 / 0.129814018, 1e-12);
    EXPECT_DOUBLE_EQ(indoor::gapFraction(1., 1., 1.0625, 1.125), .5);
    EXPECT_LT(indoor::gapFraction(1., 1.1, 1.2, 1.21), 0.);
    EXPECT_LT(indoor::gapFraction(1., .99, 1.1, 1.11), 0.);
    EXPECT_LT(indoor::gapFraction(1., 1.1, 1.1, 1.11), 0.);
    EXPECT_LT(indoor::gapFraction(1., 1.02, 1.1, 1.1), 0.);
    EXPECT_LT(indoor::gapFraction(1., 1.02, 1.1, 1.09), 0.);
    EXPECT_LT(indoor::gapFraction(1., 1.02, 1.1, NAN), 0.);
}
