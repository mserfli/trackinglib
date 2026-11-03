#include <gtest/gtest.h>
#include "base/atomic_types.h"
#include "env/ego_motion.hpp" // IWYU pragma: keep -- Template definitions for instantiated ego transforms.
#include "filter/information_filter.h"
#include "filter/kalman_filter.h"
#include "math/linalg/covariance_matrix_policies.h"
#include "motion/motion_model_ca.h"
#include "motion/motion_model_ca.hpp" // IWYU pragma: keep -- Instantiated model template definitions.
#include "motion/motion_model_cv.h"
#include "motion/motion_model_cv.hpp" // IWYU pragma: keep -- Instantiated model template definitions.
#include <cmath>
#include <type_traits>

template <typename Model_>
class EgoCompensationRegression: public testing::Test
{
public:
  using Model  = Model_;
  using State  = typename Model::StateVec;
  using Ego    = typename Model::EgoMotionType;
  using Policy = typename Model::instance_trait::CovarianceMatrixPolicy;

  static auto state() -> State
  {
    State x{};
    for (sint32 i = 0; i < Model::NUM_STATE_VARIABLES; ++i)
    {
      x.at_unsafe(i) = 2.0 + static_cast<double>(i);
    }
    return x;
  }

  // Independent frame oracle uses the existing EgoMotion geometry operations.
  static auto frame(const State& x, const Ego& ego) -> State
  {
    State result = x;
    ego.compensatePosition(result.at_unsafe(Model::X), result.at_unsafe(Model::Y), x.at_unsafe(Model::X), x.at_unsafe(Model::Y));
    ego.compensateDirection(
        result.at_unsafe(Model::VX), result.at_unsafe(Model::VY), x.at_unsafe(Model::VX), x.at_unsafe(Model::VY));
    if constexpr (Model::NUM_STATE_VARIABLES == 6)
    {
      ego.compensateDirection(
          result.at_unsafe(Model::AX), result.at_unsafe(Model::AY), x.at_unsafe(Model::AX), x.at_unsafe(Model::AY));
    }
    return result;
  }

  template <typename Filter_>
  static void propagation(const Ego& ego, double dt, const Filter_& filter)
  {
    const auto                  x = state();
    const auto                  p = Model::StateCov::Identity();
    Model                       model{x, p};
    typename Model::StateMatrix a{};
    model.computeA(a, dt);
    typename Model::EgoMotionMappingMatrix ge{};
    typename Model::StateMatrix            go{};
    model.computeEgoMotionCompensationMatrices(ge, go, ego);
    typename Model::ProcessNoiseMappingMatrix g{};
    typename Model::ProcessNoiseDiagMatrix    q{};
    model.computeProcessNoise(g, q, frame(x, ego), dt);
    const typename Model::StateMatrix expected{
        a * (go * p() * go.transpose() + ge * ego.getDisplacementCog().cov() * ge.transpose()) * a.transpose() +
        g * q * g.transpose()};
    const State expectedX{a * frame(x, ego)};
    if constexpr (std::is_same_v<Filter_, tracking::filter::InformationFilter<Policy>>)
    {
      model.getCovForInternalUse() = p.inverse().value();
      model.getVecForInternalUse() = State{model.getCov()() * x};
    }
    model.predict(dt, filter, ego);
    auto  actualP = model.getCov();
    State actualX = model.getVec();
    if constexpr (std::is_same_v<Filter_, tracking::filter::InformationFilter<Policy>>)
    {
      actualP = actualP.inverse().value();
      actualX = State{actualP() * actualX};
    }
    const auto& dense = actualP();
    for (sint32 i = 0; i < Model::NUM_STATE_VARIABLES; ++i)
    {
      EXPECT_NEAR(actualX.at_unsafe(i), expectedX.at_unsafe(i), 2e-9);
      for (sint32 j = 0; j < Model::NUM_STATE_VARIABLES; ++j)
      {
        EXPECT_NEAR(dense.at_unsafe(i, j), expected.at_unsafe(i, j), 2e-9);
      }
    }
  }
};

using FullEgoPolicy = tracking::math::FullCovarianceMatrixPolicy<double>;
using UdEgoPolicy   = tracking::math::FactoredCovarianceMatrixPolicy<double>;
using EgoModels     = testing::Types<tracking::motion::MotionModelCV<FullEgoPolicy>,
                                     tracking::motion::MotionModelCA<FullEgoPolicy>,
                                     tracking::motion::MotionModelCV<UdEgoPolicy>,
                                     tracking::motion::MotionModelCA<UdEgoPolicy>>;
TYPED_TEST_SUITE(EgoCompensationRegression, EgoModels);

// Repository test names use operation__expected_result; GTest assertions expand to control flow in these dimension sweeps.
// - It perturbs every state component and each ego displacement component (dx, dy, dpsi) by ±1e-5. The resulting numerical
// derivatives must match the analytic Go and Ge matrices within 2e-9.
// - It repeats this at zero, positive, and negative rotation, with a nonzero COG-to-reference offset. This catches the incorrect
// sign of Ge(Y, DS_Y).
// - It checks that the explicit compensation hook agrees with EgoMotion’s position/direction operations and the mutating wrapper.
// It also tests using the same vector as input and output.
// - It compares process prediction with A * state and checks that the explicit and mutating process hooks agree.
// NOLINTNEXTLINE(readability-function-cognitive-complexity) -- GTest assertions add branches to dimension sweeps.
TYPED_TEST(
    EgoCompensationRegression,
    forwardHooks__MatchWrappersAndFiniteDifferences) // NOLINT(google-readability-avoid-underscore-in-googletest-name,readability-function-cognitive-complexity)
{
  using Model  = typename TestFixture::Model;
  using Ego    = typename TestFixture::Ego;
  const auto x = TestFixture::state();
  Model      model{x, Model::StateCov::Identity()};
  for (const double turn : {0.0, 0.7, -0.4})
  {
    typename Ego::InertialMotion motion{};
    motion.v = 3.0;
    motion.w = turn;
    typename Ego::Geometry geometry{};
    geometry.distCog2Ego = 1.3;
    const Ego                              ego{motion, geometry, 0.4};
    typename Model::EgoMotionMappingMatrix ge{};
    typename Model::StateMatrix            go{};
    model.computeEgoMotionCompensationMatrices(ge, go, ego);
    constexpr double step = 1e-5;
    for (sint32 col = 0; col < static_cast<sint32>(Model::NUM_STATE_VARIABLES) + static_cast<sint32>(Ego::DS_NUM_VARIABLES);
         ++col)
    {
      auto xp = x;
      auto xm = x;
      auto dp = ego.getDisplacementCog().vec;
      auto dm = dp;
      if (col < Model::NUM_STATE_VARIABLES)
      {
        xp.at_unsafe(col) += step;
        xm.at_unsafe(col) -= step;
      }
      else
      {
        dp.at_unsafe(col - Model::NUM_STATE_VARIABLES) += step;
        dm.at_unsafe(col - Model::NUM_STATE_VARIABLES) -= step;
      }
      typename Model::StateVec plus{};
      typename Model::StateVec minus{};
      model.compensateState(plus, xp, dp, geometry);
      model.compensateState(minus, xm, dm, geometry);
      for (sint32 row = 0; row < Model::NUM_STATE_VARIABLES; ++row)
      {
        const double reference =
            col < Model::NUM_STATE_VARIABLES ? go.at_unsafe(row, col) : ge.at_unsafe(row, col - Model::NUM_STATE_VARIABLES);
        EXPECT_NEAR((plus.at_unsafe(row) - minus.at_unsafe(row)) / (2.0 * step), reference, 2e-9);
      }
    }
    auto result = x;
    model.compensateState(result, result, ego.getDisplacementCog().vec, geometry);
    const auto oracle            = TestFixture::frame(x, ego);
    model.getVecForInternalUse() = x;
    model.compensateState(ego);
    for (sint32 i = 0; i < Model::NUM_STATE_VARIABLES; ++i)
    {
      EXPECT_DOUBLE_EQ(result.at_unsafe(i), oracle.at_unsafe(i));
      EXPECT_DOUBLE_EQ(model.getVec().at_unsafe(i), oracle.at_unsafe(i));
    }
    typename Model::StateMatrix a{};
    model.computeA(a, 0.2);
    const typename Model::StateVec predicted{a * result};
    model.applyProcessModel(result, result, 0.2);
    model.applyProcessModel(0.2);
    for (sint32 i = 0; i < Model::NUM_STATE_VARIABLES; ++i)
    {
      EXPECT_NEAR(result.at_unsafe(i), predicted.at_unsafe(i), 2e-14);
      EXPECT_DOUBLE_EQ(result.at_unsafe(i), model.getVec().at_unsafe(i));
    }
    model.getVecForInternalUse() = x;
  }
}

// Repository test names use operation__expected_result; GTest assertions expand to control flow in these dimension sweeps.
// - One ego input has zero mean displacement but nonzero covariance; another has translating/rotating motion with correlated
// displacement errors.
// - For each, it tests prediction intervals of 0 and 0.2.
// - It computes the expected covariance directly as
//   A * (Go * P * Goᵀ + Ge * Pe * Geᵀ) * Aᵀ + G * Q * Gᵀ.
// - For IF, it converts the prior into information form before prediction and decodes the result afterward, so all comparisons
// use physical state and covariance.
// NOLINTNEXTLINE(readability-function-cognitive-complexity) -- GTest assertions add branchesto dimension sweeps.
TYPED_TEST(
    EgoCompensationRegression,
    predict__RetainsZeroMeanAndCorrelatedEgoUncertainty) // NOLINT(google-readability-avoid-underscore-in-googletest-name,readability-function-cognitive-complexity)
{
  using Ego    = typename TestFixture::Ego;
  using Policy = typename TestFixture::Policy;
  for (const double speed : {0.0, 3.0})
  {
    typename Ego::InertialMotion motion{};
    motion.v  = speed;
    motion.w  = speed * 0.2;
    motion.sv = 0.4;
    motion.sa = 0.2;
    motion.sw = 0.1;
    typename Ego::Geometry geometry{};
    geometry.distCog2Ego = 1.3;
    const Ego ego{motion, geometry, 0.4};
    if (speed == 0.0)
    {
      ASSERT_TRUE(ego.getDisplacementCog().vec.isZeros());
      EXPECT_GT(ego.getDisplacementCog().cov().at_unsafe(Ego::DS_X, Ego::DS_X), 0.0);
    }
    else
    {
      EXPECT_GT(std::abs(ego.getDisplacementCog().cov().at_unsafe(Ego::DS_X, Ego::DS_Y)), 1e-6);
    }
    for (const double dt : {0.0, 0.2})
    {
      TestFixture::propagation(ego, dt, tracking::filter::KalmanFilter<Policy>{});
      TestFixture::propagation(ego, dt, tracking::filter::InformationFilter<Policy>{});
    }
  }
}
