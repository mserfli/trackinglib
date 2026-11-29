#include <gtest/gtest.h>
#include "base/atomic_types.h"
#include "env/ego_motion.h"
#include "env/ego_motion.hpp" // IWYU pragma: keep
#include "filter/unscented_kalman_filter.h"
#include "filter/unscented_transform.h"
#include "filter/unscented_transform.hpp" // IWYU pragma: keep
#include "filter/update_mode.h"
#include "math/linalg/covariance_matrix_full.h"
#include "math/linalg/covariance_matrix_policies.h"
#include "math/linalg/diagonal_matrix.h"
#include "math/linalg/matrix.h"
#include "math/linalg/vector.h"
#include "motion/generic_predict_unscented.hpp" // IWYU pragma: keep
#include "motion/generic_update_unscented.hpp"  // IWYU pragma: keep
#include "motion/motion_model_ca.h"
#include "motion/motion_model_ca.hpp" // IWYU pragma: keep -- Motion model template definitions.
#include "motion/motion_model_cv.h"
#include "motion/motion_model_cv.hpp" // IWYU pragma: keep -- Motion model template definitions.
#include "observation/bearing_observation_model.h"
#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

namespace math = tracking::math;
using Policy   = math::FullCovarianceMatrixPolicy<double>;
using Model    = tracking::motion::MotionModelCV<Policy>;
using Ego      = Model::EgoMotionType;

// Repository operation__expectation naming convention.
TEST(UnscentedPublic, JointEgo__MatchesIndependentFrameMoments) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  // Rank zero, one and three; the final root column correlates translation and yaw.
  for (const int rank : {0, 1, 3})
  {
    Ego ego{Ego::InertialMotion{}, Ego::Geometry{}, 0.0};
    ego._geometry.distCog2Ego = 1.3;
    std::array<std::array<double, 3>, 3> root{};
    if (rank != 0)
    {
      root[0][2] = 0.1;
      root[1][2] = -0.2;
      root[2][2] = 0.05;
    }
    if (rank == 3)
    {
      root[0][0] = 0.2;
      root[1][1] = 0.3;
    }
    for (sint32 i = 0; i < 3; ++i)
    {
      for (sint32 j = 0; j < 3; ++j)
      {
        double value = 0;
        for (std::size_t k = 0; k < 3; ++k)
        {
          value += root[i][k] * root[j][k];
        }
        ego._displacementCog.cov.at_unsafe(i, j) = value;
      }
    }
    Model                 model{};
    std::array<double, 4> initial{4.0, 2.0, -3.0, 1.0};
    for (sint32 i = 0; i < 4; ++i)
    {
      model.getVecForInternalUse().at_unsafe(i) = initial[i];
    }
    std::array<std::array<double, 4>, 15> predictedPoints{};
    std::array<double, 4>                 mean{};
    for (std::size_t k = 0; k < predictedPoints.size(); ++k)
    {
      auto                  x = initial;
      std::array<double, 3> displacement{};
      if (k > 0)
      {
        const std::size_t column = (k - 1) % 7;
        const double      scale  = (k <= 7 ? 1.0 : -1.0) * std::sqrt(7.0);
        if (column < 4)
        {
          x[column] += scale;
        }
        else
        {
          for (std::size_t i = 0; i < 3; ++i)
          {
            displacement[i] = scale * root[i][column - 4];
          }
        }
      }
      const double c                = std::cos(displacement[2]);
      const double s                = std::sin(displacement[2]);
      const double px               = x[Model::X] + 1.3 - displacement[0];
      const double py               = x[Model::Y] - displacement[1];
      predictedPoints[k][Model::X]  = c * px + s * py - 1.3;
      predictedPoints[k][Model::Y]  = -s * px + c * py;
      predictedPoints[k][Model::VX] = c * x[Model::VX] + s * x[Model::VY];
      predictedPoints[k][Model::VY] = -s * x[Model::VX] + c * x[Model::VY];
      if (k > 0)
      {
        for (std::size_t i = 0; i < 4; ++i)
        {
          mean[i] += predictedPoints[k][i] / 14.0;
        }
      }
    }
    model.predict(0.0, Model::UnscentedKalmanFilterType{}, ego);
    for (sint32 i = 0; i < 4; ++i)
    {
      EXPECT_NEAR(model.getVec().at_unsafe(i), mean[i], 1e-12);
      for (sint32 j = 0; j < 4; ++j)
      {
        double covariance = 0;
        for (std::size_t k = 0; k < predictedPoints.size(); ++k)
        {
          covariance += (k == 0 ? 2.0 : 1.0 / 14.0) * (predictedPoints[k][i] - mean[i]) * (predictedPoints[k][j] - mean[j]);
        }
        EXPECT_NEAR(model.getCov().at_unsafe(i, j), covariance, 1e-12);
      }
    }
  }
}

// Repository operation__expectation naming convention.
TEST(UnscentedPublic,
     MountedBearingCut__MatchesIndependentScalarConditioning) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using Sensor      = tracking::observation::BearingObservationModel<Policy, Model::StateDef>;
  const double pi   = std::acos(-1.0);
  const double yaw  = 0.4;
  const auto   pose = Sensor::SensorPose::FromValues(1.0, -2.0, yaw);
  Model        prior{};
  prior.getVecForInternalUse().at_unsafe(Model::X) = 1.0 - 10.0 * std::cos(yaw);
  prior.getVecForInternalUse().at_unsafe(Model::Y) = -2.0 - 10.0 * std::sin(yaw);
  const auto sensor                                = Sensor::FromLists({-pi + 0.04}, {{0.02}}, pose);
  ASSERT_TRUE(sensor);
  Ego const ego{Ego::InertialMotion{}, Ego::Geometry{}, 0.0};
  // Independently transform the nine identity-root state points into the mounted frame.
  std::array<double, 9>                angles{};
  std::array<std::array<double, 4>, 9> deviations{};
  double                               mean = 0;
  for (std::size_t k = 0; k < angles.size(); ++k)
  {
    if (k > 0)
    {
      deviations[k][(k - 1) % 4] = k <= 4 ? 2.0 : -2.0;
    }
    const double dx      = prior.getVec().at_unsafe(Model::X) + deviations[k][Model::X] - 1.0;
    const double dy      = prior.getVec().at_unsafe(Model::Y) + deviations[k][Model::Y] + 2.0;
    const double bearing = std::atan2(-std::sin(yaw) * dx + std::cos(yaw) * dy, std::cos(yaw) * dx + std::sin(yaw) * dy);
    angles[k]            = pi + std::remainder(bearing - pi, 2.0 * pi);
    if (k > 0)
    {
      mean += angles[k] / 8.0;
    }
  }
  double                variance = 0.02;
  std::array<double, 4> cross{};
  for (std::size_t k = 0; k < angles.size(); ++k)
  {
    const double d = angles[k] - mean;
    const double w = k == 0 ? 2.0 : 0.125;
    variance += w * d * d;
    for (std::size_t i = 0; i < 4; ++i)
    {
      cross[i] += w * deviations[k][i] * d;
    }
  }
  auto block      = prior;
  auto sequential = prior;
  block.update(Model::UnscentedKalmanFilterType{}, ego, *sensor);
  sequential.update<tracking::filter::update_mode::Sequential>(Model::UnscentedKalmanFilterType{}, ego, *sensor);
  const double residual = std::remainder(-pi + 0.04 - mean, 2.0 * pi);
  for (sint32 i = 0; i < 4; ++i)
  {
    EXPECT_NEAR(block.getVec().at_unsafe(i), prior.getVec().at_unsafe(i) + cross[i] * residual / variance, 1e-12);
    EXPECT_NEAR(block.getVec().at_unsafe(i), sequential.getVec().at_unsafe(i), 1e-12);
    for (sint32 j = 0; j < 4; ++j)
    {
      EXPECT_NEAR(block.getCov().at_unsafe(i, j), (i == j ? 1.0 : 0.0) - cross[i] * cross[j] / variance, 1e-12);
      EXPECT_NEAR(block.getCov().at_unsafe(i, j), sequential.getCov().at_unsafe(i, j), 1e-12);
    }
  }
}


#include "observation/position_observation_model.h"
#include "observation/range_bearing_doppler_observation_model.h"
#include "observation/range_bearing_observation_model.h"
#include "observation/range_observation_model.h"
#include "observation/velocity_observation_model.h"

namespace
{
/// \brief Run all built-in observations with the specified filter and storage.
/// \tparam M Concrete motion model.
/// \tparam Filter Unscented filter.
/// \return Physical estimate after a sequence of corrections.
template <typename M, typename Filter>
auto nonlinearTracking() -> M
{
  using P             = typename M::instance_trait::CovarianceMatrixPolicy;
  using D             = typename M::StateDef;
  using E             = typename M::EgoMotionType;
  namespace obs       = tracking::observation;
  using Radar         = obs::RangeBearingDopplerObservationModel<P, D>;
  const auto pose     = Radar::SensorPose::FromValues(0.6, -0.2, 0.1);
  const auto position = obs::PositionObservationModel<P, D>::FromLists({10.5, 3.1}, {{0.5, 0.08}, {0.08, 0.6}});
  const auto velocity = obs::VelocityObservationModel<P, D>::FromLists({1.1, 0.2}, {{0.4, 0.02}, {0.02, 0.2}});
  const auto range    = obs::RangeObservationModel<P, D>::FromLists({10.3}, {{0.8}}, pose);
  const auto bearing  = obs::BearingObservationModel<P, D>::FromLists({0.22}, {{0.03}}, pose);
  const auto polar    = obs::RangeBearingObservationModel<P, D>::FromLists({10.3, 0.22}, {{0.8, 0.01}, {0.01, 0.03}}, pose);
  const auto radar    = Radar::FromLists({10.3, 0.22, 1.05}, {{0.8, 0.01, 0.04}, {0.01, 0.03, 0.0}, {0.04, 0.0, 0.4}}, pose);
  typename E::InertialMotion inertial{};
  inertial.v     = 0.5;
  inertial.w     = 0.1;
  const auto ego = E::TryCreate(inertial, typename E::Geometry{}, 0.1);
  EXPECT_TRUE(position && velocity && range && bearing && polar && radar && ego);
  M model{};
  model.getVecForInternalUse().at_unsafe(M::X)  = 10.0;
  model.getVecForInternalUse().at_unsafe(M::Y)  = 3.0;
  model.getVecForInternalUse().at_unsafe(M::VX) = 1.0;
  if (!position || !velocity || !range || !bearing || !polar || !radar || !ego)
  {
    return model;
  }
  const auto filter = Filter::TryCreate({0.35, 2.0, 0.0});
  EXPECT_TRUE(filter);
  if (!filter)
  {
    return model;
  }
  model.predict(0.1, *filter, *ego);
  model.update(*filter, *ego, *position);
  model.update(*filter, *ego, *velocity);
  model.update(*filter, *ego, *range);
  model.update(*filter, *ego, *bearing);
  model.update(*filter, *ego, *polar);
  model.update(*filter, *ego, *radar);
  model.predict(0.1, *filter, *ego);
  model.update(*filter, *ego, *position, *velocity, *radar);
  if constexpr (Filter::is_information)
  {
    const M&   stored   = model;
    const auto physical = stored.getCov().inverse();
    EXPECT_TRUE(physical);
    if (physical)
    {
      model.getVecForInternalUse() = typename M::StateVec{(*physical)() * stored.getVec()};
      model.getCovForInternalUse() = *physical;
    }
  }
  return model;
}

/// \brief Compare every physical state and covariance element.
/// \tparam A Reference model.
/// \tparam B Compared model.
/// \param[in] a Reference estimate.
/// \param[in] b Compared estimate.
template <typename A, typename B>
void expectSame(const A& a, const B& b)
{
  for (sint32 i = 0; i < A::NUM_STATE_VARIABLES; ++i)
  {
    EXPECT_NEAR(a.getVec().at_unsafe(i), b.getVec().at_unsafe(i), 1e-9);
    for (sint32 j = 0; j < A::NUM_STATE_VARIABLES; ++j)
    {
      EXPECT_NEAR(a.getCov().at_unsafe(i, j), b.getCov().at_unsafe(i, j), 1e-9);
    }
  }
}
} // namespace

// Repository operation__expectation naming convention.
TEST(UnscentedPublic, NonlinearSensors__FourVariantParity) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using Full           = tracking::motion::MotionModelCA<Policy>;
  using UD             = tracking::motion::MotionModelCA<math::FactoredCovarianceMatrixPolicy<double>>;
  const auto reference = nonlinearTracking<Full, Full::UnscentedKalmanFilterType>();
  EXPECT_NE(reference.getVec().at_unsafe(Full::X), 10.0);
  expectSame(reference, nonlinearTracking<UD, UD::UnscentedKalmanFilterType>());
  expectSame(reference, nonlinearTracking<Full, Full::UnscentedInformationFilterType>());
  expectSame(reference, nonlinearTracking<UD, UD::UnscentedInformationFilterType>());
}

// Repository operation__expectation naming convention.
TEST(UnscentedPublic, InvalidSettingsAndPrior__SkipLocally) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  Model      model{};
  const auto ego = Ego::TryCreate({}, {}, 0.0);
  ASSERT_TRUE(ego);
  EXPECT_FALSE(Model::UnscentedKalmanFilterType::TryCreate({0.0, 2.0, 0.0}));
  const auto filter = Model::UnscentedKalmanFilterType::TryCreate({1.0, 2.0, -7.0});
  ASSERT_TRUE(filter);
  const auto prior = model;
  model.predict(1.0, *filter, *ego);
  expectSame(prior, model);
  model.getCovForInternalUse() = Model::StateCov{};
  const auto singular          = model;
  model.predict(1.0, Model::UnscentedInformationFilterType{}, *ego);
  expectSame(singular, model);
}

namespace
{
/// \brief Forward-only scalar adapter proving that update needs no Jacobian.
struct ScalarMomentModel
{
  using value_type                                 = double;
  using EgoMotionType                              = tracking::env::EgoMotion<math::FullCovarianceMatrixPolicy<double>>;
  using StateVec                                   = math::Vector<double, 1>;
  static constexpr sint32 NUM_STATE_VARIABLES      = 1;
  using StateCov                                   = math::CovarianceMatrixFull<double, 1>;
  using ProcessNoiseMappingMatrix                  = math::Matrix<double, 1, 1, true>;
  using ProcessNoiseDiagMatrix                     = math::DiagonalMatrix<double, 1>;
  static constexpr sint32 NUM_PROC_NOISE_VARIABLES = 1;
  /// \brief Identity frame map for the independent scalar fixture.
  void compensateState(StateVec&       result,
                       const StateVec& state,
                       const EgoMotionType::DisplacementVec&,
                       const EgoMotionType::Geometry&) const
  {
    result = state;
  }
  /// \brief Affine process with known output moments.
  void applyProcessModel(StateVec& result, const StateVec& state, double) const
  {
    result.at_unsafe(0) = 2.0 * state.at_unsafe(0);
  }
  /// \brief Add process variance that must enter the redrawn measurement sigma points.
  void computeProcessNoise(ProcessNoiseMappingMatrix& g, ProcessNoiseDiagMatrix& q, const StateVec&, double) const
  {
    g.at_unsafe(0, 0) = 1.0;
    q.at_unsafe(0)    = 0.1;
  }
  StateVec                              x{};
  math::CovarianceMatrixFull<double, 1> p{};
  [[nodiscard]] auto                    getVec() const -> const StateVec& { return x; }
  [[nodiscard]] auto                    getCov() const -> const math::CovarianceMatrixFull<double, 1>& { return p; }
  auto                                  getVecForInternalUse() -> StateVec& { return x; }
  auto                                  getCovForInternalUse() -> math::CovarianceMatrixFull<double, 1>& { return p; }
};
/// \brief Nonlinear observation with analytically known Gaussian moments.
struct SquareSensor
{
  static constexpr sint32 DimZ = 1;
  using MeasurementVec         = math::Vector<double, 1>;
  MeasurementVec                        z{};
  math::CovarianceMatrixFull<double, 1> r{};
  [[nodiscard]] auto predictMeasurement(const MeasurementVec& x, const ScalarMomentModel::EgoMotionType&) const -> MeasurementVec
  {
    MeasurementVec result{};
    result.at_unsafe(0) = x.at_unsafe(0) * x.at_unsafe(0);
    return result;
  }
  [[nodiscard]] auto computeInnovation(const MeasurementVec& measured, const MeasurementVec& predicted) const -> MeasurementVec
  {
    return MeasurementVec{measured - predicted};
  }
  [[nodiscard]] auto getVec() const -> const MeasurementVec& { return z; }
  [[nodiscard]] auto getCov() const -> const math::CovarianceMatrixFull<double, 1>& { return r; }
};
} // namespace
// Repository operation__expectation convention.
TEST(
    UnscentedIntegration,
    NonlinearRedrawnSigmaPoints__MatchesAnalyticMomentsWithoutJacobian) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  ScalarMomentModel model{};
  model.x.at_unsafe(0)    = 1.0;
  model.p.at_unsafe(0, 0) = 0.0375;
  SquareSensor sensor{};
  sensor.z.at_unsafe(0)    = 5.0;
  sensor.r.at_unsafe(0, 0) = 0.1;
  tracking::filter::UnscentedKalmanFilter<math::FullCovarianceMatrixPolicy<double>> const filter{};
  ScalarMomentModel::EgoMotionType const                                                  ego{
      ScalarMomentModel::EgoMotionType::InertialMotion{}, ScalarMomentModel::EgoMotionType::Geometry{}, 0.0};
  tracking::motion::generic::PredictUnscented(model, 1.0, filter, ego);
  EXPECT_NEAR(model.x.at_unsafe(0), 2.0, 1e-12);
  EXPECT_NEAR(model.p.at_unsafe(0, 0), 0.25, 1e-12);
  tracking::motion::generic::UpdateUnscented<tracking::filter::update_mode::Block>(model, filter, ego, sensor);
  EXPECT_NEAR(model.x.at_unsafe(0), 2.0 + 0.75 / 4.225, 1e-10);
  EXPECT_NEAR(model.p.at_unsafe(0, 0), 0.25 - 1.0 / 4.225, 1e-10);
}


// Repository operation__expectation naming convention.
TEST(UnscentedPublic, AffineTracking__MatchesLegacyFilters) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  const auto exercise = [](const auto& example) {
    using M        = std::decay_t<decltype(example)>;
    using E        = typename M::EgoMotionType;
    const auto ego = E::TryCreate({}, {}, 0.0);
    ASSERT_TRUE(ego);
    using Position    = tracking::observation::PositionObservationModel<Policy, typename M::StateDef>;
    const auto sensor = Position::FromLists({2.0, 3.0}, {{0.6, 0.12}, {0.12, 0.5}});
    ASSERT_TRUE(sensor);
    M                                                ukf{};
    M                                                ekf{};
    M                                                uif{};
    M                                                information{};
    const typename M::UnscentedKalmanFilterType      ukfFilter{};
    const typename M::UnscentedInformationFilterType uifFilter{};
    const typename M::KalmanFilterType               ekfFilter{};
    const typename M::InformationFilterType          informationFilter{};
    for (sint32 i = 0; i < 3; ++i)
    {
      ukf.predict(0.2, ukfFilter, *ego);
      ekf.predict(0.2, ekfFilter, *ego);
      uif.predict(0.2, uifFilter, *ego);
      information.predict(0.2, informationFilter, *ego);
      ukf.update(ukfFilter, *ego, *sensor);
      ekf.update(ekfFilter, *ego, *sensor);
      uif.template update<tracking::filter::update_mode::Sequential>(uifFilter, *ego, *sensor);
      information.update(informationFilter, *ego, *sensor);
      expectSame(ekf, ukf);
      expectSame(information, uif);
    }
  };
  exercise(Model{});
  exercise(tracking::motion::MotionModelCA<Policy>{});
}

// Repository operation__expectation naming convention.
TEST(UnscentedPublic,
     CovarianceRoot__ReconstructsSignedSigmaPointMoments) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  namespace ut       = tracking::filter::unscented;
  const auto weights = ut::Weights<double, 2>::TryCreate({0.35, 2.0, 0.0});
  ASSERT_TRUE(weights);
  const auto mean  = math::Vector<double, 2>::FromList({5.0, -2.0});
  const auto prior = math::CovarianceMatrixFull<double, 2>::FromList({{0.5, 0.2}, {0.2, 0.7}});
  ASSERT_TRUE(mean && prior);
  ut::SigmaPointSet<double, 2, 2> points{};
  ASSERT_TRUE(ut::SigmaPointsFromCovariance(points, *mean, *prior, *weights));
  math::Vector<double, 2>                reconstructedMean{};
  ut::SigmaPointDeviations<double, 2, 2> deviations{};
  ASSERT_TRUE((ut::MeanAndDeviations<double, 2, 2>(reconstructedMean, deviations, points, *weights)));
  math::Matrix<double, 2, 2, true> covariance{};
  ASSERT_TRUE((ut::CrossMoment<double, 2, 2, 2>(covariance, deviations, deviations, *weights)));
  for (sint32 i = 0; i < 2; ++i)
  {
    EXPECT_NEAR(reconstructedMean.at_unsafe(i), mean->at_unsafe(i), 1e-12);
    for (sint32 j = 0; j < 2; ++j)
    {
      EXPECT_NEAR(covariance.at_unsafe(i, j), prior->at_unsafe(i, j), 1e-12);
    }
  }
}
