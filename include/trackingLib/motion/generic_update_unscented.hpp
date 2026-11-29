#ifndef DD642BB8_3CA4_4048_ADDD_FA125290971C
#define DD642BB8_3CA4_4048_ADDD_FA125290971C

#include "motion/generic_update_unscented.h"

#include "filter/unscented_covariance.hpp" // IWYU pragma: keep
#include "filter/update_mode.h"
#include <array>
#include <cmath>
#include <type_traits>

namespace tracking
{
namespace motion
{
namespace generic
{
/// \brief Detect a concrete observation's bearing row.
/// \tparam Observation Concrete sensor.
/// \tparam Enable Detection parameter.
template <typename Observation, typename Enable = void>
struct UnscentedBearing
{
  static constexpr sint32 index = -1;
};
/// \brief Bearing row supplied by the concrete sensor.
/// \tparam Observation Concrete sensor.
template <typename Observation>
struct UnscentedBearing<Observation, std::void_t<decltype(Observation::MEAS_BEARING)>>
{
  static constexpr sint32 index = Observation::MEAS_BEARING;
};
template <typename Mode, typename Model, typename Filter, typename... Observations>
void UpdateUnscented(Model&                               model,
                     const Filter&                        filter,
                     const typename Model::EgoMotionType& ego,
                     const Observations&... observations)
{
  using T                   = typename Model::value_type;
  constexpr sint32 N        = Model::NUM_STATE_VARIABLES;
  constexpr sint32 M        = (Observations::DimZ + ...);
  constexpr bool   factored = std::is_same_v<typename Model::StateCov, math::CovarianceMatrixFactored<T, N>>;
  static_assert(sizeof...(Observations) > 0, "At least one observation is required");
  static_assert(std::is_same_v<Mode, filter::update_mode::Sequential> ||
                    (!factored && std::is_same_v<Mode, filter::update_mode::Block>),
                "Unsupported update mode");
  const Model& prior   = model;
  const auto   weights = filter::unscented::Weights<T, N>::TryCreate(filter.settings());
  if (!weights)
  {
    return;
  }
  auto x          = prior.getVec();
  auto covariance = prior.getCov();
  if constexpr (Filter::is_information)
  {
    const auto physical = prior.getCov().inverse();
    if (!physical)
    {
      return;
    }
    covariance = *physical;
    x          = typename Model::StateVec{covariance() * prior.getVec()};
  }
  filter::unscented::SigmaPointSet<T, N, N> points{};
  if (!filter::unscented::SigmaPointsFromCovariance(points, x, covariance, *weights))
  {
    return;
  }
  filter::unscented::SigmaPointSet<T, M, N>        measured{};
  filter::unscented::SigmaPointDeviations<T, N, N> dx{};
  filter::unscented::SigmaPointDeviations<T, M, N> dz{};
  std::array<bool, static_cast<std::size_t>(M)>    angles{};
  math::CovarianceMatrixFull<T, M>                 noise{};
  sint32                                           offset   = 0;
  const auto                                       evaluate = [&](const auto& sensor) {
    using Sensor = std::decay_t<decltype(sensor)>;
    for (sint32 k = 0; k < 2 * N + 1; ++k)
    {
      typename Model::StateVec x{};
      for (sint32 i = 0; i < N; ++i)
      {
        x.at_unsafe(i) = points.at_unsafe(i, k);
      }
      const auto z = sensor.predictMeasurement(x, ego);
      for (sint32 i = 0; i < Sensor::DimZ; ++i)
      {
        measured.at_unsafe(offset + i, k) = z.at_unsafe(i);
      }
    }
    for (sint32 i = 0; i < Sensor::DimZ; ++i)
    {
      angles.at(static_cast<std::size_t>(offset + i)) = (i == UnscentedBearing<Sensor>::index);
      for (sint32 j = 0; j < Sensor::DimZ; ++j)
      {
        noise.at_unsafe(offset + i, offset + j) = sensor.getCov().at_unsafe(i, j);
      }
    }
    offset += Sensor::DimZ;
  };
  (evaluate(observations), ...);
  const auto noiseRoot = noise.root(true);
  if (!noiseRoot)
  {
    return;
  }
  math::Vector<T, M> zmean{};
  math::Vector<T, M> innovation{};
  math::Vector<T, N> xmean{};
  if (!filter::unscented::MeanAndDeviations<T, M, N>(zmean, dz, measured, *weights, angles) ||
      !filter::unscented::MeanAndDeviations<T, N, N>(xmean, dx, points, *weights))
  {
    return;
  }
  math::Matrix<T, N, M, true> cross{};
  if (!filter::unscented::CrossMoment<T, N, M, N>(cross, dx, dz, *weights))
  {
    return;
  }
  offset              = 0;
  const auto residual = [&](const auto& sensor) {
    using Sensor = std::decay_t<decltype(sensor)>;
    typename Sensor::MeasurementVec predicted{};
    for (sint32 i = 0; i < Sensor::DimZ; ++i)
    {
      predicted.at_unsafe(i) = zmean.at_unsafe(offset + i);
    }
    const auto value = sensor.computeInnovation(sensor.getVec(), predicted);
    for (sint32 i = 0; i < Sensor::DimZ; ++i)
    {
      innovation.at_unsafe(offset + i) = value.at_unsafe(i);
    }
    offset += Sensor::DimZ;
  };
  (residual(observations), ...);
  math::Matrix<T, M, N, true> coefficients{};
  coefficients.template setBlock<M, N, M, N, 0, 0, false, 0, 0>(cross.transpose());
  if constexpr (Filter::is_information)
  {
    if constexpr (factored)
    {
      const auto& y = prior.getCov();
      coefficients  = ((coefficients * y.U()) * y.D()) * y.U().transpose();
    }
    else
    {
      coefficients = coefficients * prior.getCov()();
    }
    innovation = math::Vector<T, M>{innovation + coefficients * x};
    dz         = filter::unscented::SigmaPointDeviations<T, M, N>{dz - coefficients * dx};
  }

  using ResidualCovariance = std::conditional_t<factored, math::CovarianceMatrixFactored<T, M>, math::CovarianceMatrixFull<T, M>>;
  ResidualCovariance residualCovariance{};
  filter::unscented::CovarianceFromDeviations(
      residualCovariance, dz, *weights, *noiseRoot, math::DiagonalMatrix<T, M>::Identity());
  if (!filter::unscented::Decorrelate(coefficients, innovation, residualCovariance))
  {
    return;
  }

  auto& vector = model.getVecForInternalUse();
  auto& matrix = model.getCovForInternalUse();
  for (sint32 i = 0; i < M; ++i)
  {
    const T scalar = innovation.at_unsafe(i);
    if (!std::isfinite(scalar))
    {
      continue;
    }
    math::Vector<T, N> column{};
    bool               finite = true;
    for (sint32 j = 0; j < N; ++j)
    {
      column.at_unsafe(j) = coefficients.at_unsafe(i, j);
      finite              = finite && std::isfinite(column.at_unsafe(j));
    }
    if (!finite)
    {
      continue;
    }
    vector += scalar * column;
    matrix.rank1Update(Filter::is_information ? T{1} : T{-1}, column);
  }
}
} // namespace generic
} // namespace motion
} // namespace tracking

#endif // DD642BB8_3CA4_4048_ADDD_FA125290971C
