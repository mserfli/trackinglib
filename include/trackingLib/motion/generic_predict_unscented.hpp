#ifndef DB7FFF1D_BC56_40D8_B28D_C8DCA62A4058
#define DB7FFF1D_BC56_40D8_B28D_C8DCA62A4058

#include "motion/generic_predict_unscented.h"

#include "filter/unscented_covariance.hpp" // IWYU pragma: keep
#include <cmath>
#include <type_traits>

namespace tracking
{
namespace motion
{
namespace generic
{
template <typename Model, typename Filter>
void PredictUnscented(Model& model, typename Model::value_type dt, const Filter& filter, const typename Model::EgoMotionType& ego)
{
  using T                = typename Model::value_type;
  constexpr sint32 N     = Model::NUM_STATE_VARIABLES;
  constexpr sint32 J     = N + 3;
  const Model&     prior = model;
  if (!std::isfinite(dt) || dt < T{0})
  {
    return;
  }
  const auto weights = filter::unscented::Weights<T, J>::TryCreate(filter.settings());
  if (!weights)
  {
    return;
  }
  auto state      = prior.getVec();
  auto covariance = prior.getCov();
  if constexpr (Filter::is_information)
  {
    const auto physical = prior.getCov().inverse();
    if (!physical)
    {
      return;
    }
    covariance = *physical;
    state      = typename Model::StateVec{covariance() * prior.getVec()};
  }
  const auto stateRoot = covariance.root();
  const auto egoRoot   = ego.getDisplacementCog().cov.root(true);
  if (!stateRoot || !egoRoot)
  {
    return;
  }
  math::Matrix<T, J, J, true> root{};
  math::Vector<T, J>          mean{};
  for (sint32 i = 0; i < N; ++i)
  {
    mean.at_unsafe(i) = state.at_unsafe(i);
    for (sint32 j = i; j < N; ++j)
    {
      root.at_unsafe(i, j) = stateRoot->at_unsafe(i, j);
    }
  }
  for (sint32 i = 0; i < 3; ++i)
  {
    mean.at_unsafe(N + i) = ego.getDisplacementCog().vec.at_unsafe(i);
    for (sint32 j = i; j < 3; ++j)
    {
      root.at_unsafe(N + i, N + j) = egoRoot->at_unsafe(i, j);
    }
  }
  filter::unscented::SigmaPointSet<T, J, J> joint{};
  if (!filter::unscented::SigmaPointsFromCovarianceRoot(joint, mean, root, *weights))
  {
    return;
  }
  filter::unscented::SigmaPointSet<T, N, J> points{};
  for (sint32 k = 0; k < 2 * J + 1; ++k)
  {
    typename Model::StateVec                       x{};
    typename Model::StateVec                       compensated{};
    typename Model::StateVec                       predicted{};
    typename Model::EgoMotionType::DisplacementVec displacement{};
    for (sint32 i = 0; i < N; ++i)
    {
      x.at_unsafe(i) = joint.at_unsafe(i, k);
    }
    for (sint32 i = 0; i < 3; ++i)
    {
      displacement.at_unsafe(i) = joint.at_unsafe(N + i, k);
    }
    model.compensateState(compensated, x, displacement, ego.getGeometry());
    model.applyProcessModel(predicted, compensated, dt);
    for (sint32 i = 0; i < N; ++i)
    {
      points.at_unsafe(i, k) = predicted.at_unsafe(i);
    }
  }
  typename Model::StateVec                         candidate{};
  typename Model::StateVec                         nominal{};
  filter::unscented::SigmaPointDeviations<T, N, J> deviations{};
  if (!filter::unscented::MeanAndDeviations<T, N, J>(candidate, deviations, points, *weights))
  {
    return;
  }
  model.compensateState(nominal, state, ego.getDisplacementCog().vec, ego.getGeometry());
  typename Model::ProcessNoiseMappingMatrix g{};
  typename Model::ProcessNoiseDiagMatrix    q{};
  model.computeProcessNoise(g, q, nominal, dt);
  math::Matrix<T, N, Model::NUM_PROC_NOISE_VARIABLES, true> const noise{g};
  for (sint32 k = 0; k < Model::NUM_PROC_NOISE_VARIABLES; ++k)
  {
    if (!std::isfinite(q.at_unsafe(k)) || q.at_unsafe(k) < T{0})
    {
      return;
    }
  }
  filter::unscented::CovarianceFromDeviations(covariance, deviations, *weights, noise, q);
  if constexpr (Filter::is_information)
  {
    const auto information = covariance.inverse();
    if (!information)
    {
      return;
    }
    candidate  = typename Model::StateVec{(*information)() * candidate};
    covariance = *information;
  }
  model.getVecForInternalUse() = candidate;
  model.getCovForInternalUse() = covariance;
}
} // namespace generic
} // namespace motion
} // namespace tracking

#endif // DB7FFF1D_BC56_40D8_B28D_C8DCA62A4058
