#include "base/atomic_types.h"
#include "math/linalg/covariance_matrix_policies.h"
#include "motion/motion_model_cv.h"
#include "motion/motion_model_cv.hpp" // IWYU pragma: keep -- Motion model template definitions.
#include "observation/position_observation_model.h"

#include <cmath>
#include <iostream>
#include <string_view>
#include <type_traits>

namespace
{
/// \brief Track a constant-velocity target using the selected unscented filter.
/// \tparam Policy Covariance storage policy.
/// \tparam Information Whether the filter stores information parameters.
/// \return Zero on success.
template <typename Policy, bool Information>
auto track() -> int
{
  using Model  = tracking::motion::MotionModelCV<Policy>;
  using Ego    = typename Model::EgoMotionType;
  using Sensor = tracking::observation::PositionObservationModel<Policy, typename Model::StateDef>;
  using Filter =
      std::conditional_t<Information, typename Model::UnscentedInformationFilterType, typename Model::UnscentedKalmanFilterType>;
  auto       model = Model::TryCreate(typename Model::StateVec{}, Model::StateCov::Identity());
  const auto ego   = Ego::TryCreate(typename Ego::InertialMotion{}, typename Ego::Geometry{}, 0.0);
  if (!model || !ego)
  {
    return 1;
  }
  const Filter filter{};
  for (sint32 i = 1; i <= 10; ++i)
  {
    const auto measurement =
        Sensor::FromLists({static_cast<double>(i), 2.0 + 0.2 * static_cast<double>(i)}, {{0.5, 0.1}, {0.1, 0.5}});
    if (!measurement)
    {
      return 1;
    }
    model->predict(1.0, filter, *ego);
    model->update(filter, *ego, *measurement);
  }
  const Model& result = *model;
  auto         state  = result.getVec();
  if constexpr (Information)
  {
    const auto physical = result.getCov().inverse();
    if (!physical)
    {
      return 1;
    }
    state = typename Model::StateVec{(*physical)() * result.getVec()};
  }
  const double x = state.at_unsafe(Model::X);
  const double y = state.at_unsafe(Model::Y);
  std::cout << "Estimated position: " << x << ", " << y << '\n';
  return std::abs(x - 10.0) < 0.05 && std::abs(y - 4.0) < 0.05 ? 0 : 1;
}
} // namespace

/// \brief Select a filter and covariance policy.
/// \param[in] argc Argument count.
/// \param[in] argv Arguments: ukf or uif, then full or ud.
/// \return Process status.
auto main(int argc, char** argv) -> int
{
  using Full                    = tracking::math::FullCovarianceMatrixPolicy<double>;
  using UD                      = tracking::math::FactoredCovarianceMatrixPolicy<double>;
  const std::string_view filter = argc > 1 ? argv[1] : "ukf";
  const std::string_view policy = argc > 2 ? argv[2] : "full";
  if (filter == "ukf" && policy == "full")
  {
    return track<Full, false>();
  }
  if (filter == "ukf" && policy == "ud")
  {
    return track<UD, false>();
  }
  if (filter == "uif" && policy == "full")
  {
    return track<Full, true>();
  }
  if (filter == "uif" && policy == "ud")
  {
    return track<UD, true>();
  }
  std::cerr << "Usage: single_unscented_object_tracking [ukf|uif] [full|ud]\n";
  return 2;
}
