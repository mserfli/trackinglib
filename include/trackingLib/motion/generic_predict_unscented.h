#ifndef D69DBE2C_158F_4F46_B91A_A2CB7A4568F0
#define D69DBE2C_158F_4F46_B91A_A2CB7A4568F0

#include "base/first_include.h" // IWYU pragma: keep

namespace tracking
{
namespace motion
{
namespace generic
{
/// \brief Predict physical moments using joint state and ego sigma points.
/// \tparam Model Concrete motion model.
/// \tparam Filter Unscented covariance or information filter.
/// \param[in,out] model Stored estimate.
/// \param[in] dt Elapsed interval.
/// \param[in] filter Transform settings.
/// \param[in] ego Platform displacement and covariance.
template <typename Model, typename Filter>
void PredictUnscented(Model&                               model,
                      typename Model::value_type           dt,
                      const Filter&                        filter,
                      const typename Model::EgoMotionType& ego);
} // namespace generic
} // namespace motion
} // namespace tracking

#endif // D69DBE2C_158F_4F46_B91A_A2CB7A4568F0
