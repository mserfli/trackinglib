#ifndef A28A4949_84EC_45F4_B30F_B90F447C185F
#define A28A4949_84EC_45F4_B30F_B90F447C185F

#include "base/first_include.h" // IWYU pragma: keep

namespace tracking
{
namespace motion
{
namespace generic
{
/// \brief Correct the estimate from a single joint transform of stacked observations.
/// \tparam Mode Update mode tag.
/// \tparam Model Concrete motion model.
/// \tparam Filter Unscented covariance or information filter.
/// \tparam Observations Concrete measurement types.
/// \param[in,out] model Stored estimate.
/// \param[in] filter Transform settings.
/// \param[in] ego Platform motion.
/// \param[in] observations Measurements to stack.
template <typename Mode, typename Model, typename Filter, typename... Observations>
void UpdateUnscented(Model&                               model,
                     const Filter&                        filter,
                     const typename Model::EgoMotionType& ego,
                     const Observations&... observations);
} // namespace generic
} // namespace motion
} // namespace tracking

#endif // A28A4949_84EC_45F4_B30F_B90F447C185F
