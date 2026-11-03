#ifndef TRACKINGLIB_NUMERICAL_POLICY_H
#define TRACKINGLIB_NUMERICAL_POLICY_H
#include "base/first_include.h" // IWYU pragma: keep
#include "math/linalg/errors.h"
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
namespace tracking
{
namespace math
{
/// \brief Checked numerical stages, retained even on rejection.
enum class NumericalStage : std::uint8_t
{
  decomposition,
  factorization,
  rank_update,
  solve,
  conversion,
  transform
};
/// \brief Matrix meaning is explicit in intervention records.
enum class NumericalDomain : std::uint8_t
{
  unspecified,
  moment,
  information,
  noise
};
/// \brief Result distinguishes repaired application from rejection.
enum class NumericalOutcome : std::uint8_t
{
  applied,
  regularized,
  rejected
};
/// \brief Strict by default; bounded recovery never changes positive pivots.
/// \tparam T Floating point scalar.
template <typename T>
struct NumericalOptions
{
  bool   boundedRecovery{false};
  T      relativeLimit{T{64} * std::numeric_limits<T>::epsilon()};
  uint32 maxInterventions{4U};
};
/// \brief One attempted pivot correction, including attempts rejected by budget.
/// \tparam T Floating point scalar.
template <typename T>
struct PivotIntervention
{
  NumericalDomain domain{NumericalDomain::unspecified};
  NumericalStage  stage{NumericalStage::decomposition};
  sint32          pivot{0};
  T               original{};
  T               correction{};
  T               scale{};
  bool            accepted{false};
};
/// \brief Fixed storage report; initialize once per top-level operation, share through suboperations.
/// \tparam T Floating point scalar.
template <typename T>
struct NumericalReport
{
  NumericalDomain                      domain{NumericalDomain::unspecified};
  NumericalOutcome                     outcome{NumericalOutcome::applied};
  NumericalStage                       stage{NumericalStage::decomposition};
  Errors                               reason{Errors::matrix_not_positive_definite}; ///< Meaningful only on rejection.
  std::array<PivotIntervention<T>, 33> interventions{};
  uint32                               attempts{0U};
  uint32                               accepted{0U};
  T                                    normalizedCorrection{}; ///< Sum of correction / local scale over this operation.
  bool                                 committed{false};

  /// \brief Record rejection without modifying numerical storage.
  /// \param[in] where Failing numerical stage.
  /// \param[in] error Returned error.
  auto reject(NumericalStage where, Errors error) -> tl::expected<void, Errors>
  {
    outcome   = NumericalOutcome::rejected;
    stage     = where;
    reason    = error;
    committed = false;
    return tl::unexpected<Errors>{error};
  }
};
namespace detail
{
/// \brief Validate finite, precision-bounded limits before arithmetic.
/// \tparam T Floating point scalar.
/// \param[in] options Recovery policy.
template <typename T>
auto validOptions(const NumericalOptions<T>& options) -> bool
{
  return std::isfinite(options.relativeLimit) && options.relativeLimit >= T{0} &&
         options.relativeLimit <= T{1024} * std::numeric_limits<T>::epsilon() && options.maxInterventions <= 32U;
}
/// \brief Validate a pivot or perform a bounded local diagonal correction.
/// \tparam T Floating point scalar.
/// \param[in,out] pivot Candidate pivot.
/// \param[in,out] report Mandatory diagnostic accumulator.
/// \param[in] scale Sum of absolute terms in this pivot calculation.
/// \param[in] dimension Matrix dimension scaling the roundoff bound.
/// \param[in] index Affected diagonal index.
/// \param[in] stage Calling numerical stage.
/// \param[in] options Explicit recovery limits.
/// \param[in] semidefinite Preserve exact zero in internal noise factors.
template <typename T>
auto checkedPivot(T&                         pivot,
                  NumericalReport<T>&        report,
                  T                          scale,
                  sint32                     dimension,
                  sint32                     index,
                  NumericalStage             stage,
                  const NumericalOptions<T>& options,
                  bool                       semidefinite = false) -> tl::expected<void, Errors>
{
  if (!std::isfinite(pivot) || !std::isfinite(scale))
  {
    return report.reject(stage, Errors::nonfinite_arithmetic);
  }
  if (pivot > T{0} || (semidefinite && pivot == T{0}))
  {
    return {};
  }
  if (!options.boundedRecovery || scale <= T{0})
  {
    return report.reject(stage, Errors::matrix_not_positive_definite);
  }
  const T    floor      = semidefinite ? T{0} : std::numeric_limits<T>::epsilon() * static_cast<T>(dimension) * scale;
  const T    correction = floor - pivot;
  const T    normalized = correction / scale;
  const T    limit      = options.relativeLimit * static_cast<T>(dimension);
  const bool allowed    = std::isfinite(correction) && (floor > T{0} || semidefinite) && normalized <= limit &&
                       report.normalizedCorrection + normalized <= limit && report.accepted < options.maxInterventions &&
                       report.attempts < report.interventions.size();
  if (report.attempts < report.interventions.size())
  {
    report.interventions.at(report.attempts) = {report.domain, stage, index, pivot, correction, scale, allowed};
    ++report.attempts;
  }
  if (!allowed)
  {
    return report.reject(stage, Errors::recovery_limit_exceeded);
  }
  pivot = floor;
  ++report.accepted;
  report.normalizedCorrection += normalized;
  report.outcome = NumericalOutcome::regularized;
  report.stage   = stage;
  return {};
}
} // namespace detail
} // namespace math
} // namespace tracking
#endif
