#ifndef A2CE320C_B244_49FD_AF45_38903415BEBA
#define A2CE320C_B244_49FD_AF45_38903415BEBA

#include "base/first_include.h" // IWYU pragma: keep
#include "filter/unscented_transform.h"

namespace tracking::filter::unscented
{
/// \brief Form a weighted covariance with additive noise columns.
/// \tparam T Scalar type.
/// \tparam N Output dimension.
/// \tparam J Sigma-point sampling dimension.
/// \tparam K Number of noise columns.
/// \tparam Covariance Full or native UD storage.
/// \param[out] covariance Weighted covariance.
/// \param[in] deviations Centered sigma points.
/// \param[in] weights Transform weights.
/// \param[in] noise Additive noise columns.
/// \param[in] variance Noise column variances.
template <typename T, sint32 N, sint32 J, sint32 K, typename Covariance>
void CovarianceFromDeviations(Covariance&                          covariance,
                              const SigmaPointDeviations<T, N, J>& deviations,
                              const Weights<T, J>&                 weights,
                              const math::Matrix<T, N, K, true>&   noise,
                              const math::DiagonalMatrix<T, K>&    variance);

/// \brief Solve with the upper covariance root to decorrelate residuals and coefficients.
/// \tparam T Scalar type.
/// \tparam M Residual dimension.
/// \tparam N Coefficient columns.
/// \tparam RowMajor Coefficient storage order.
/// \tparam Covariance Full or UD innovation covariance.
/// \param[in,out] coefficients Decorrelated coefficients.
/// \param[in,out] residual Decorrelated residual.
/// \param[in] covariance Innovation or regression residual covariance.
/// \return Whether the solve could be applied.
template <typename T, sint32 M, sint32 N, bool RowMajor, typename Covariance>
auto Decorrelate(math::Matrix<T, M, N, RowMajor>& coefficients,
                 math::Vector<T, M>&              residual,
                 const Covariance&                covariance) -> bool;
} // namespace tracking::filter::unscented

#endif // A2CE320C_B244_49FD_AF45_38903415BEBA
