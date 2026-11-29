#ifndef BBD2E6FE_3013_4517_90CB_A50C00DCAFB3
#define BBD2E6FE_3013_4517_90CB_A50C00DCAFB3

#include "filter/unscented_covariance.h"

#include "filter/unscented_transform.hpp"             // IWYU pragma: keep
#include "math/linalg/covariance_matrix_factored.hpp" // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp"          // IWYU pragma: keep
#include "math/linalg/vector.hpp"                     // IWYU pragma: keep
#include <algorithm>
#include <type_traits>

namespace tracking::filter::unscented
{
template <typename T, sint32 N, sint32 J, sint32 K, typename Covariance>
void CovarianceFromDeviations(Covariance&                          covariance,
                              const SigmaPointDeviations<T, N, J>& deviations,
                              const Weights<T, J>&                 weights,
                              const math::Matrix<T, N, K, true>&   noise,
                              const math::DiagonalMatrix<T, K>&    variance)
{
  if constexpr (std::is_same_v<Covariance, math::CovarianceMatrixFactored<T, N>>)
  {
    constexpr sint32                    Count = 2 * J + 1;
    math::Matrix<T, N, Count + K, true> columns{};
    math::DiagonalMatrix<T, Count + K>  diagonal{};
    for (sint32 j = 0; j < Count + K; ++j)
    {
      diagonal.at_unsafe(j) = j < Count ? std::max(T{0}, weights.covariance(j)) : variance.at_unsafe(j - Count);
      for (sint32 i = 0; i < N; ++i)
      {
        columns.at_unsafe(i, j) = j < Count ? deviations.at_unsafe(i, j) : noise.at_unsafe(i, j - Count);
      }
    }
    covariance.thornton(math::SquareMatrix<T, N, true>{}, columns, diagonal);
    if (weights.covariance(0) < T{0})
    {
      math::Vector<T, N> central{};
      for (sint32 i = 0; i < N; ++i)
      {
        central.at_unsafe(i) = deviations.at_unsafe(i, 0);
      }
      covariance.rank1Update(weights.covariance(0), central);
    }
  }
  else
  {
    for (sint32 i = 0; i < N; ++i)
    {
      for (sint32 j = i; j < N; ++j)
      {
        T value{};
        for (sint32 k = 1; k <= 2 * J; ++k)
        {
          value += weights.covariance(k) * deviations.at_unsafe(i, k) * deviations.at_unsafe(j, k);
        }
        for (sint32 k = 0; k < K; ++k)
        {
          value += variance.at_unsafe(k) * noise.at_unsafe(i, k) * noise.at_unsafe(j, k);
        }
        value += weights.covariance(0) * deviations.at_unsafe(i, 0) * deviations.at_unsafe(j, 0);
        covariance.at_unsafe(i, j) = value;
        covariance.at_unsafe(j, i) = value;
      }
    }
  }
}

template <typename T, sint32 M, sint32 N, bool RowMajor, typename Covariance>
auto Decorrelate(math::Matrix<T, M, N, RowMajor>& coefficients,
                 math::Vector<T, M>&              residual,
                 const Covariance&                covariance) -> bool
{
  const auto root = covariance.root();
  if (!root)
  {
    return false;
  }
  coefficients = root->solve(coefficients);
  residual     = math::Vector<T, M>{root->solve(residual)};
  return true;
}
} // namespace tracking::filter::unscented

#endif // BBD2E6FE_3013_4517_90CB_A50C00DCAFB3
