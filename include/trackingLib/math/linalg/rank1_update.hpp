#ifndef B84C34EE_5B17_49CF_8DC1_3BCF45A59A20
#define B84C34EE_5B17_49CF_8DC1_3BCF45A59A20

#include "math/linalg/rank1_update.h"

#include "math/analysis/functions.h"
#include "math/linalg/diagonal_matrix.hpp"   // IWYU pragma: keep
#include "math/linalg/triangular_matrix.hpp" // IWYU pragma: keep
#include "math/linalg/vector.hpp"            // IWYU pragma: keep
#include <cmath>
#include <limits>

namespace tracking
{
namespace math
{

namespace detail
{
/// \brief Shared upper rank-one recurrence, with legacy or checked pivot handling.
/// \tparam Checked Select validation rather than legacy clamping.
/// \tparam T Scalar.
/// \tparam N Dimension.
/// \tparam RowMajor Storage layout.
/// \param[in,out] u Upper factor candidate.
/// \param[in,out] d Diagonal candidate.
/// \param[in,out] report Diagnostics.
/// \param[in] c Signed weight.
/// \param[in] x Update column.
/// \param[in] options Recovery limits.
template <bool Checked, typename T, sint32 N, bool RowMajor>
auto upperRankOne(TriangularMatrix<T, N, false, RowMajor>& u,
                  DiagonalMatrix<T, N>&                    d,
                  NumericalReport<T>&                      report,
                  T                                        c,
                  Vector<T, N>                             x,
                  const NumericalOptions<T>&               options) -> tl::expected<void, Errors>
{
  if (c == 0)
  {
    return {};
  }
  const T sign = (c > 0) ? +1 : -1;
  c            = c * sign;
  for (int j = N - 1; j >= 0; --j)
  {
    const T djj   = d.at_unsafe(j);
    const T ujx   = x.at_unsafe(j);
    T       gamma = djj + sign * c * pow<2>(ujx);
    if constexpr (Checked)
    {
      auto status =
          checkedPivot(gamma, report, std::abs(djj) + std::abs(c * pow<2>(ujx)), N, j, NumericalStage::rank_update, options);
      if (!status)
      {
        return status;
      }
    }
    else
    {
      gamma = std::max(gamma, std::numeric_limits<T>::epsilon());
    }
    d.at_unsafe(j) = gamma;
    const T beta   = c / gamma;
    const T eta    = beta * ujx;
    for (int i = 0; i < j; ++i)
    {
      const T uij = u.at_unsafe(i, j);
      x.at_unsafe(i) -= uij * ujx;
      u.at_unsafe(i, j) += sign * eta * x.at_unsafe(i);
      if constexpr (Checked)
      {
        if (!std::isfinite(u.at_unsafe(i, j)) || !std::isfinite(x.at_unsafe(i)))
        {
          return report.reject(NumericalStage::rank_update, Errors::nonfinite_arithmetic);
        }
      }
    }
    c = beta * djj;
    if constexpr (Checked)
    {
      if (!std::isfinite(c))
      {
        return report.reject(NumericalStage::rank_update, Errors::nonfinite_arithmetic);
      }
    }
  }
  return {};
}
} // namespace detail

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
inline void Rank1Update<ValueType_, Size_, IsRowMajor_>::run(TriangularMatrix<ValueType_, Size_, false, IsRowMajor_>& u,
                                                             DiagonalMatrix<ValueType_, Size_>&                       d,
                                                             ValueType_                                               c,
                                                             Vector<ValueType_, Size_>                                x)
{
  NumericalReport<ValueType_> report{};
  static_cast<void>(detail::upperRankOne<false>(u, d, report, c, x, NumericalOptions<ValueType_>{}));
}

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
auto Rank1Update<ValueType_, Size_, IsRowMajor_>::run_checked(TriangularMatrix<ValueType_, Size_, false, IsRowMajor_>& u,
                                                              DiagonalMatrix<ValueType_, Size_>&                       d,
                                                              NumericalReport<ValueType_>&                             report,
                                                              ValueType_                                               c,
                                                              Vector<ValueType_, Size_>                                x,
                                                              const NumericalOptions<ValueType_>&                      options)
    -> tl::expected<void, Errors>
{
  if (!detail::validOptions(options))
  {
    return report.reject(NumericalStage::rank_update, Errors::invalid_numerical_policy);
  }
  if (!std::isfinite(c))
  {
    return report.reject(NumericalStage::rank_update, Errors::nonfinite_input);
  }
  for (sint32 i = 0; i < Size_; ++i)
  {
    if (!std::isfinite(d.at_unsafe(i)) || !std::isfinite(x.at_unsafe(i)))
    {
      return report.reject(NumericalStage::rank_update, Errors::nonfinite_input);
    }
    if (d.at_unsafe(i) <= ValueType_{0})
    {
      return report.reject(NumericalStage::rank_update, Errors::matrix_not_positive_definite);
    }
    if (u.at_unsafe(i, i) != ValueType_{1})
    {
      return report.reject(NumericalStage::rank_update, Errors::matrix_not_unit_upper_triangular);
    }
    for (sint32 j = i; j < Size_; ++j)
    {
      if (!std::isfinite(u.at_unsafe(i, j)))
      {
        return report.reject(NumericalStage::rank_update, Errors::nonfinite_input);
      }
    }
  }
  auto candidateU = u;
  auto candidateD = d;
  auto status     = detail::upperRankOne<true>(candidateU, candidateD, report, c, x, options);
  if (!status)
  {
    if (status.error() == Errors::matrix_not_positive_definite)
    {
      return report.reject(NumericalStage::rank_update, Errors::signed_downdate_failed);
    }
    return status;
  }
  u                = candidateU;
  d                = candidateD;
  report.committed = true;
  return {};
}

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
inline void Rank1Update<ValueType_, Size_, IsRowMajor_>::run(TriangularMatrix<ValueType_, Size_, true, IsRowMajor_>& l,
                                                             DiagonalMatrix<ValueType_, Size_>&                      d,
                                                             ValueType_                                              c,
                                                             Vector<ValueType_, Size_>                               x)
{
  // Methods for Modifying Matrix Factorizations in Mathematics of Computation
  // Gill, Golub, Murray and Saunders (1974)
  //
  // http://stanford.edu/group/SOL/papers/ggms74.pdf

  x *= sqrt(abs(c));
  c = (c > 0) ? static_cast<ValueType_>(1.0) : -static_cast<ValueType_>(1.0);

  ValueType_ dj_{};
  ValueType_ c_{};
  ValueType_ beta{};

  if (c > 0)
  {
    ValueType_ p{};
    c_ = static_cast<ValueType_>(1.0);
    for (auto j = 0; j < Size_; ++j)
    {
      p              = x.at_unsafe(j);
      dj_            = std::max(d.at_unsafe(j), std::numeric_limits<ValueType_>::epsilon());
      c              = c_ + pow<2>(p) / dj_;
      d.at_unsafe(j) = dj_ * c / c_;
      beta           = p / (dj_ * c);
      for (auto r = j + 1; r < Size_; ++r)
      {
        x.at_unsafe(r) -= p * l.at_unsafe(r, j);
        l.at_unsafe(r, j) += beta * x.at_unsafe(r);
      }
      c_ = c;
    }
  }
  else
  {
    const auto  l_{l};
    decltype(x) p    = Vector<ValueType_, Size_>{l.solve(x)};
    const auto  dinv = static_cast<const DiagonalMatrix<ValueType_, Size_>&>(d).inverse();
    // ensure PSD
    c_ = std::max(1 - (p.transpose() * (dinv * p)).at_unsafe(0, 0), std::numeric_limits<ValueType_>::epsilon());
    for (auto j = Size_ - 1; j >= 0; --j)
    {
      dj_            = std::max(d.at_unsafe(j), std::numeric_limits<ValueType_>::epsilon());
      c              = c_ + pow<2>(p.at_unsafe(j)) / dj_;
      d.at_unsafe(j) = dj_ * c_ / c;
      beta           = -p.at_unsafe(j) / (dj_ * c_);
      x.at_unsafe(j) = p.at_unsafe(j);
      for (auto r = j + 1; r < Size_; ++r)
      {
        l.at_unsafe(r, j) += beta * x.at_unsafe(r);
        x.at_unsafe(r) += p.at_unsafe(j) * l_.at_unsafe(r, j);
      }
      c_ = c;
    }
  }
}

} // namespace math
} // namespace tracking

#endif // B84C34EE_5B17_49CF_8DC1_3BCF45A59A20
