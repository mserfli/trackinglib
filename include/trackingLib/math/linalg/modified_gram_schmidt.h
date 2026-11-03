#ifndef EAB4F7E8_4154_4054_AA4E_CFE8C4C007EA
#define EAB4F7E8_4154_4054_AA4E_CFE8C4C007EA

#include "base/first_include.h" // IWYU pragma: keep
#include "math/linalg/numerical_policy.h"

namespace tracking
{
namespace math
{

template <typename ValueType_, sint32 Rows_, sint32 Cols_, bool IsRowMajor_>
class Matrix;

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
class SquareMatrix;

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
class TriangularMatrix;

template <typename ValueType_, sint32 Size_>
class DiagonalMatrix;


/// \brief Modified Gram-Schmidt orthogonalization for UDU factorization
///
/// This class implements Catherine Thornton's modified weighted Gram-Schmidt
/// algorithm for computing UDU factorizations in Kalman filtering applications.
/// The algorithm is specifically designed for numerical stability when dealing
/// with covariance matrix updates and predictions.
///
/// The Modified Gram-Schmidt process orthogonalizes the columns of a matrix
/// while maintaining the UDU factorization structure. This is crucial for:
/// - Time propagation (prediction) in Kalman filters
/// - Maintaining numerical stability with ill-conditioned matrixes
/// - Efficient computation of matrix square roots in factored form
///
/// The algorithm processes columns from right to left, ensuring that the
/// resulting U matrix is unit upper triangular and D is diagonal, such that
/// A = U*D*U' for the original matrix A.
///
/// \tparam ValueType_ The atomic data type of internal elements
/// \tparam Size_ Matrix dimension (compile-time constant)
///
/// \note Based on Thornton (1976) and Grewal & Andrews (2014)
/// \note Specifically designed for Kalman filter covariance propagation
/// \note Maintains numerical stability through weighted orthogonalization
/// \see CovarianceMatrixFactored for UDU factorization usage
/// \see Rank1Update for rank-1 modifications to factorizations
template <typename ValueType_, sint32 Size_>
class ModifiedGramSchmidt
{
public:
  /// \brief Computes UDU factorization of Phi matrix
  ///
  /// Performs modified Gram-Schmidt orthogonalization to compute the UDU
  /// factorization of the transition matrix Phi. This is used for time
  /// propagation in Kalman filtering where the covariance evolves as
  /// P_k = Phi * P_{k-1} * Phi'.
  ///
  /// The algorithm transforms Phi into U*D*U' form where U is unit upper
  /// triangular and D is diagonal, representing the square root factorization
  /// of Phi * P_{k-1} * Phi'.
  ///
  /// \param[in,out] u Unit upper triangular matrix U (output)
  /// \param[in,out] d Diagonal matrix D (output)
  /// \param[in] Phi State transition matrix (input)
  ///
  /// \note Phi must be row-major (IsRowMajor_ = true)
  /// \note u is initialized to identity and modified in-place
  /// \note Diagonal elements are clipped to prevent numerical instability
  static void run(TriangularMatrix<ValueType_, Size_, false, true>& u,
                  DiagonalMatrix<ValueType_, Size_>&                d,
                  const SquareMatrix<ValueType_, Size_, true>&      Phi);

  /// \brief Computes UDU factorization with process noise
  ///
  /// Performs modified Gram-Schmidt orthogonalization for the complete
  /// Kalman filter prediction step, including both state transition and
  /// process noise contributions. The covariance update becomes:
  /// P_k = Phi * P_{k-1} * Phi' + G * Q * G'.
  ///
  /// This combines the transition matrix Phi with the process noise matrix
  /// G and diagonal noise covariance Q into a single UDU factorization.
  ///
  /// \tparam SizeQ_ Dimension of process noise (compile-time constant)
  /// \param[in,out] u Unit upper triangular matrix U (output)
  /// \param[in,out] d Diagonal matrix D (output)
  /// \param[in] Phi State transition matrix
  /// \param[in] G Process noise coupling matrix
  /// \param[in] Q Diagonal process noise covariance matrix
  ///
  /// \note All matrixes must be row-major (IsRowMajor_ = true)
  /// \note u is initialized to identity and modified in-place
  /// \note Diagonal elements are clipped to ensure positive semi-definiteness
  template <sint32 SizeQ_>
  static void run(TriangularMatrix<ValueType_, Size_, false, true>& u,
                  DiagonalMatrix<ValueType_, Size_>&                d,
                  const SquareMatrix<ValueType_, Size_, true>&      Phi,
                  const Matrix<ValueType_, Size_, SizeQ_, true>&    G,
                  const DiagonalMatrix<ValueType_, SizeQ_>&         Q);

  /// \brief Factor positive weighted columns before applying signed negative columns.
  /// \tparam Columns Number of columns.
  /// \param[out] u Unit upper output, unchanged on failure.
  /// \param[out] d Diagonal output, unchanged on failure.
  /// \param[in,out] report Mandatory diagnostic accumulator.
  /// \param[in] columns Deviation or noise columns.
  /// \param[in] weights Signed column weights.
  /// \param[in] options Recovery policy.
  /// \param[in] semidefinite Allow exact zero noise pivots (negative weights disallowed).
  template <sint32 Columns>
  static auto run_checked(TriangularMatrix<ValueType_, Size_, false, true>& u,
                          DiagonalMatrix<ValueType_, Size_>&                d,
                          NumericalReport<ValueType_>&                      report,
                          const Matrix<ValueType_, Size_, Columns, true>&   columns,
                          const DiagonalMatrix<ValueType_, Columns>&        weights,
                          const NumericalOptions<ValueType_>&               options      = {},
                          bool                                              semidefinite = false) -> tl::expected<void, Errors>;

  /// \brief Contract to restrict usage on floating-point value types
  static_assert(std::is_floating_point_v<ValueType_>, "ModifiedGramSchmidt requires floating-point value types");
};

} // namespace math
} // namespace tracking

#endif // EAB4F7E8_4154_4054_AA4E_CFE8C4C007EA
