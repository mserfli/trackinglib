#ifndef F9044FD7_A3A8_43F4_BDD6_F43011384722
#define F9044FD7_A3A8_43F4_BDD6_F43011384722

#include "base/first_include.h"                           // IWYU pragma: keep
#include "math/linalg/contracts/covariance_matrix_intf.h" // IWYU pragma: keep
#include "math/linalg/numerical_policy.h"
#include <initializer_list>

namespace tracking
{
namespace math
{

template <typename ValueType_, sint32 Rows_, sint32 Cols_, bool IsRowMajor_>
class Matrix;

template <typename ValueType_, sint32 Size_>
class DiagonalMatrix;

template <typename ValueType_, sint32 Size_, bool IsRowMajor_>
class SquareMatrix;

template <typename ValueType_, sint32 Size_, bool IsLower_, bool IsRowMajor_>
class TriangularMatrix;

template <typename ValueType_, sint32 Size_>
class Vector;

template <typename ValueType_, sint32 Size_>
class CovarianceMatrixFull;

/// \brief UDU factored covariance matrix for numerical stability
///
/// This class implements the UDU^T factorization of covariance matrixes, where
/// P = U*D*U^T. Here U is a unit upper triangular matrix (diagonal elements = 1)
/// and D is a diagonal matrix containing the diagonal elements of the factorization.
///
/// UDU factorization provides superior numerical stability compared to full matrix
/// representations, especially for ill-conditioned covariance matrixes. This is
/// particularly important in Kalman filtering where covariance matrixes can become
/// near-singular over time.
///
/// Key algorithms implemented:
/// - Thornton update: P = Φ*P*Φ^T + G*Q*G^T (prediction step)
/// - Agee-Turner rank-1 update: P = P ± x*x^T (measurement updates)
///
/// The factorization maintains the symmetry and positive semi-definiteness of
/// the covariance matrix while avoiding matrix inversion operations.
///
/// \tparam ValueType_ The atomic data type of internal elements
/// \tparam Size_ Dimension of the square covariance matrix
///
/// \see CovarianceMatrixFull for standard matrix representation
/// \see Thornton, C. L. "Triangular Covariance Factorizations for Kalman Filtering"
/// \see Bierman, G. J. "Factorization Methods for Discrete Sequential Estimation"
///
/// \note Based on academic publications by Thornton, Bierman, and D'Souza
template <typename ValueType_, sint32 Size_>
class CovarianceMatrixFactored: public contract::CovarianceMatrixIntf<CovarianceMatrixFactored<ValueType_, Size_>>
{
public:
  using value_type          = ValueType_;
  using compose_type        = CovarianceMatrixFull<ValueType_, Size_>;
  static constexpr auto dim = Size_;

  // rule of 5 declarations
  CovarianceMatrixFactored()                                                       = default;
  CovarianceMatrixFactored(const CovarianceMatrixFactored&)                        = default;
  CovarianceMatrixFactored(CovarianceMatrixFactored&&) noexcept                    = default;
  auto operator=(const CovarianceMatrixFactored&) -> CovarianceMatrixFactored&     = default;
  auto operator=(CovarianceMatrixFactored&&) noexcept -> CovarianceMatrixFactored& = default;
  virtual ~CovarianceMatrixFactored()                                              = default;

  /// \brief Creates a CovarianceMatrixFactored from separate U and D initializer lists
  ///
  /// This function constructs a factored covariance matrix from separate initializer lists
  /// for the upper triangular U matrix and diagonal D matrix components.
  ///
  /// \param[in] u Nested initializer list for the upper triangular U matrix
  /// \param[in] d Flat initializer list for the diagonal D matrix
  /// \return tl::expected containing the factored covariance or the first failing error:
  ///         invalid_initializer_list_row_count, invalid_initializer_list_col_count,
  ///         invalid_initializer_list_size, matrix_not_unit_upper_triangular, or matrix_not_positive_definite
  /// \note Checks U dimensions, D length, unit U diagonal, then strictly positive D.
  ///       The lower triangle of U is ignored. Explicit D values are never clamped.
  /// \note The existing predicates/tolerances are preserved; no comprehensive NaN/Inf rejection is added.
  ///       noexcept describes exception behavior, not general numeric-input validation or construction success.
  static auto FromList(const std::initializer_list<std::initializer_list<ValueType_>>& u,
                       const std::initializer_list<ValueType_>& d) noexcept -> tl::expected<CovarianceMatrixFactored, Errors>;

  //////////////////////////////////////////////////
  // additional constructors  --->
  /// \brief Construct a new Covariance Matrix Factored object
  /// \param[in] u   Unit upper triangular matrix
  /// \param[in] d   Diagonal matrix
  explicit CovarianceMatrixFactored(const TriangularMatrix<ValueType_, Size_, false, true>& u,
                                    const DiagonalMatrix<ValueType_, Size_>&                d) noexcept;

  /// \brief Construct an Identity matrix
  /// \return CovarianceMatrixFactored
  static auto Identity() -> CovarianceMatrixFactored;

  /// \brief Construct a diagonal covariance matrix
  /// \param[in] diag  Diagonal matrix
  /// \return CovarianceMatrixFactored
  static auto FromDiagonal(const DiagonalMatrix<ValueType_, Size_>& diag) -> CovarianceMatrixFactored;

  // <---

  /// \brief Factor signed columns into a proper stored covariance atomically.
  /// \tparam Columns Number of deviation/noise columns.
  /// \param[in,out] report Mandatory diagnostics.
  /// \param[in] columns Deviation/noise columns.
  /// \param[in] weights Signed weights.
  /// \param[in] options Recovery limits.
  template <sint32 Columns>
  auto assignWeighted_checked(NumericalReport<ValueType_>&                    report,
                              const Matrix<ValueType_, Size_, Columns, true>& columns,
                              const DiagonalMatrix<ValueType_, Columns>&      weights,
                              const NumericalOptions<ValueType_>&             options = {}) -> tl::expected<void, Errors>;

  /// \brief Modify a proper stored covariance by a signed rank-one column atomically.
  /// \param[in,out] report Mandatory diagnostics.
  /// \param[in] weight Signed update coefficient.
  /// \param[in] column Update column.
  /// \param[in] options Recovery limits.
  auto rank1Update_checked(NumericalReport<ValueType_>&        report,
                           ValueType_                          weight,
                           const Vector<ValueType_, Size_>&    column,
                           const NumericalOptions<ValueType_>& options = {}) -> tl::expected<void, Errors>;

  /// \brief Set Identity covariance
  void setIdentity();

  /// \brief Access operator to the covariance value at (row, col)
  /// \param[in,out] row  The specified row
  /// \param[in,out] col  The specified column
  /// \return tl::expected<value_type, Errors>   either the value at (row,col) or an Error descriptor
  auto operator()(sint32 row, sint32 col) const -> tl::expected<value_type, Errors>;

  /// \brief Creates the composed covariance
  /// \return compose_type
  auto operator()() const -> compose_type;

  /// \brief Access operator to the triangular matrix U
  /// \return const reference to the internal triangular matrix U
  [[nodiscard]] auto U() const -> const TriangularMatrix<ValueType_, Size_, false, true>& { return _u; }

  /// \brief Access operator to the diagonal matrix D
  /// \return const reference to the internal diagonal matrix D
  [[nodiscard]] auto D() const -> const DiagonalMatrix<ValueType_, Size_>& { return _d; }

  /// \brief Calculate the trace of the square matrix.
  ///
  /// Computes the sum of all diagonal elements of the matrix.
  /// The trace is defined as the sum of elements A_ii for i = 1 to n.
  ///
  /// \return ValueType_ The trace of the matrix(sum of diagonal elements)
  [[nodiscard]] auto trace() const -> ValueType_;

  /// \brief Calculate the determinant of the covariance matrix.
  ///
  /// Computes the determinant as the product of the diagonal elements.
  ///     det(cov) = det(U)*det(D)*det(U') = det(D)
  ///
  /// \return ValueType_ The determinant of the matrix
  /// \note Time complexity: O(n) where n is the matrix dimension
  /// \note For singular matrixes, the determinant will be zero or very close to zero
  [[nodiscard]] auto determinant() const -> ValueType_ { return _d.determinant(); }

  /// \brief Compute inverse in factored form
  ///
  /// Calculates the inverse of the covariance matrix while maintaining
  /// the UDU factorization. This is more numerically stable than
  /// inverting the composed full matrix.
  ///
  /// \return tl::expected containing the inverse in factored form on success
  /// \return Errors::NotPositiveDefinite if the matrix is singular or near-singular
  ///
  /// \note Time complexity: O(n^3) where n = Size_
  /// \note More stable than full matrix inversion for ill-conditioned covariances
  [[nodiscard]] auto inverse() const -> tl::expected<CovarianceMatrixFactored, Errors>;

  /// \brief Compute inverse as full covariance matrix
  ///
  /// Calculates the inverse and returns it as a full covariance matrix.
  /// This composes the inverse of UDU factorization into a full matrix.
  ///
  /// \return Full covariance matrix containing the inverse
  ///
  /// \note Time complexity: O(n^3) where n = Size_
  [[nodiscard]] auto composed_inverse() const -> tl::expected<compose_type, Errors>;

  /// \brief Compute A*P*A^T in-place (factored covariance propagation)
  ///
  /// Performs the matrix operation A*P*A^T where P is this factored covariance matrix.
  /// The operation is performed in-place, overwriting the current matrix.
  /// This maintains the UDU factorization throughout the computation.
  ///
  /// \tparam IsRowMajor_ Storage layout of the transformation matrix A
  /// \param[in] A Square transformation matrix
  ///
  /// \note Used for coordinate transformations in factored Kalman filters
  /// \note Maintains numerical stability of the UDU representation
  template <bool IsRowMajor_>
  void apaT(const SquareMatrix<ValueType_, Size_, IsRowMajor_>& A);

  /// \brief Compute A*P*A^T (factored covariance propagation)
  ///
  /// Performs the matrix operation A*P*A^T where P is this factored covariance matrix.
  /// Returns a new factored covariance matrix without modifying this one.
  ///
  /// \tparam IsRowMajor_ Storage layout of the transformation matrix A
  /// \param[in] A Square transformation matrix
  /// \return New factored covariance matrix containing A*P*A^T
  ///
  /// \note Used for coordinate transformations in factored Kalman filters
  /// \note Maintains numerical stability of the UDU representation
  template <bool IsRowMajor_>
  [[nodiscard]] auto apaT(const SquareMatrix<ValueType_, Size_, IsRowMajor_>& A) const -> CovarianceMatrixFactored;

  /// \brief Thornton update: Φ*P*Φ^T + G*Q*G^T (Kalman prediction)
  ///
  /// Implements Thornton's algorithm for updating the factored covariance matrix
  /// during the Kalman filter prediction step. This computes:
  /// P_{k+1} = Φ*P_k*Φ^T + G*Q*G^T
  ///
  /// Where:
  /// - Φ is the state transition matrix
  /// - P_k is the current covariance (this matrix)
  /// - G is the process noise coupling matrix
  /// - Q is the diagonal process noise covariance
  ///
  /// The algorithm maintains the UDU factorization throughout the computation,
  /// providing better numerical stability than full matrix operations.
  ///
  /// \tparam SizeQ_ Dimension of the process noise
  /// \param[in] Phi State transition matrix (Size_ x Size_)
  /// \param[in] G Process noise coupling matrix (Size_ x SizeQ_)
  /// \param[in] Q Diagonal process noise covariance (SizeQ_ x SizeQ_)
  ///
  /// \note This is the primary prediction update in factored Kalman filters
  /// \note Time complexity: O(n^2) where n = Size_
  /// \note Numerically stable for ill-conditioned matrixes
  ///
  /// \see Thornton, C. L. "Triangular Covariance Factorizations for Kalman Filtering"
  template <sint32 SizeQ_>
  void thornton(const SquareMatrix<ValueType_, Size_, true>&   Phi,
                const Matrix<ValueType_, Size_, SizeQ_, true>& G,
                const DiagonalMatrix<ValueType_, SizeQ_>&      Q);

  /// \brief Agee-Turner rank-1 update: P ± x*x^T
  ///
  /// Performs a rank-1 update of the covariance matrix: P = P + c*x*x^T
  /// where c is a scalar and x is a vector. This operation is fundamental
  /// to Kalman filter measurement updates.
  ///
  /// When c > 0: rank-1 update (increases uncertainty)
  /// When c < 0: rank-1 downdate (decreases uncertainty)
  ///
  /// The algorithm maintains the UDU factorization and is numerically stable.
  ///
  /// \param[in] c Scalar multiplier (positive for update, negative for downdate)
  /// \param[in] x Update vector defining the outer product x*x^T
  ///
  /// \note Used in Kalman measurement updates and Joseph stabilized updates
  /// \note Maintains positive semi-definiteness when c >= -1/λ_min where λ_min is the smallest eigenvalue
  /// \note Time complexity: O(n^2) where n = Size_
  ///
  /// \see Agee, W. H. and Turner, R. C. "Triangular Decomposition of a Positive Definite Matrix Plus a Symmetric Dyad"
  void rank1Update(const ValueType_ c, const Vector<ValueType_, Size_>& x);

  /// \brief Set the variance at (idx,idx) and clears any correlations
  /// \param[in] idx  Index in diagonal matrix
  /// \param[in] val  The value to be set
  void setVariance(const sint32 idx, const ValueType_ val);

  /// \brief Fill the covariance with first N=SrcCount rows and cols of the other covariance
  /// \tparam SrcSize   Size of the other covariance
  /// \tparam SrcCount  Count rows/cols to copy from other
  /// \param[in] other  The other matrix to copy from
  template <sint32 SrcSize_, sint32 SrcCount_>
  void fill(const CovarianceMatrixFactored<ValueType_, SrcSize_>& other);

  /// \brief Set the Diagonal matrix element to given value
  /// \param[in] idx  Index in diagonal matrix
  /// \param[in] val  The value to be set
  void D(const sint32 idx, const ValueType_ val);

  /// \brief Check if the matrix is symmetric.
  ///
  /// The factored covariance is symmetric by design.
  ///
  /// \return always true
  [[nodiscard]] auto isSymmetric() const -> bool { return true; }

  /// \brief Check if the matrix matrix is positive definite.
  ///
  /// Tests whether all eigenvalues of the matrix are non-negative.
  /// A positive definite matrix satisfies x^T * A * x > 0 for all non-zero vectors x.
  ///
  /// \return true if the matrix is positive definite, false otherwise
  [[nodiscard]] auto isPositiveDefinite() const noexcept -> bool { return _d.isPositiveDefinite(); }

  /// \brief Checks if the matrix is positive semi-definite.
  ///
  /// Tests whether all eigenvalues of the matrix are non-negative.
  /// A positive semi-definite matrix satisfies x^T * A * x >= 0 for all non-zero vectors x.
  ///
  /// This is a key property for covariance matrixes in statistics and machine learning.
  ///
  /// \return true if the matrix is positive semi-definite, false otherwise
  [[nodiscard]] auto isPositiveSemiDefinite() const -> bool { return _d.isPositiveSemiDefinite(); }

  //////////////////////////////////////////////////
  // unsafe access operators  --->
  /// \brief Unsafe element read-only access
  /// \param[in] row  row of the element to read
  /// \param[in] col  column of the element to read
  /// \return ValueType_   the value at (row,col)
  [[nodiscard]] auto at_unsafe(sint32 row, sint32 col) const -> ValueType_;
  /// <---

  // clang-format off
TEST_REMOVE_PRIVATE:
  ; // workaround for correct indentation
  // clang-format on

  TriangularMatrix<ValueType_, Size_, false, true> _u{};
  DiagonalMatrix<ValueType_, Size_>                _d;
};

} // namespace math
} // namespace tracking

#endif // F9044FD7_A3A8_43F4_BDD6_F43011384722
