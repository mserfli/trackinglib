#ifndef DD2B2494_7486_42BA_84E2_32308E26DBBC
#define DD2B2494_7486_42BA_84E2_32308E26DBBC

#include "base/first_include.h"                           // IWYU pragma: keep
#include "math/linalg/contracts/covariance_matrix_intf.h" // IWYU pragma: keep
#include "math/linalg/square_matrix.h"
#include <initializer_list> // IWYU pragma: keep

namespace tracking
{
namespace math
{

/// \brief Full covariance matrix representation for Kalman filtering
///
/// A covariance matrix represents the uncertainty of a random vector in Kalman filtering.
/// This class provides a standard full matrix representation where all elements are stored.
/// Covariance matrixes are always symmetric and positive semi-definite.
///
/// Key properties:
/// - Symmetric: P[i,j] = P[j,i] for all i,j
/// - Positive semi-definite: x^T*P*x >= 0 for all vectors x
/// - Represents uncertainty in state estimation
///
/// This implementation uses row-major storage for consistency with other matrix types.
/// Direct value constructors enforce symmetry through assertions; FromList checks
/// dimensions and the existing symmetry predicate before invoking a constructor.
///
/// \tparam ValueType_ The atomic data type of internal elements
/// \tparam Size_ Dimension of the square covariance matrix
///
/// \see CovarianceMatrixFactored for UDU factored representation
/// \see SquareMatrix for the base matrix functionality
template <typename ValueType_, sint32 Size_>
class CovarianceMatrixFull
    : public SquareMatrix<ValueType_, Size_, true>
    , public contract::CovarianceMatrixIntf<CovarianceMatrixFull<ValueType_, Size_>>
{
public:
  using BaseSquareMatrix = SquareMatrix<ValueType_, Size_, true>; ///< type of the parent class

  using value_type          = ValueType_;
  using compose_type        = CovarianceMatrixFull;
  static constexpr auto dim = Size_;

  // rule of 5 declarations
  CovarianceMatrixFull()                                                   = default;
  CovarianceMatrixFull(const CovarianceMatrixFull&)                        = default;
  CovarianceMatrixFull(CovarianceMatrixFull&&) noexcept                    = default;
  auto operator=(const CovarianceMatrixFull&) -> CovarianceMatrixFull&     = default;
  auto operator=(CovarianceMatrixFull&&) noexcept -> CovarianceMatrixFull& = default;
  ~CovarianceMatrixFull() override                                         = default;

  /// \brief Creates a CovarianceMatrixFull from a nested initializer list
  ///
  /// This function constructs a full covariance matrix from a nested initializer list.
  ///
  /// \param[in] list Nested initializer list representing the covariance matrix
  /// \return tl::expected containing the full covariance or invalid_initializer_list_row_count,
  ///         invalid_initializer_list_col_count, or matrix_not_symmetric
  /// \note Checks outer rows, then every row width, then symmetry with the existing default tolerance.
  ///       Singular and indefinite symmetric inputs remain supported. This is not a
  ///       positive-definiteness or comprehensive non-finite-number check.
  /// \note noexcept describes exception behavior; construction can still return an error.
  static auto FromList(const std::initializer_list<std::initializer_list<ValueType_>>& list) noexcept
      -> tl::expected<CovarianceMatrixFull, Errors>
  {
    auto baseMatrix = BaseSquareMatrix::FromList(list);
    if (!baseMatrix)
    {
      // propagate the error from the base class
      return tl::unexpected<Errors>{baseMatrix.error()};
    }
    if (!baseMatrix.value().isSymmetric())
    {
      return tl::unexpected<Errors>{Errors::matrix_not_symmetric};
    }
    return CovarianceMatrixFull{std::move(baseMatrix.value())};
  }

  //////////////////////////////////////////////////
  // additional constructors  --->
  /// \brief Construct a new Covariance Matrix Full<ValueType_, Size_> object
  /// \param[in] other A base class object
  explicit CovarianceMatrixFull(const BaseSquareMatrix& other)
      : BaseSquareMatrix{other}
  {
    assert(this->isSymmetric() && "Constructed covariance not symmetric");
  }

  /// \brief Move construct a new Covariance Matrix Full<ValueType_, Size_> object
  /// \param[in] other A base class object
  explicit CovarianceMatrixFull(BaseSquareMatrix&& other) noexcept
      : BaseSquareMatrix{std::move(other)}
  {
    assert(this->isSymmetric() && "Constructed covariance not symmetric");
  }

  /// \brief Construct a new Covariance Matrix Full<ValueType_, Size_> object from a transposed SquareMatrix
  /// \param[in] other A transposed base class object
  explicit CovarianceMatrixFull(const typename BaseSquareMatrix::transpose_type& other)
      : BaseSquareMatrix{other.transpose()}
  {
    assert(this->isSymmetric() && "Constructed covariance not symmetric");
  }

  /// \brief Move construct a new Covariance Matrix Full<ValueType_, Size_> object from a transposed SquareMatrix
  /// \param[in] other A transposed base class object
  explicit CovarianceMatrixFull(typename BaseSquareMatrix::transpose_type&& other) noexcept
      : BaseSquareMatrix{std::move(other).transpose_rvalue()}
  {
    assert(this->isSymmetric() && "Constructed covariance not symmetric");
  }

  /// \brief Construct an Identity matrix
  /// \return CovarianceMatrixFull  Resulting identity matrix
  static auto Identity() -> CovarianceMatrixFull { return CovarianceMatrixFull{BaseSquareMatrix::Identity()}; }

  /// \brief Construct a diagonal covariance matrix
  /// \return CovarianceMatrixFactored
  static auto FromDiagonal(const DiagonalMatrix<ValueType_, Size_>& diag) -> CovarianceMatrixFull;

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

  /// \brief Set internal matrix to the Identity matrix
  void setIdentity() { BaseSquareMatrix::setIdentity(); }

  /// \brief Access operator to the covariance value at (row, col)
  using BaseSquareMatrix::operator();

  /// \brief Creates the "composed" covariance, although no composition is needed
  /// \return const CovarianceMatrixFull&
  auto operator()() const -> const CovarianceMatrixFull& { return *this; }

  /// \brief Calculate the determinant of the covariance matrix.
  ///
  /// \return ValueType_ The determinant of the matrix
  /// \note uses SquareMatrix::determinant
  [[nodiscard]] auto determinant() const -> ValueType_ { return BaseSquareMatrix::determinant(); }

  /// \brief Calculates the matrix inverse using Cholesky decomposition
  ///
  /// Computes the inverse of the covariance matrix using Cholesky decomposition.
  /// This method is numerically stable for positive definite matrixes.
  ///
  /// \return tl::expected containing the inverse matrix on success, or an error code
  /// \return Errors::NotPositiveDefinite if the matrix is not positive definite
  ///
  /// \note Time complexity: O(n^3) where n = Size_
  /// \note The result satisfies: (*this) * result = Identity()
  [[nodiscard]] auto inverse() const -> tl::expected<CovarianceMatrixFull, Errors>;

  /// \brief Compute inverse as full covariance matrix
  ///
  /// Alias for inverse() to match the contract definitions
  ///
  /// \return Full covariance matrix containing the inverse
  [[nodiscard]] auto composed_inverse() const -> tl::expected<compose_type, Errors> { return this->inverse(); }

  /// \brief Compute A*P*A^T in-place (covariance propagation)
  ///
  /// Performs the matrix operation A*P*A^T where P is this covariance matrix.
  /// This operation propagates covariance through a linear transformation A.
  /// The result overwrites the current matrix.
  ///
  /// \tparam IsRowMajor_ Storage layout of the transformation matrix A
  /// \param[in] A Square transformation matrix
  ///
  /// \note This is a key operation in Kalman filter prediction
  /// \note Computed in two stages: AP = A*P is evaluated in full, then only the upper triangle of
  ///       AP*A^T is computed and mirrored into the lower triangle, since the result is symmetric
  /// \note Time complexity: O(n^3) where n = Size_
  // TODO(matthias): optimization - add in-place variants for common ops like apaT to avoid copies
  // improving cache efficiency for small data; beneficial for small n without complexity overhead
  template <bool IsRowMajor_>
  void apaT(const tracking::math::SquareMatrix<ValueType_, Size_, IsRowMajor_>& A);

  /// \brief Compute A*P*A^T (covariance propagation)
  ///
  /// Performs the matrix operation A*P*A^T where P is this covariance matrix.
  /// This operation propagates covariance through a linear transformation A.
  /// Returns a new covariance matrix without modifying this one.
  ///
  /// \tparam IsRowMajor_ Storage layout of the transformation matrix A
  /// \param[in] A Square transformation matrix
  /// \return New covariance matrix containing A*P*A^T
  ///
  /// \note This is a key operation in Kalman filter prediction
  /// \note Time complexity: O(n^3) where n = Size_
  template <bool IsRowMajor_>
  [[nodiscard]] auto apaT(const tracking::math::SquareMatrix<ValueType_, Size_, IsRowMajor_>& A) const -> CovarianceMatrixFull;

  /// \brief Rank-1 update: P ± c*x*x^T
  ///
  /// Performs a rank-1 update of the covariance matrix: P = P + c*x*x^T
  /// where c is a scalar and x is a vector. This operation is fundamental
  /// to sequential Kalman filter measurement updates.
  ///
  /// When c > 0: rank-1 update (increases uncertainty)
  /// When c < 0: rank-1 downdate (decreases uncertainty)
  ///
  /// \param[in] c Scalar multiplier (positive for update, negative for downdate)
  /// \param[in] x Update vector defining the outer product x*x^T
  ///
  /// \note Part of the covariance contract shared with CovarianceMatrixFactored, allowing
  ///       policy-independent sequential measurement updates
  /// \note Only the upper triangle is computed and mirrored into the lower triangle
  ///       (the result is symmetric by construction)
  /// \note Time complexity: O(n^2) where n = Size_
  void rank1Update(const ValueType_ c, const Vector<ValueType_, Size_>& x);

  /// \brief Set diagonal variance element and clear correlations
  ///
  /// Sets the variance (diagonal element) at position (idx, idx) to the given value
  /// and clears all off-diagonal correlations involving this state variable.
  /// This effectively makes the idx-th state variable uncorrelated with others.
  ///
  /// \param[in] idx Zero-based index of the state variable (0 <= idx < Size_)
  /// \param[in] val New variance value (must be positive)
  ///
  /// \note This operation modifies both the diagonal and off-diagonal elements
  /// \note Commonly used to reinitialize uncertainty for specific state components
  void setVariance(const sint32 idx, const ValueType_ val);
};

} // namespace math
} // namespace tracking

#endif // DD2B2494_7486_42BA_84E2_32308E26DBBC
