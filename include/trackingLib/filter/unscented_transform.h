#ifndef E1150CE4_B354_40F7_AE66_488270200DFA
#define E1150CE4_B354_40F7_AE66_488270200DFA

#include "base/first_include.h" // IWYU pragma: keep
#include "math/linalg/diagonal_matrix.h"
#include "math/linalg/errors.h"
#include "math/linalg/matrix.h"
#include "math/linalg/vector.h"
#include <array>

namespace tracking
{
namespace filter
{
namespace unscented
{
/// \brief Transform settings, validated at the actual (possibly augmented) dimension.
/// \tparam T Floating point scalar.
template <typename T>
struct Settings
{
  T alpha{1};
  T beta{2};
  T kappa{0};
};
/// \brief Validated immutable mean/covariance weights; negative central covariance weights are supported.
///
/// Julier and Uhlmann (1997, section 3.1, equations 12–14) use one weight set for both moments. For
/// sampling dimension n, the central weight is kappa/(n + kappa) and each other weight is 1/[2(n + kappa)].
/// This class implements the scaled rule of Wan and van der Merwe (2000, section 3, equation 15).
/// With s = alpha^2 (n + kappa), the central mean weight is 1 - n/s, the central covariance weight
/// adds 1 - alpha^2 + beta, and each other point has weight 1/(2s) for both moments.
/// Setting alpha = 1 and beta = 0 recovers the 1997 weights for the same kappa. The library defaults
/// alpha = 1, beta = 2, kappa = 0 give central mean and covariance weights of 0 and 2, respectively.
///
/// \see [Julier and Uhlmann, A New Extension of the Kalman Filter to Nonlinear Systems (1997)](https://www.robots.ox.ac.uk/~cvrg/hilary2003/Julier1997_SPIE_KF.pdf#page=6)
/// \see [Wan and van der Merwe, The Unscented Kalman Filter for Nonlinear Estimation (2000)](https://groups.seas.harvard.edu/courses/cs281/papers/unscented.pdf)
/// \tparam T Floating point scalar.
/// \tparam SamplingDimension Actual transform dimension, including zero-variance augmented columns.
template <typename T, sint32 SamplingDimension>
class Weights
{
public:
  static_assert(SamplingDimension > 0, "Transform dimension must be positive");
  /// \brief Validate settings and every resulting arithmetic value.
  /// \param[in] settings Transform parameters.
  static auto TryCreate(const Settings<T>& settings = {}) -> tl::expected<Weights, math::Errors>;
  /// \brief Scaling n+lambda, before its square root.
  [[nodiscard]] auto scale() const -> T;
  /// \brief Weight for a mean column.
  /// \param[in] index Sigma column (zero is the central column).
  [[nodiscard]] auto mean(sint32 index) const -> T;
  /// \brief Weight for a covariance column.
  /// \param[in] index Sigma column (zero is the central column).
  [[nodiscard]] auto covariance(sint32 index) const -> T;
  /// \brief Covariance weights in existing diagonal storage.
  [[nodiscard]] auto diagonal() const -> math::DiagonalMatrix<T, 2 * SamplingDimension + 1>;

private:
  Weights() = default;
  T _scale{};
  T _meanCentral{};
  T _covarianceCentral{};
  T _other{};
};
/// \brief Fixed sigma point set with the central point followed by positive and negative root columns.
/// \tparam T Scalar.
/// \tparam ValueDimension Output dimension.
/// \tparam SamplingDimension Transform dimension.
template <typename T, sint32 ValueDimension, sint32 SamplingDimension>
using SigmaPointSet = math::Matrix<T, ValueDimension, 2 * SamplingDimension + 1, true>;

/// \brief Centered vectors corresponding to sigma points.
/// \tparam T Scalar type.
/// \tparam ValueDimension Number of components in each vector.
/// \tparam SamplingDimension Dimension of the sampled distribution.
template <typename T, sint32 ValueDimension, sint32 SamplingDimension>
using SigmaPointDeviations = SigmaPointSet<T, ValueDimension, SamplingDimension>;

/// \brief Generate sigma points without state mutation; zero root columns remain duplicated.
/// \tparam T Scalar.
/// \tparam SamplingDimension Transform dimension.
/// \param[out] output Sigma point set, unchanged on failure.
/// \param[in] mean Nominal joint state.
/// \param[in] root Upper covariance square root L satisfying L L-transpose = P.
/// \param[in] weights SamplingDimension-validated weights.
template <typename T, sint32 SamplingDimension>
auto SigmaPointsFromCovarianceRoot(SigmaPointSet<T, SamplingDimension, SamplingDimension>&            output,
                                   const math::Vector<T, SamplingDimension>&                          mean,
                                   const math::Matrix<T, SamplingDimension, SamplingDimension, true>& root,
                                   const Weights<T, SamplingDimension>&                               weights) -> bool;
/// \brief Generate a state sigma point set from a proper full or factored moment prior.
/// \tparam T Scalar.
/// \tparam SamplingDimension Physical state dimension.
/// \tparam Covariance Existing covariance storage type.
/// \param[out] output Sigma point set.
/// \param[in] mean Physical state, with unwrapped headings and signed speed.
/// \param[in] covariance State covariance.
/// \param[in] weights SamplingDimension-validated weights.
template <typename T, sint32 SamplingDimension, typename Covariance>
auto SigmaPointsFromCovariance(SigmaPointSet<T, SamplingDimension, SamplingDimension>& output,
                               const math::Vector<T, SamplingDimension>&               mean,
                               const Covariance&                                       covariance,
                               const Weights<T, SamplingDimension>&                    weights) -> bool;

/// \brief Compute local-chart means and deviations; only concrete observation angles are marked.
/// \tparam T Scalar.
/// \tparam ValueDimension Transformed dimension.
/// \tparam SamplingDimension Original transform dimension.
/// \param[out] mean Mean, unchanged on failure.
/// \param[out] deviations Wrapped observation or ordinary state deviations, unchanged on failure.
/// \param[in] points Transformed sigma point set.
/// \param[in] weights Transform weights.
/// \param[in] angular Per-row concrete-observation angle flags; state headings remain unwrapped.
/// \note All angular points and the weighted mean must lie strictly within pi/2 of the central anchor.
template <typename T, sint32 ValueDimension, sint32 SamplingDimension>
auto MeanAndDeviations(math::Vector<T, ValueDimension>&                                  mean,
                       SigmaPointDeviations<T, ValueDimension, SamplingDimension>&       deviations,
                       const SigmaPointSet<T, ValueDimension, SamplingDimension>&        points,
                       const Weights<T, SamplingDimension>&                              weights,
                       const std::array<bool, static_cast<std::size_t>(ValueDimension)>& angular = {}) -> bool;
/// \brief Rectangular weighted moment, usable for covariance, cross covariance and residuals.
/// \tparam T Scalar.
/// \tparam LeftValueDimension Left transformed dimension.
/// \tparam RightValueDimension Right transformed dimension.
/// \tparam SamplingDimension Original transform dimension.
/// \param[out] output Moment, unchanged on error.
/// \param[in] left Left deviations.
/// \param[in] right Right deviations.
/// \param[in] weights Transform weights.
template <typename T, sint32 LeftValueDimension, sint32 RightValueDimension, sint32 SamplingDimension>
auto CrossMoment(math::Matrix<T, LeftValueDimension, RightValueDimension, true>& output,
                 const SigmaPointSet<T, LeftValueDimension, SamplingDimension>&  left,
                 const SigmaPointSet<T, RightValueDimension, SamplingDimension>& right,
                 const Weights<T, SamplingDimension>&                            weights) -> bool;
} // namespace unscented
} // namespace filter
} // namespace tracking

#endif // E1150CE4_B354_40F7_AE66_488270200DFA
