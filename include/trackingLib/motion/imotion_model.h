#ifndef C0448D49_9F5A_4833_A8FF_8BA27839103F
#define C0448D49_9F5A_4833_A8FF_8BA27839103F

#include "base/first_include.h" // IWYU pragma: keep
#include "base/require_abstract_intf.h"
#include "env/ego_motion.h"
#include "filter/information_filter.h"
#include "filter/kalman_filter.h"
#include "filter/unscented_information_filter.h"
#include "filter/unscented_information_filter.hpp" // IWYU pragma: keep -- Unscented filter template definitions.
#include "filter/unscented_kalman_filter.h"
#include "filter/unscented_kalman_filter.hpp" // IWYU pragma: keep -- Unscented filter template definitions.
#include "filter/update_mode.h"
#include "math/linalg/contracts/covariance_matrix_policy_intf.h" // IWYU pragma: keep
#include "math/linalg/conversions/covariance_matrix_conversions.hpp"
#include "math/linalg/errors.h"
#include "motion/contracts/motion_model_intf.h"
#include "motion/generic_predict.hpp"           // IWYU pragma: keep
#include "motion/generic_predict_unscented.hpp" // IWYU pragma: keep -- Unscented prediction template definitions.
#include "motion/generic_update.hpp"            // IWYU pragma: keep
#include "motion/generic_update_unscented.hpp"  // IWYU pragma: keep -- Unscented correction template definitions.
#include "motion/motion_model_traits.h"         // IWYU pragma: keep
#include "motion/state_mem.h"

#include <type_traits>
#include <utility>

namespace tracking
{
namespace motion
{

// TODO(matthias): add doxygen

/// \brief Abstract Motion Model interface
/// \tparam CovarianceMatrixPolicy_  Policy type that defines the covariance matrix implementation
template <typename CovarianceMatrixPolicy_>
class IMotionModel
    : public math::contract::CovarianceMatrixPolicyIntf<CovarianceMatrixPolicy_>
    , public base::contract::RequireAbstractIntf<IMotionModel<CovarianceMatrixPolicy_>>
{
public:
  using value_type                     = typename CovarianceMatrixPolicy_::value_type;
  using EgoMotionType                  = env::EgoMotion<CovarianceMatrixPolicy_>;
  using KalmanFilterType               = filter::KalmanFilter<CovarianceMatrixPolicy_>;
  using InformationFilterType          = filter::InformationFilter<CovarianceMatrixPolicy_>;
  using UnscentedKalmanFilterType      = filter::UnscentedKalmanFilter<CovarianceMatrixPolicy_>;
  using UnscentedInformationFilterType = filter::UnscentedInformationFilter<CovarianceMatrixPolicy_>;

  // rule of 5 declarations
  IMotionModel()          = default;
  virtual ~IMotionModel() = default;

  [[nodiscard]] virtual auto getX() const -> value_type  = 0;
  [[nodiscard]] virtual auto getVx() const -> value_type = 0;
  [[nodiscard]] virtual auto getAx() const -> value_type = 0;
  [[nodiscard]] virtual auto getY() const -> value_type  = 0;
  [[nodiscard]] virtual auto getVy() const -> value_type = 0;
  [[nodiscard]] virtual auto getAy() const -> value_type = 0;

  /// \brief Predicts the underlying MotionModel with the given filter (includes ego motion compensation)
  /// \param[in] dt         The delta time from last state to predicted state
  /// \param[in] filter     The filter instance
  /// \param[in] egoMotion  The known egoMotion from last state to predicted state
  virtual void predict(const value_type dt, const KalmanFilterType& filter, const EgoMotionType& egoMotion) = 0;

  /// \brief Predicts the underlying MotionModel with the given filter (includes ego motion compensation)
  /// \param[in] dt         The delta time from last state to predicted state
  /// \param[in] filter     The filter instance
  /// \param[in] egoMotion  The known egoMotion from last state to predicted state
  virtual void predict(const value_type dt, const InformationFilterType& filter, const EgoMotionType& egoMotion) = 0;

  // clang-format off
TEST_REMOVE_PROTECTED:
  ; // workaround to keep following idententation
  // clang-format on

  // rule of 5 declarations (remaining declarations are protected according to A12-8-6)
  IMotionModel(const IMotionModel& other)                    = default;
  IMotionModel(IMotionModel&&) noexcept                      = default;
  auto operator=(const IMotionModel& other) -> IMotionModel& = default;
  auto operator=(IMotionModel&&) noexcept -> IMotionModel&   = default;
};

/// \brief Abstract MotionModel with known dimension, keeping the model memory for State and StateCovariance
/// \tparam MotionModel_
/// \tparam MotionModelTrait_
template <typename MotionModel_, typename MotionModelTrait_>
class ExtendedMotionModel
    : public IMotionModel<typename MotionModelTrait_::CovarianceMatrixPolicy>
    , public generic::Predict<MotionModel_, typename MotionModelTrait_::CovarianceMatrixPolicy>
    , public StateMem<typename MotionModelTrait_::CovarianceMatrixPolicy, MotionModelTrait_::Size>
    , public contract::MotionModelIntf<MotionModel_>
    , public base::contract::RequireAbstractIntf<ExtendedMotionModel<MotionModel_, MotionModelTrait_>>
{
public:
  using value_type                     = typename MotionModelTrait_::value_type;
  using StateDef                       = typename MotionModelTrait_::StateDef;
  using CovarianceMatrixPolicy         = typename MotionModelTrait_::CovarianceMatrixPolicy;
  using BaseIMotionModel               = IMotionModel<CovarianceMatrixPolicy>;
  using EgoMotionType                  = typename BaseIMotionModel::EgoMotionType;
  using KalmanFilterType               = typename BaseIMotionModel::KalmanFilterType;
  using InformationFilterType          = typename BaseIMotionModel::InformationFilterType;
  using UnscentedKalmanFilterType      = typename BaseIMotionModel::UnscentedKalmanFilterType;
  using UnscentedInformationFilterType = typename BaseIMotionModel::UnscentedInformationFilterType;
  using BaseGenericPredict             = generic::Predict<MotionModel_, typename MotionModelTrait_::CovarianceMatrixPolicy>;
  using BaseStateMem                   = StateMem<CovarianceMatrixPolicy, MotionModelTrait_::Size>;
  using typename BaseStateMem::StateCov;
  using typename BaseStateMem::StateVec;

  // rule of 5 declarations
  ExtendedMotionModel()           = default;
  ~ExtendedMotionModel() override = default;

  /// \brief Create state vector from initializer list
  /// \param[in] list  Initializer list with state values
  /// \return tl::expected containing StateVec or invalid_initializer_list_size
  /// \note Checks length before copying; noexcept specifies exception behavior, not finite numeric inputs.
  static auto StateVecFromList(const std::initializer_list<value_type>& list) noexcept -> tl::expected<StateVec, math::Errors>
  {
    return StateVec::FromList(list);
  }

  /// \brief Create state covariance from initializer list
  /// \param[in] list  Nested initializer list with covariance values
  /// \return tl::expected containing StateCov or the propagated dimension, symmetry, or decomposition error
  /// \note Checks outer rows, then every row width, then symmetry using the existing tolerance.
  ///       Full policy supports singular/indefinite symmetric inputs at this boundary.
  ///       Factored policy preserves UDU pivot clamping; success does not prove the input was PD.
  ///       For example, a negative diagonal can be retained by full construction and clamped by factored construction.
  /// \note noexcept for built-in policies specifies exception behavior, not finite numeric validity.
  static auto StateCovFromList(const std::initializer_list<std::initializer_list<value_type>>& list) noexcept(
      std::is_same_v<StateCov, math::CovarianceMatrixFull<value_type, MotionModelTrait_::Size>> ||
      std::is_same_v<StateCov, math::CovarianceMatrixFactored<value_type, MotionModelTrait_::Size>>)
      -> tl::expected<StateCov, math::Errors>
  {
    if constexpr (CovarianceMatrixPolicy::is_factored)
    {
      return math::conversions::CovarianceMatrixFactoredFromList<value_type, MotionModelTrait_::Size>(list);
    }
    else
    {
      return StateCov::FromList(list);
    }
  }

  /// \brief Create factored state covariance from initializer list
  /// \tparam T Covariance policy, enabling this overload only for factored policies
  /// \param[in] u Nested initializer list for the upper triangular U matrix
  /// \param[in] d Flat initializer list for the diagonal D matrix
  /// \return tl::expected containing StateCov or the first U-dimension, D-length, unit-upper, or positive-D error
  /// \note Extracts upper U, ignores its lower triangle, and never clamps explicit D.
  ///       Uses the component factory's conditional noexcept contract; no comprehensive NaN/Inf validation is added.
  template <typename T = CovarianceMatrixPolicy>
  static auto StateCovFromList(const std::initializer_list<std::initializer_list<value_type>>& u,
                               const std::initializer_list<value_type>& d) noexcept(noexcept(StateCov::FromList(u, d)))
      // NOLINTNEXTLINE(modernize-use-constraints) -- C++17 support requires enable_if.
      -> std::enable_if_t<T::is_factored, tl::expected<StateCov, math::Errors>>
  {
    return StateCov::FromList(u, d);
  }

  /// \brief Create complete ExtendedMotionModel from initializer lists
  /// \param[in] vecList  Initializer list for state vector
  /// \param[in] covList  Nested initializer list for covariance matrix
  /// \return tl::expected containing MotionModel_ or the first error from vector, covariance, then concrete TryCreate
  /// \note Vector length is checked before covariance dimensions/symmetry/decomposition.
  ///       Built-in TryCreate requires the resulting covariance to be positive definite.
  ///       Full and factored policies can accept different numeric inputs due to existing UDU clamping.
  /// \note noexcept is conditional on the supplied helpers/model and true for built-ins.
  ///       It does not guarantee finite numeric inputs or construction success. Check the result before value access.
  static auto FromLists(const std::initializer_list<value_type>& vecList,
                        const std::initializer_list<std::initializer_list<value_type>>&
                            covList) noexcept(noexcept(StateVecFromList(vecList)) && noexcept(StateCovFromList(covList)) &&
                                              noexcept(MotionModel_::TryCreate(std::declval<const StateVec&>(),
                                                                               std::declval<const StateCov&>())))
      -> tl::expected<MotionModel_, math::Errors>
  {
    const auto vec = StateVecFromList(vecList);
    if (!vec.has_value())
    {
      return tl::unexpected<math::Errors>{vec.error()};
    }
    const auto cov = StateCovFromList(covList);
    if (!cov.has_value())
    {
      return tl::unexpected<math::Errors>{cov.error()};
    }
    // MotionModel_::TryCreate (not the ctor directly): a CRTP base has no access to its derived
    // class's protected ctor without a friend declaration, which AUTOSAR A11-3-1 prohibits.
    // TryCreate is a member of MotionModel_ itself, so it can reach its own protected ctor.
    return MotionModel_::TryCreate(vec.value(), cov.value());
  }

  /// \brief Read access to x position
  /// \return value_type
  [[nodiscard]] auto getX() const -> value_type final { return this->operator[](StateDef::X); }

  /// \brief Read access to y position
  /// \return value_type
  [[nodiscard]] auto getY() const -> value_type final { return this->operator[](StateDef::Y); }

  /// \brief Inverts the state covariance matrix into information form and vice versa
  auto invertCov() -> tl::expected<void, math::Errors>;

  /// \brief Predicts the underlying MotionModel with the given filter (includes ego motion compensation)
  /// \param[in] dt         The delta time from last state to predicted state
  /// \param[in] filter     The kalman filter instance
  /// \param[in] egoMotion  The known egoMotion from last state to predicted state
  void predict(const value_type dt, const KalmanFilterType& filter, const EgoMotionType& egoMotion) final
  {
    BaseGenericPredict::run(dt, filter, egoMotion);
  }

  /// \brief Predicts the underlying MotionModel with the given filter (includes ego motion compensation)
  /// \param[in] dt         The delta time from last state to predicted state
  /// \param[in] filter     The information filter instance
  /// \param[in] egoMotion  The known egoMotion from last state to predicted state
  void predict(const value_type dt, const InformationFilterType& filter, const EgoMotionType& egoMotion) final
  {
    BaseGenericPredict::run(dt, filter, egoMotion);
  }

  /// \brief Predict the stored physical state and covariance using sigma points.
  /// \param[in] dt Elapsed interval.
  /// \param[in] filter Unscented filter settings.
  /// \param[in] egoMotion Ego motion and uncertainty.
  void predict(value_type dt, const UnscentedKalmanFilterType& filter, const EgoMotionType& egoMotion)
  {
    generic::PredictUnscented(static_cast<MotionModel_&>(*this), dt, filter, egoMotion);
  }

  /// \brief Correct the stored physical state and covariance with stacked observations.
  /// \tparam UpdateMode_ Block or Sequential.
  /// \tparam ObservationModels_ Concrete observation types.
  /// \param[in] filter Unscented filter settings.
  /// \param[in] egoMotion Sensor platform motion.
  /// \param[in] observationModels Observations to stack.
  template <typename UpdateMode_ = filter::update_mode::Default<CovarianceMatrixPolicy>, typename... ObservationModels_>
  void update(const UnscentedKalmanFilterType& filter,
              const EgoMotionType&             egoMotion,
              const ObservationModels_&... observationModels)
  {
    generic::UpdateUnscented<UpdateMode_>(static_cast<MotionModel_&>(*this), filter, egoMotion, observationModels...);
  }

  /// \brief Predict the stored information vector and matrix using sigma points.
  /// \param[in] dt Elapsed interval.
  /// \param[in] filter Unscented filter settings.
  /// \param[in] egoMotion Ego motion and uncertainty.
  void predict(value_type dt, const UnscentedInformationFilterType& filter, const EgoMotionType& egoMotion)
  {
    generic::PredictUnscented(static_cast<MotionModel_&>(*this), dt, filter, egoMotion);
  }

  /// \brief Correct the stored information vector and matrix with stacked observations.
  /// \tparam UpdateMode_ Block or Sequential.
  /// \tparam ObservationModels_ Concrete observation types.
  /// \param[in] filter Unscented filter settings.
  /// \param[in] egoMotion Sensor platform motion.
  /// \param[in] observationModels Observations to stack.
  template <typename UpdateMode_ = filter::update_mode::Default<CovarianceMatrixPolicy>, typename... ObservationModels_>
  void update(const UnscentedInformationFilterType& filter,
              const EgoMotionType&                  egoMotion,
              const ObservationModels_&... observationModels)
  {
    generic::UpdateUnscented<UpdateMode_>(static_cast<MotionModel_&>(*this), filter, egoMotion, observationModels...);
  }

  /// \brief Kalman measurement update of the underlying MotionModel (state space)
  ///
  /// Applies the (extended) Kalman measurement update directly on the stored state vector x and
  /// state covariance P. A single observation model performs a plain measurement update; multiple
  /// models are composed into one joint (stacked) update. The update mode is selected at compile
  /// time (see filter::update_mode) and defaults to the policy-appropriate mode: Block for the
  /// full covariance policy, Sequential for the UDU-factored policy.
  ///
  /// \tparam UpdateMode_         Update mode tag (filter::update_mode::Block or ::Sequential)
  /// \tparam ObservationModels_  One or more observation model types (composed if multiple)
  /// \param[in] filter             The kalman filter instance
  /// \param[in] egoMotion          Ego motion of the sensor platform, forwarded to each observation model
  /// \param[in] observationModels  Observation models carrying measurement z and covariance R
  /// \note Defensive skips are silent: measurement rows with a non-positive innovation variance
  ///       are dropped, and a measurement covariance R that cannot be decomposed skips the whole
  ///       update — the void return gives the caller no indication of a partial or skipped update.
  template <typename UpdateMode_ = filter::update_mode::Default<CovarianceMatrixPolicy>, typename... ObservationModels_>
  void update(const KalmanFilterType& filter, const EgoMotionType& egoMotion, const ObservationModels_&... observationModels)
  {
    generic::Update<MotionModel_, CovarianceMatrixPolicy>::template run<UpdateMode_>(
        static_cast<MotionModel_&>(*this), filter, egoMotion, observationModels...);
  }

  /// \brief Information measurement update of the underlying MotionModel (information space)
  ///
  /// Applies the purely additive information-form measurement update on the stored information
  /// vector y = Y*x and information matrix Y = inv(P). To evaluate the observation models at the
  /// state estimate, one info->state->info round-trip is performed internally
  /// (convertStateVecIntoStateSpace / convertStateVecIntoInformationSpace with the prior Y) and
  /// the effective measurement z_eff = nu + H*x of the linearized observation model is used
  /// (equal to the raw measurement for linear models). Multiple models are composed into one
  /// joint (stacked) update; the update mode defaults to the policy-appropriate mode.
  ///
  /// \tparam UpdateMode_         Update mode tag (filter::update_mode::Block or ::Sequential)
  /// \tparam ObservationModels_  One or more observation model types (composed if multiple)
  /// \param[in] filter             The information filter instance
  /// \param[in] egoMotion          Ego motion of the sensor platform, forwarded to each observation model
  /// \param[in] observationModels  Observation models carrying measurement z and covariance R
  /// \note Defensive skips are silent: measurement rows with a non-positive variance are dropped,
  ///       and a non-invertible / non-decomposable measurement covariance R skips the whole
  ///       update — the void return gives the caller no indication of a partial or skipped update.
  template <typename UpdateMode_ = filter::update_mode::Default<CovarianceMatrixPolicy>, typename... ObservationModels_>
  void update(const InformationFilterType& filter, const EgoMotionType& egoMotion, const ObservationModels_&... observationModels)
  {
    generic::Update<MotionModel_, CovarianceMatrixPolicy>::template run<UpdateMode_>(
        static_cast<MotionModel_&>(*this), filter, egoMotion, observationModels...);
  }

  /// \brief Transform information space into state space
  void convertStateVecIntoStateSpace()
  {
    const auto& y = this->getVec();
    const auto& Y = this->getCovForInternalUse();
    auto&       x = this->getVecForInternalUse();
    // precondition: y and Y must be in information space (Y = P^-1, y = Y * x)
    // operation:
    // Y * result = y
    // result = Y^-1 * y = Y^-1 * Y * x = x
    x = Y().qrSolve(y);
    // postcondition: x is in state space, Y is unchanged (still in information space)
  }

  /// \brief Transform state space into information space
  void convertStateVecIntoInformationSpace()
  {
    const auto& x = this->getVec();
    const auto& Y = this->getCovForInternalUse();
    auto&       y = this->getVecForInternalUse();
    // precondition: x must be in state space, Y must be in information space (Y = P^-1)
    // operation:
    // y = Y * x
    y = static_cast<StateVec>(Y() * x);
    // postcondition: y is in information space (y = Y * x), Y is unchanged (still in information space)
  }

  // clang-format off
TEST_REMOVE_PROTECTED:
  ; // workaround to keep following idententation
  // clang-format on

  // rule of 5 declarations (remaining declarations are protected according to A12-8-6)
  ExtendedMotionModel(const ExtendedMotionModel& other)                                                    = default;
  ExtendedMotionModel(ExtendedMotionModel&&) noexcept(std::is_nothrow_move_constructible<StateCov>::value) = default;
  auto operator=(const ExtendedMotionModel& other) -> ExtendedMotionModel&                                 = default;
  auto operator=(ExtendedMotionModel&&) noexcept -> ExtendedMotionModel&                                   = default;

  /// \brief Testing: Construct a new Extended Motion Model object
  /// \param[in] vec
  /// \param[in] cov
  explicit ExtendedMotionModel(const StateVec& vec,
                               const StateCov& cov) noexcept(std::is_nothrow_copy_constructible_v<StateVec> &&
                                                             std::is_nothrow_copy_constructible_v<StateCov> &&
                                                             noexcept(cov.isPositiveDefinite()))
      : BaseIMotionModel{}
      , BaseStateMem{vec, cov}
  {
    assert(cov.isPositiveDefinite());
  }
};

template <typename MotionModel_, typename MotionModelTrait_>
auto ExtendedMotionModel<MotionModel_, MotionModelTrait_>::invertCov() -> tl::expected<void, math::Errors>
{
  auto&& res = this->getCov().inverse();
  if (res.has_value())
  {
    this->getCovForInternalUse() = res.value();
    return {};
  }

  return tl::unexpected<math::Errors>{res.error()};
}

} // namespace motion
} // namespace tracking

#endif // C0448D49_9F5A_4833_A8FF_8BA27839103F
