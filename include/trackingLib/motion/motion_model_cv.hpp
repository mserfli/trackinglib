#ifndef AE0B3445_6354_4B13_BF8F_59880FFFC470
#define AE0B3445_6354_4B13_BF8F_59880FFFC470

#include "motion/motion_model_cv.h"

#include <cmath>

#include "motion/state_cov_converter.hpp" // IWYU pragma: keep
#include "motion/state_vec_converter.hpp" // IWYU pragma: keep

namespace tracking
{
namespace motion
{

template <typename CovarianceMatrixPolicy_>
MotionModelCV<CovarianceMatrixPolicy_>::MotionModelCV(const StateVec& vec, const StateCov& cov) noexcept(
    std::is_nothrow_copy_constructible_v<StateVec> && std::is_nothrow_copy_constructible_v<StateCov> &&
    noexcept(cov.isPositiveDefinite()))
    : BaseExtendedMotionModel{vec, cov}
{
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::computeEgoMotionCompensationMatrices(EgoMotionMappingMatrix& Ge,
                                                                                  StateMatrix&            Go,
                                                                                  const EgoMotionType&    egoMotion)
{
  const value_type& x  = this->operator[](StateDefCV::X);
  const value_type& y  = this->operator[](StateDefCV::Y);
  const value_type& vx = this->operator[](StateDefCV::VX);
  const value_type& vy = this->operator[](StateDefCV::VY);

  const value_type sinDeltaPsiEgo = egoMotion.getDisplacementCog().sinDeltaPsi;
  const value_type cosDeltaPsiEgo = egoMotion.getDisplacementCog().cosDeltaPsi;
  const value_type deltaXEgo      = egoMotion.getDisplacementCog().vec.at_unsafe(EgoMotionType::DS_X);
  const value_type deltaYEgo      = egoMotion.getDisplacementCog().vec.at_unsafe(EgoMotionType::DS_Y);
  const value_type distCog2Ego    = egoMotion.getGeometry().distCog2Ego;

  Go.setZeros();
  Go.at_unsafe(X, X)   = cosDeltaPsiEgo;
  Go.at_unsafe(X, Y)   = sinDeltaPsiEgo;
  Go.at_unsafe(Y, X)   = -sinDeltaPsiEgo;
  Go.at_unsafe(Y, Y)   = cosDeltaPsiEgo;
  Go.at_unsafe(VX, VX) = cosDeltaPsiEgo;
  Go.at_unsafe(VX, VY) = sinDeltaPsiEgo;
  Go.at_unsafe(VY, VX) = -sinDeltaPsiEgo;
  Go.at_unsafe(VY, VY) = cosDeltaPsiEgo;

  const value_type x0 = -deltaYEgo + y;
  const value_type x1 = deltaXEgo - distCog2Ego - x;
  Ge.setZeros();
  Ge.at_unsafe(X, EgoMotionType::DS_X)    = -cosDeltaPsiEgo;
  Ge.at_unsafe(X, EgoMotionType::DS_Y)    = -sinDeltaPsiEgo;
  Ge.at_unsafe(X, EgoMotionType::DS_PSI)  = (x0 * cosDeltaPsiEgo) + (x1 * sinDeltaPsiEgo);
  Ge.at_unsafe(Y, EgoMotionType::DS_X)    = sinDeltaPsiEgo;
  Ge.at_unsafe(Y, EgoMotionType::DS_Y)    = -cosDeltaPsiEgo;
  Ge.at_unsafe(Y, EgoMotionType::DS_PSI)  = -(x0 * sinDeltaPsiEgo) + (x1 * cosDeltaPsiEgo);
  Ge.at_unsafe(VX, EgoMotionType::DS_PSI) = -(vx * sinDeltaPsiEgo) + (vy * cosDeltaPsiEgo);
  Ge.at_unsafe(VY, EgoMotionType::DS_PSI) = -(vx * cosDeltaPsiEgo) - (vy * sinDeltaPsiEgo);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::compensateState(const EgoMotionType& egoMotion)
{
  compensateState(this->getVecForInternalUse(), this->getVec(), egoMotion.getDisplacementCog().vec, egoMotion.getGeometry());
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::compensateState(StateVec&                                      result,
                                                             const StateVec&                                state,
                                                             const typename EgoMotionType::DisplacementVec& displacement,
                                                             const typename EgoMotionType::Geometry&        geometry) const
{
  result         = state;
  value_type& x  = result.at_unsafe(StateDefCV::X);
  value_type& y  = result.at_unsafe(StateDefCV::Y);
  value_type& vx = result.at_unsafe(StateDefCV::VX);
  value_type& vy = result.at_unsafe(StateDefCV::VY);

  const value_type psi = displacement.at_unsafe(EgoMotionType::DS_PSI);
  const value_type c   = std::cos(psi);
  const value_type s   = std::sin(psi);
  const value_type tx  = x + geometry.distCog2Ego - displacement.at_unsafe(EgoMotionType::DS_X);
  const value_type ty  = y - displacement.at_unsafe(EgoMotionType::DS_Y);
  x                    = c * tx + s * ty - geometry.distCog2Ego;
  y                    = -s * tx + c * ty;
  // rotate velocity and acceleration
  const value_type oldvx = vx;
  vx                     = c * vx + s * vy;
  vy                     = -s * oldvx + c * vy;
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::applyProcessModel(const value_type dt)
{
  applyProcessModel(this->getVecForInternalUse(), this->getVec(), dt);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::applyProcessModel(StateVec& result, const StateVec& state, const value_type dt) const
{
  result                   = state;
  const StateVec& stateVec = result;

  result.at_unsafe(StateDefCV::X) += dt * stateVec.at_unsafe(StateDefCV::VX);
  result.at_unsafe(StateDefCV::Y) += dt * stateVec.at_unsafe(StateDefCV::VY);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::computeA(StateMatrix& A, const value_type dt) const
{
  A.setIdentity();
  A.at_unsafe(StateDefCV::X, StateDefCV::VX) = dt;
  A.at_unsafe(StateDefCV::Y, StateDefCV::VY) = dt;
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::computeQ(ProcessNoiseDiagMatrix& Q, const value_type /* dt */)
{
  // DWNA process, elements in Q define an acceleration, i.e. unit is equal to m/s**2
  Q.at_unsafe(Q_VX) = static_cast<value_type>(10.0);
  Q.at_unsafe(Q_VY) = static_cast<value_type>(10.0);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::computeG(ProcessNoiseMappingMatrix& G, const value_type dt)
{
  const value_type halfDeltaTimePow2 = static_cast<value_type>(0.5) * dt * dt;

  G.setZeros();
  G.at_unsafe(X, Q_VX)  = halfDeltaTimePow2;
  G.at_unsafe(VX, Q_VX) = dt;
  G.at_unsafe(Y, Q_VY)  = halfDeltaTimePow2;
  G.at_unsafe(VY, Q_VY) = dt;
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCV<CovarianceMatrixPolicy_>::convertFrom(const MotionModelCA<CovarianceMatrixPolicy_>& other)
{
  using other_type = MotionModelCA<CovarianceMatrixPolicy_>;
  StateVecConverter<instance_type, other_type>::convertFrom(this->getVec(), other.getVec());
  StateCovConverter<instance_type, other_type>::convertFrom(this->getCov(), other.getCov());
}

} // namespace motion
} // namespace tracking

#endif // AE0B3445_6354_4B13_BF8F_59880FFFC470
