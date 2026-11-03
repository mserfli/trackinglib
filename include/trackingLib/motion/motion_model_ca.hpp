#ifndef D2E08F36_A9FC_4D2E_9737_D64D5B314B9E
#define D2E08F36_A9FC_4D2E_9737_D64D5B314B9E

#include "motion/motion_model_ca.h"

#include <cmath>

#include "motion/state_cov_converter.hpp" // IWYU pragma: keep
#include "motion/state_vec_converter.hpp" // IWYU pragma: keep

namespace tracking
{
namespace motion
{

template <typename CovarianceMatrixPolicy_>
MotionModelCA<CovarianceMatrixPolicy_>::MotionModelCA(const StateVec& vec, const StateCov& cov) noexcept(
    std::is_nothrow_copy_constructible_v<StateVec> && std::is_nothrow_copy_constructible_v<StateCov> &&
    noexcept(cov.isPositiveDefinite()))
    : BaseExtendedMotionModel{vec, cov}
{
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::computeEgoMotionCompensationMatrices(EgoMotionMappingMatrix& Ge,
                                                                                  StateMatrix&            Go,
                                                                                  const EgoMotionType&    egoMotion)
{
  const value_type& x  = this->operator[](StateDefCA::X);
  const value_type& y  = this->operator[](StateDefCA::Y);
  const value_type& vx = this->operator[](StateDefCA::VX);
  const value_type& vy = this->operator[](StateDefCA::VY);
  const value_type& ax = this->operator[](StateDefCA::AX);
  const value_type& ay = this->operator[](StateDefCA::AY);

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
  Go.at_unsafe(AX, AX) = cosDeltaPsiEgo;
  Go.at_unsafe(AX, AY) = sinDeltaPsiEgo;
  Go.at_unsafe(AY, AX) = -sinDeltaPsiEgo;
  Go.at_unsafe(AY, AY) = cosDeltaPsiEgo;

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
  Ge.at_unsafe(AX, EgoMotionType::DS_PSI) = -(ax * sinDeltaPsiEgo) + (ay * cosDeltaPsiEgo);
  Ge.at_unsafe(AY, EgoMotionType::DS_PSI) = -(ax * cosDeltaPsiEgo) - (ay * sinDeltaPsiEgo);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::compensateState(const EgoMotionType& egoMotion)
{
  compensateState(this->getVecForInternalUse(), this->getVec(), egoMotion.getDisplacementCog().vec, egoMotion.getGeometry());
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::compensateState(StateVec&                                      result,
                                                             const StateVec&                                state,
                                                             const typename EgoMotionType::DisplacementVec& displacement,
                                                             const typename EgoMotionType::Geometry&        geometry) const
{
  result         = state;
  value_type& x  = result.at_unsafe(StateDefCA::X);
  value_type& y  = result.at_unsafe(StateDefCA::Y);
  value_type& vx = result.at_unsafe(StateDefCA::VX);
  value_type& vy = result.at_unsafe(StateDefCA::VY);
  value_type& ax = result.at_unsafe(StateDefCA::AX);
  value_type& ay = result.at_unsafe(StateDefCA::AY);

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
  const value_type oldax = ax;
  ax                     = c * ax + s * ay;
  ay                     = -s * oldax + c * ay;
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::applyProcessModel(const value_type dt)
{
  applyProcessModel(this->getVecForInternalUse(), this->getVec(), dt);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::applyProcessModel(StateVec& result, const StateVec& state, const value_type dt) const
{
  result                   = state;
  const StateVec& stateVec = result;
  const auto      halfDtSq = static_cast<value_type>(0.5) * dt * dt;

  result.at_unsafe(StateDefCA::X) += dt * stateVec.at_unsafe(StateDefCA::VX) + halfDtSq * stateVec.at_unsafe(StateDefCA::AX);
  result.at_unsafe(StateDefCA::Y) += dt * stateVec.at_unsafe(StateDefCA::VY) + halfDtSq * stateVec.at_unsafe(StateDefCA::AY);
  result.at_unsafe(StateDefCA::VX) += dt * stateVec.at_unsafe(StateDefCA::AX);
  result.at_unsafe(StateDefCA::VY) += dt * stateVec.at_unsafe(StateDefCA::AY);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::computeA(StateMatrix& A, const value_type dt) const
{
  const auto halfDtSq = static_cast<value_type>(0.5) * dt * dt;

  A.setIdentity();
  A.at_unsafe(StateDefCA::X, StateDefCA::AX)  = halfDtSq;
  A.at_unsafe(StateDefCA::X, StateDefCA::VX)  = dt;
  A.at_unsafe(StateDefCA::VX, StateDefCA::AX) = dt;

  A.at_unsafe(StateDefCA::Y, StateDefCA::AY)  = halfDtSq;
  A.at_unsafe(StateDefCA::Y, StateDefCA::VY)  = dt;
  A.at_unsafe(StateDefCA::VY, StateDefCA::AY) = dt;
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::computeQ(ProcessNoiseDiagMatrix& Q, const value_type dt)
{
  // DWPA process, elements in Q define an acceleration increment, i.e. unit is equal to m/s**2
  Q.at_unsafe(Q_AX) = static_cast<value_type>(100.0 * dt * dt);
  Q.at_unsafe(Q_AY) = static_cast<value_type>(100.0 * dt * dt);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::computeG(ProcessNoiseMappingMatrix& G, const value_type dt)
{
  const value_type halfDeltaTimePow2 = static_cast<value_type>(0.5) * dt * dt;

  G.setZeros();
  G.at_unsafe(X, Q_AX)  = halfDeltaTimePow2;
  G.at_unsafe(VX, Q_AX) = dt;
  G.at_unsafe(AX, Q_AX) = static_cast<value_type>(1.0);
  G.at_unsafe(Y, Q_AY)  = halfDeltaTimePow2;
  G.at_unsafe(VY, Q_AY) = dt;
  G.at_unsafe(AY, Q_AY) = static_cast<value_type>(1.0);
}

template <typename CovarianceMatrixPolicy_>
void MotionModelCA<CovarianceMatrixPolicy_>::convertFrom(const MotionModelCV<CovarianceMatrixPolicy_>& other)
{
  using other_type = MotionModelCV<CovarianceMatrixPolicy_>;
  StateVecConverter<instance_type, other_type>::convertFrom(this->getVec(), other.getVec());
  StateCovConverter<instance_type, other_type>::convertFrom(this->getCov(), other.getCov());
}

} // namespace motion
} // namespace tracking

#endif // D2E08F36_A9FC_4D2E_9737_D64D5B314B9E
