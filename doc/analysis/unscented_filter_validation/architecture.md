# Unscented Kalman and Information Filters

The concrete motion model exposes `UnscentedKalmanFilterType` and
`UnscentedInformationFilterType` for its covariance policy. UKF expects
physical state and covariance `(x,P)`. UIF expects information parameters
`(y,Y)` with `Y=P⁻¹` and `y=Yx`, and requires a positive-definite prior.
The model stores whichever representation its caller supplies.

```cpp
using Policy = tracking::math::FullCovarianceMatrixPolicy<double>;
using Model = tracking::motion::MotionModelCV<Policy>;
const Model::UnscentedKalmanFilterType filter{};
model.predict(dt, filter, ego);
model.update(filter, ego, observations...);
```

Full storage defaults to Block, and UD defaults to Sequential. The two full
update tags consume the same joint moments. Native UD exposes Sequential.
The filter's `TryCreate(settings)` returns an expected configuration result.
Its effective scaling is checked again at the sampling dimension in use.

## Sigma points and prediction

The transform draws `2n+1` sigma points as described by Julier and Uhlmann.
The scaled weights use `lambda=alpha²(n+kappa)-n` and defaults
`alpha=1,beta=2,kappa=0`. Choosing `alpha=1,beta=0` recovers the original weight
rule for the same kappa. The source documents both references.
[Weights class](../../../include/trackingLib/filter/unscented_transform.h)

Each column of `SigmaPointSet` holds a vector. Its value dimension can change
as the points pass through a model, while the sampling dimension determines
the number of columns. Both covariance policies provide an upper root
`B=U sqrt(D)` satisfying `P=BBᵀ` so their sampling directions agree.

Prediction samples the joint state and three ego displacement components.
The state and ego errors are assumed independent and ego displacement errors
can be correlated or semidefinite. Each point passes through ego compensation
and the process model. Prediction adds `GQGᵀ`, evaluated at the nominal
compensated state, as locally additive process noise.

## Measurement correction

Correction draws fresh sigma points from the predicted moments, including
process noise. The observations are stacked before computing the joint moments.
Their additive noise is independent between sensors and can be correlated
within each sensor. The shared state induces cross correlations between
measurements. Bearing means and deviations use a local angular chart, and
the concrete observation model computes the measured residual. Neither the
process nor measurement Jacobian is needed.

UKF uses the innovation covariance `S` and state-measurement cross covariance
`Pxz`. Using an upper root `B` of `S`, it solves `BC=Pxzᵀ` and
`Br=innovation`. The updates are `x += Cᵀr` and `P -= CᵀC`.

UIF computes the regression coefficient `H=PxzᵀY` and residual covariance
`Omega` from the columns `dz-H dx` and additive noise. It solves `BC=H`
and `Br=innovation+Hx` with the upper root of `Omega`, then applies
`y += Cᵀr` and `Y += CᵀC`.

The UD path uses weighted factorization and rank-one operations for covariance
and information matrices. UIF converts between state and information matrices
through covariance `inverse()`, which keeps native UD inversion factored.
The associated vector conversions use `operator()()` and matrix-vector
multiplication, so they compose a temporary dense matrix for UD storage.

## Failure behavior

The public predict and update operations return `void`, like EKF and IF.
An invalid effective scaling, a missing required root, or an ambiguous bearing
chart causes a local early return. The chart requires the wrapped deviations
from the central observation and the chart mean to stay below 90 degrees in
magnitude. A nonfinite whitened scalar contribution is skipped. Existing
pivot safeguards apply. Operation-wide diagnostics and rollback semantics
belong to the separate library-wide numerical error contract.
