# Unscented integration architecture

This is the API contract for tasks 3–9 of
[the integration plan](../../../plans/recent/ukf-uif-library-integration.md).
The forward hooks and dispatch declarations exist; UKF/UIF are incomplete types,
not runnable filters yet. Shared task-3 primitives are implemented and validated; runnable filters remain tasks 4–9.
The plan's simple-scenario acceptance matrix is adopted before implementation.

## Public types and construction

Use `filter::UnscentedKalmanFilter<Policy>` and
`filter::UnscentedInformationFilter<Policy>`; the existing UKF header is retained.
`ExtendedMotionModel` exposes `UnscentedKalmanFilterType` and
`UnscentedInformationFilterType`. For example:

```cpp
using Policy = tracking::math::FullCovarianceMatrixPolicy<double>;
using Model = tracking::motion::MotionModelCV<Policy>;
using UKF = Model::UnscentedKalmanFilterType;
using UIF = Model::UnscentedInformationFilterType;
// Substitute FactoredCovarianceMatrixPolicy<double> for native UD storage.
```

The planned filter default constructor selects alpha=1, beta=2, kappa=0.
A `TryCreate(settings)` factory returns `tl::expected<Filter, math::Errors>`;
settings contain scalar alpha, beta, kappa. Reject nonfinite values, alpha<=0,
and nonpositive/nonfinite n+lambda at the dimension-specific call boundary.
Use separate mean and covariance weights, including negative central weights.
Filter settings are immutable after construction; per-call workspaces hold data.
A default instance is valid for every positive supported state dimension.

Checked concrete-model dispatch returns `tl::expected<void, math::Errors>`:

```cpp
model.predict(dt, filter, ego);
model.update<filter::update_mode::Sequential>(filter, ego, sensor1, sensor2);
```

These overloads are declared on ExtendedMotionModel and are nonvirtual.
IMotionModel and its existing pure virtual requirements remain unchanged.
Future definitions dispatch to `generic::PredictUnscented<Model,Policy>` and
`generic::UpdateUnscented<Model,Policy>`, shared by UKF/UIF. A later options
 overload adds `PredictionOptions<Model::NUM_PROC_NOISE_VARIABLES>` after ego,
containing fixed-size per-disturbance variance multipliers defaulting to one.
The three-argument overload delegates with defaults. Validate all multipliers
finite and nonnegative, apply to Q at preparation, and share this option with
legacy filters through additive checked overloads; retain their void APIs.

## Representation boundaries and failure

UKF's model storage is physical x,P. UIF's storage is y=Y*x,Y=P inverse.
Construction of a motion model does not tag its representation: the caller must
supply the representation required by the selected filter. Switching filters
requires converting both objects. In particular, physical getters must not be
used on UIF storage; use checked decoding into a separate physical result.

Add output-first `InformationFromMoment` and `MomentFromInformation` helpers in
`math/linalg/conversions/`, returning expected<void,Errors> and transforming both
vector and matrix atomically. Do not reuse legacy invertCov/vector conversion
as a checked boundary: its independent mutations and pivot clamps are unsuitable.
A proper finite positive-definite prior is mandatory for either representation.
Zero/singular information priors fail; legacy IF initialization remains supported
by its existing path. UD conversion uses factor solves and weighted factorization,
never dense inverse/refactorization. Canonical moment roots are U_P sqrt(D_P)
for both policies, even when starting from information factors.

New checked operations calculate into candidate vector/matrix storage and commit
only after every check succeeds. Append specific errors for nonfinite inputs,
invalid transform settings, ambiguous angular chart, invalid solve and failed
signed downdate; retain all existing enum values. Nonpositive prior pivots use
matrix_not_positive_definite. Strict mode applies no repair. Explicit bounded recovery is permitted only for
computed candidates, with mandatory diagnostics, precision-scaled limits and a
finite intervention budget. Initial priors remain strictly validated. The
[task-3 numerical contract](task3/README.md) specifies the exact repair rule,
limits, report lifecycle, angular chart, and shared existing-storage kernels.
No pseudoinverse or silent fallback is permitted.
Check resulting factors, moments and arithmetic in Release as well as Debug.
Finite input alone does not guarantee finite arithmetic. Legacy behavior and
legacy conversion APIs remain intact.

## Forward capabilities and compatibility

CV and CA now offer const overloads with output first:

* `applyProcessModel(result, state, dt)`
* `compensateState(result, state, displacement, geometry)`
* `computeProcessNoise(G, Q, compensatedState, dt)`

The two state transformations support output/input aliasing. Mutating wrappers
delegate to these formulas; explicit calls never modify model storage. Raw COG
displacement is [dx,dy,dpsi]; it avoids building a fictitious uncertain EgoMotion
for each sigma point. Noise preparation is state-explicit even though Cartesian
CV/CA ignore state and delegate to existing static G/Q formulas, preserving their
units, variances and powers of dt. Turning models may use the state to project
noise. Evaluate this hook once on the compensated nominal pre-prediction state.

The new generic path checks these capabilities only on unscented use, with
C++17 detection/static_assert messages per missing hook. Do not extend the
legacy MotionModelIntf contract, which requires static Q/G. Third-party concrete
models can supply these overloads alongside existing methods or use a concrete
adapter exposing state types, named indices, storage access and these hooks.
A forward-only adapter may call the generic engine without inheriting the
EKF-shaped legacy contract. No new pure virtual methods are required. Existing
third-party EKF/IF implementations need no source changes.

Observation evaluation uses concrete predictMeasurement(state,egoMotion) and
computeInnovation(measured,predicted), including sensor pose and lever-arm
velocity. Neither transition A nor observation Jacobian is used. Preserve CV
[X,VX,Y,VY], CA [X,VX,AX,Y,VY,AY], and future CTRV [X,Y,PSI,OMEGA,V],
CTRA [X,Y,PSI,OMEGA,V,A]. Heading stays unwrapped and speed remains signed.
Use wrapped observation deviations consistently within a local bearing chart;
reject ambiguous charts instead of normalizing information-vector components.

## Shared fixed-size workspaces and modes

Prediction dimension is always d=DimX+3, including zero-variance ego columns.
Use 2d+1 joint columns for independent prior and ego errors; transform each by
f(compensate(x,delta),dt). Add nominal GQG transpose after transformation.
Measurement redraws 2DimX+1 points from the complete predicted covariance.
Stack sensors before moments; retain cross moments and full statistical residual
correlations. Workspace dimensions depend only on model and sensor template
sizes, with no allocation, exceptions, shared static scratch or threading.

Predict workspace owns joint points, transformed points, weights, root/factor
scratch, candidate state, ego/noise columns and process projection. Update
workspace owns state/observation clouds, means, deviations, rectangular Pxz,
innovation factors, candidate storage and statistical residual columns. Exact
byte counts will be recorded when filter workspaces are instantiated in tasks 4–7. Task 3 fixes primitive dimensions and fixed-size diagnostics.
Full policy defaults to Block, UD to Sequential; full Sequential is a reference
using the same fixed joint moments. Reject UD Block at compile time. Whiten S
for UKF and Omega for UIF, not merely R. Separately repeated nonlinear calls
redraw points and are not promised to commute.

UIF computes H=Pxz transpose Y, b=zbar-Hx and Omega from residual columns
(dz-H dx) plus R columns. Update y,Y directly by information increments;
never invert a covariance posterior as a substitute. Prediction may decode to
physical moments and restore information storage. Native UD paths preserve
factors with checked signed operations, accumulating positive columns first.

## Acceptance fixed before broad implementation

The eleven rows of the plan's acceptance matrix are mandatory across all four
variants, with full Sequential also checked against full Block. Affine cases
compare against independent KF/IF; nonlinear cases use analytic moments or
independent quadrature. Include mounted sensors, stacked correlated residuals,
angle crossings, signed speed, zero/rank-deficient noise, dt=0 and atomic errors
in production and NDEBUG. A forward-only adapter proves Jacobians are unused.

For double, well-conditioned affine/moment/parity cases use absolute 1e-10 plus
relative 1e-9 per element; finite-difference Jacobians use step 1e-5 and absolute
2e-9 for the task-1 double fixtures. Ill-scaled cases must declare condition-based
bounds before execution (relative tolerance proportional to machine epsilon
and conditioning, with documented scale). Do not loosen after observing results.
Use seeds 17,29,43,71,101 for stochastic scenarios, identical truth/noise across
variants and no scenario-specific tuning. Report per-seed errors, NEES/NIS,
uncertainty and every numerical failure; finite-run NEES need not equal nominal.
The nonlinear x-squared reference and all matrix/factor reconstruction tests in
the plan remain hard gates. Figure-eight evaluation is outside this work.
