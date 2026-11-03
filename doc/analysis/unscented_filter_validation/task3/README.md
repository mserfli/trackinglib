# Shared transform and numerical primitives (task 3)

This task supplies primitives; UKF/UIF filter types remain declarations. It does
not implement filtering equations or execute the figure-eight comparison plan.

## Policy fixed before validation

New checked calls default to strict mode. Legacy entry points retain their
absolute epsilon clamping, sign-preserving triangular substitution, and evaluation
order. Weighted Thornton factorization, upper rank-one updates, reverse UD elimination, and triangular substitution
share their arithmetic kernels across the two interfaces. Weighted columns extend
`ModifiedGramSchmidt::run_checked`; signed columns use `Rank1Update::run_checked`.
Stored matrices remain `CovarianceMatrixFull` or `CovarianceMatrixFactored`; noise
uses the existing triangular and diagonal types. No separate UD storage exists.

`NumericalOptions<T>` enables bounded recovery explicitly. Its default bound is
64 times scalar machine epsilon and its default intervention budget is four.
The bound must be finite, nonnegative, and at most 1024 times epsilon; the budget
must be at most 32. For an N-dimensional pivot, let s be the sum of absolute
terms in its calculation. A nonpositive candidate pivot may be replaced by
N*epsilon*s only when s>0, the correction is finite and representable, and both
its correction/s and the accumulated correction/s are at most N*relativeLimit.
A positive pivot, however small, is never changed. Semidefinite noise retains
exact zeros; a permitted negative rounding defect in noise is repaired to zero,
never to positive variance. No retries, dense fallback, inverse substitution,
or eigenvalue repair occur. A material defect or exhausted budget rejects.

Every checked operation requires a `NumericalReport<T>` output. Initialize it
once for a top-level operation and share it through dependent calls; use a fresh
report for the next independent operation. Reports distinguish application,
regularized application, and rejection, retaining stage, representation domain,
error on rejection, committed flag, accepted/attempted intervention counts,
normalized total correction, and each attempted pivot's original value, scale,
correction, and acceptance. There are 33 fixed event slots, covering up to 32
accepted interventions and the final rejected attempt. There are no retries.
Generic factor operations retain the domain set by their caller; representation
conversions set the destination domain. Noise callers label the domain as noise.
Numerical outputs commit only after complete success; diagnostics can change on
failure. `committed` refers to the numerical outputs of the returned operation,
not a live model state. Future filter transactions must commit model storage last.

Initial moment/information priors always undergo strict finite/PD validation,
including when recovery is enabled for later arithmetic. Singular initial priors
are never regularized. Low-level decomposition has an explicit recovery overload
for computed candidates; callers must not use it to manufacture a prior.
Checked decomposition requires exact symmetry, without averaging asymmetric
inputs. Full composition computes one triangle and mirrors it.

Representation conversions calculate both vector and matrix in candidates.
Factor inversion solves U-transpose against identity, scales by inverse sqrt(D),
and factors those columns. Native paths never reconstruct or invert a dense
covariance/information matrix. Encoding multiplies the accepted information
factors by the physical mean. Decoding solves with the input information factors;
if inverse-factor arithmetic was repaired, it recomputes the mean using the
accepted moment factors and original information vector before committing.
Canonical roots always use moment U*sqrt(D), including information inputs.

UT defaults are alpha=1, beta=2, kappa=0. Weights validate finite arithmetic and
positive scaling at the template transform dimension, maintaining separate mean
and covariance weights and retaining negative central weights. Clouds have
2*dimension+1 columns, central then positive then negative root columns.
Prediction preparation can therefore use dimension DimX+3 without dropping zero
noise columns. State means are ordinary arithmetic: headings stay unwrapped and
speed stays signed. Only explicitly flagged concrete observation angles wrap.
Their local chart is anchored on the central sample: all angular points and the
weighted mean offset must lie strictly within pi/2 of that anchor. A wider or
antipodal cloud is rejected as ambiguous. Deviations use remainder modulo 2*pi.
This conservative chart is an explicit domain restriction, not a circular mean
that silently picks a branch under signed weights.

## Independent checks and tolerances

Before the first test run, scalar comparisons were fixed to
512*epsilon*max(1,abs(reference)), for both float and double. Ill-scaled diagonal
cases use exactly representable structure spanning 1e-20 to 1e20; small-pivot
preservation and solve results are checked directly. Recovered tiny pivot
round trips additionally use 512*epsilon relative to that pivot, without a unit
absolute floor. Recovery defects are injected independently at eight epsilon;
limits are not adjusted to match observed results.

Analytic cases include affine z=2*x0-x1+7 with covariance [[5,2],[2,4]], yielding
mean 15, variance 16, and rectangular cross moment [8,0]. For x~N(2,0.25),
h(x)=x² gives mean 4.25, variance 4.125, cross moment 1, and statistical residual
variance 0.125; adding R=0.1 yields Omega=0.225. These references do not use the
library's decomposition, Jacobians, or inverse. Signed-weight cases, canonical
root parity, zero/correlated singular noise, angle branch crossings, invalid
settings/priors, overflow, atomic rejection, and repair budget exhaustion are
separate tests. Production and NDEBUG smoke programs instantiate public APIs
without test access macros and with exceptions disabled.

## Validation results

| Check | Result |
|---|---|
| Clang C++17 Debug full suite, including standalone wrappers and production/NDEBUG smoke | 831 passed |
| Prescribed standalone-header skill/script | All 99 headers passed |
| GCC 13.3.0 C++17 Release selected numerical, primitive and ego regressions | 253 GoogleTest cases plus 2 smoke programs passed |
| Clang C++20 Release primitive/ego/smoke checks | 50 passed |
| Repository clang-format 18.1.3 final check | All 18 changed/new C++ files passed |
| Deterministic linear/nonlinear example CSVs versus retained task-1/2 corrected baseline | Both byte-for-byte identical |
| Optional LLVM 18.1.3 clang-tidy, C++17 Debug/Release | 372 inventory entries / 294 distinct analyses; zero diagnostics, failures, skips or missing logs |

The 40 float/double primitive cases include independently checked strict moments
and separately named bounded-recovery fixtures. Strict reference tests assert no
repairs. Recovery assertions cover the original pivot, local scale, correction,
accepted/rejected attempts, per-operation budget, domain, committed status and
coherence after representation conversion. A required error is an expected test
outcome, not an applied correction or a hidden numerical success.

On 2026-11-03 the user changed `AGENTS.md` to make clang-tidy optional, executed
only on explicit request. The final C++17 inventories had completed successfully;
the two in-progress C++20 inventories were stopped at that request. **No complete
four-configuration static-analysis result is claimed.** Omitting further optional
analysis does not leave a required gate incomplete under the revised policy.
The previously prescribed unchanged analysis procedure remains available on demand.

Complete runtime logs, CSV/hash comparisons, commands, tool versions and source
manifests are retained locally in
`build/analysis/ukf-task3-validation-001/`. C++17 final analysis manifests, policy,
configure logs, raw logs and results are under
`build_tidy_17_<Debug|Release>/analysis/ukf-task3-final-002/`. The corresponding
C++20 directories retain incomplete, stopped inventories. The aggregate
`static-analysis-summary.json` distinguishes completed and stopped work.
Earlier focused scans and `final-001` directories are superseded developmental
evidence, not the final result. The last formatting pass changed only alignment
in the two covariance implementation headers; whitespace-stripped text was
verified unchanged. `final-source-manifest.json` records the final C++ source.
Generated logs, CSVs, manifests and runner scripts remain in ignored build storage.

Task 3 is complete under the revised required-check policy. Tasks 4–9, including
runnable UKF/UIF filters and their full runtime acceptance matrix, remain pending.

## Review boundaries

The only new check suppressions are local GoogleTest naming exceptions for the
repository's operation__expectation format and three cognitive-complexity
exceptions for assertion-generated branches in independent multi-output checks.
No numerical check is suppressed. Required template-definition includes carry
local IWYU keep annotations. Neither analysis nor formatting policy changed.

Full matrix composition is confined to full-policy output boundaries. Native
moment/information conversion, canonical-root generation, weighted propagation,
and signed covariance modification use triangular/diagonal factors and fixed
rectangular workspaces. The tests do not implement UKF/UIF correction equations;
those remain tasks 4–7, with public integration and the complete runtime acceptance
matrix deferred to tasks 8–9.
