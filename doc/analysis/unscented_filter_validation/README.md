# Unscented filter validation

The default build can exercise UKF and UIF with both full and UD covariance
storage. See the [architecture](architecture.md) for the representation and
numerical assumptions.

From the repository root, configure, build, and run the focused tests:

```sh
cmake -S . -B build -DBUILD_EXAMPLES=ON -DBUILD_HEADER_TESTS=ON
cmake --build build --target test_unscented_integration unscented_smoke unscented_smoke_ndebug
ctest --test-dir build -R 'UnscentedPublic|UnscentedIntegration|unscented_smoke' --output-on-failure
```

These targets cover the following cases:

- Correlated covariance reconstruction with negative central weights, and
  independent joint ego moments with zero, rank-one, and full-rank noise.
- Mounted bearing correction across the angle branch cut, compared with an
  independently calculated posterior.
- Repeated CV and CA affine agreement with EKF and IF, plus four-variant parity
  for nonlinear observations. The test exercises all six built-in observation
  models and a stacked update.
- Forward-only prediction and square observation. Prediction takes
  `x=1,P=0.0375` to `x=2,P=0.25` with additive process noise. Correction uses
  the independently calculated `zMean=4.25,Pxz=1,S=4.225`.
- Rejected transform settings and a singular information prior.
- Public example instantiations for all four variants, without `TEST_BUILD`,
  with exceptions disabled, and with explicit NDEBUG coverage.

The moment and parity fixtures use absolute tolerances of 1e-9 or tighter.
[Task 1 and 2 references](task12/README.md) document the retained ego-motion
corrections and the independent finite-difference reference script.

## Verification

| Configuration | Result |
| --- | --- |
| Clang, C++17, Debug | 815 CTest cases passed, including 106 standalone-header checks and 15 unscented tests |
| GCC, C++20, Release | All 15 focused unscented tests passed |
