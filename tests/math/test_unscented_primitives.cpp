#include <gtest/gtest.h>
#include "base/atomic_types.h"
#include "filter/unscented_transform.h"
#include "math/linalg/conversions/checked_representation_conversions.h"
#include "math/linalg/covariance_matrix_factored.h"
#include "math/linalg/covariance_matrix_full.h"
#include "math/linalg/diagonal_matrix.h"
#include "math/linalg/errors.h"
#include "math/linalg/matrix.h"
#include "math/linalg/modified_gram_schmidt.h"
#include "math/linalg/numerical_policy.h"
#include "math/linalg/square_matrix.h"
#include "math/linalg/triangular_matrix.h"
#include "math/linalg/vector.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace math = tracking::math;
namespace ut   = tracking::filter::unscented;
namespace cvt  = tracking::math::conversions;

/// \brief Independent scalar comparison, precision-scaled before test execution.
/// \tparam T Scalar.
/// \param[in] actual Observed value.
/// \param[in] expected Analytic reference.
template <typename T>
void expectScalar(T actual, T expected)
{
  const T tolerance = T{512} * std::numeric_limits<T>::epsilon() * std::max(T{1}, std::abs(expected));
  EXPECT_NEAR(actual, expected, tolerance);
}

template <typename T>
class UnscentedPrimitives: public ::testing::Test
{
};
using Scalars = ::testing::Types<float, double>;
TYPED_TEST_SUITE(UnscentedPrimitives, Scalars);

// Required repository operation__expectation naming convention.
TYPED_TEST(UnscentedPrimitives,
           Weights__ValidateActualDimensionAndSignedCentral) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T           = TypeParam;
  const auto normal = ut::Weights<T, 2>::TryCreate();
  ASSERT_TRUE(normal);
  expectScalar(normal->scale(), T{2});
  expectScalar(normal->mean(0), T{0});
  expectScalar(normal->covariance(0), T{2});
  const auto negative = ut::Weights<T, 1>::TryCreate({T{0.5}, T{0}, T{0}});
  ASSERT_TRUE(negative);
  EXPECT_LT(negative->covariance(0), T{0});
  EXPECT_FALSE((ut::Weights<T, 1>::TryCreate({T{0}, T{2}, T{0}})));
  EXPECT_FALSE((ut::Weights<T, 1>::TryCreate({T{1}, T{2}, T{-1}})));
  EXPECT_TRUE((ut::Weights<T, 2>::TryCreate({T{1}, T{2}, T{-1}})));
  EXPECT_FALSE((ut::Weights<T, 2>::TryCreate({std::numeric_limits<T>::infinity(), T{2}, T{0}})));
  EXPECT_FALSE((ut::Weights<T, 2>::TryCreate({T{1}, std::numeric_limits<T>::quiet_NaN(), T{0}})));
  EXPECT_FALSE((ut::Weights<T, 2>::TryCreate({std::numeric_limits<T>::max(), T{2}, T{0}})));
}

// Required repository naming convention; assertions implement independent element checks.
TYPED_TEST(
    UnscentedPrimitives,
    WeightedFactors__ReconstructSignedColumnsAndMatchFull) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T = TypeParam;
  // clang-format off
  const auto columns = math::Matrix<T, 2, 4, true>::FromList({{2, 1, 1, 1}, {0, 2, 1, 0}}).value();
  const auto weights = math::DiagonalMatrix<T, 4>::FromList({1, 1, 1, T{-0.5}}).value();
  // clang-format on
  math::CovarianceMatrixFactored<T, 2> factors{};
  math::CovarianceMatrixFull<T, 2>     full{};
  math::NumericalReport<T>             factorReport{};
  math::NumericalReport<T>             fullReport{};
  ASSERT_TRUE(factors.assignWeighted_checked(factorReport, columns, weights));
  ASSERT_TRUE(full.assignWeighted_checked(fullReport, columns, weights));
  const auto reconstructed = factors();
  expectScalar(reconstructed.at_unsafe(0, 0), T{5.5});
  expectScalar(reconstructed.at_unsafe(0, 1), T{3});
  expectScalar(reconstructed.at_unsafe(1, 1), T{5});
  for (sint32 i = 0; i < 2; ++i)
  {
    for (sint32 j = 0; j < 2; ++j)
    {
      expectScalar(full.at_unsafe(i, j), reconstructed.at_unsafe(i, j));
    }
  }
  EXPECT_EQ(factorReport.accepted, 0U);
}

// Required repository naming convention.
// NOLINTNEXTLINE(readability-function-cognitive-complexity) -- Assertion macros add branches to independent checks.
TYPED_TEST(
    UnscentedPrimitives,
    CanonicalRoots__AgreeAcrossStorageAndRepresentations) // NOLINT(google-readability-avoid-underscore-in-googletest-name,readability-function-cognitive-complexity)
                                                          // -- Assertion macros add branches to independent checks.
{
  using T                                = TypeParam;
  const auto                           p = math::CovarianceMatrixFull<T, 2>::FromList({{5, 2}, {2, 4}}).value();
  const auto                           x = math::Vector<T, 2>::FromList({3, -2}).value();
  math::CovarianceMatrixFactored<T, 2> factors{};
  math::CovarianceMatrixFactored<T, 2> information{};
  math::CovarianceMatrixFactored<T, 2> decoded{};
  math::CovarianceMatrixFull<T, 2>     fullInformation{};
  math::CovarianceMatrixFull<T, 2>     fullDecoded{};
  math::Vector<T, 2>                   y{};
  math::Vector<T, 2>                   decodedX{};
  math::Vector<T, 2>                   fullY{};
  math::Vector<T, 2>                   fullX{};
  math::NumericalReport<T>             report{};
  ASSERT_TRUE(cvt::FactoredFromFull(factors, report, p));
  ASSERT_TRUE(cvt::InformationFromMoment(y, information, report, x, factors));
  ASSERT_TRUE(cvt::MomentFromInformation(decodedX, decoded, report, y, information));
  ASSERT_TRUE(cvt::InformationFromMoment(fullY, fullInformation, report, x, p));
  ASSERT_TRUE(cvt::MomentFromInformation(fullX, fullDecoded, report, fullY, fullInformation));
  math::Matrix<T, 2, 2, true> rootFull{};
  math::Matrix<T, 2, 2, true> rootFactors{};
  math::Matrix<T, 2, 2, true> rootInformation{};
  ASSERT_TRUE(cvt::RootFromMoment(rootFull, report, p));
  ASSERT_TRUE(cvt::RootFromMoment(rootFactors, report, factors));
  ASSERT_TRUE(cvt::RootFromMoment(rootInformation, report, decoded));
  math::Matrix<T, 2, 2, true> rootDirectInformation{};
  math::Matrix<T, 2, 2, true> rootFullInformation{};
  ASSERT_TRUE(cvt::RootFromInformation(rootDirectInformation, report, information));
  ASSERT_TRUE(cvt::RootFromInformation(rootFullInformation, report, fullInformation));
  expectScalar(rootFull.at_unsafe(0, 0), T{2});
  expectScalar(rootFull.at_unsafe(0, 1), T{1});
  expectScalar(rootFull.at_unsafe(1, 1), T{2});
  for (sint32 i = 0; i < 2; ++i)
  {
    expectScalar(decodedX.at_unsafe(i), x.at_unsafe(i));
    expectScalar(fullX.at_unsafe(i), x.at_unsafe(i));
    expectScalar(fullY.at_unsafe(i), y.at_unsafe(i));
    for (sint32 j = 0; j < 2; ++j)
    {
      expectScalar(rootFull.at_unsafe(i, j), rootFactors.at_unsafe(i, j));
      expectScalar(rootFull.at_unsafe(i, j), rootInformation.at_unsafe(i, j));
      expectScalar(rootFull.at_unsafe(i, j), rootDirectInformation.at_unsafe(i, j));
      expectScalar(rootFull.at_unsafe(i, j), rootFullInformation.at_unsafe(i, j));
      expectScalar(fullDecoded.at_unsafe(i, j), p.at_unsafe(i, j));
    }
  }
  EXPECT_EQ(report.accepted, 0U);
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    AffineTransform__ExactMeanCovarianceAndRectangularCrossMoment) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const auto               weights = ut::Weights<T, 2>::TryCreate().value();
  const auto               p       = math::CovarianceMatrixFull<T, 2>::FromList({{5, 2}, {2, 4}}).value();
  const auto               x       = math::Vector<T, 2>::FromList({3, -2}).value();
  ut::Cloud<T, 2, 2>       points{};
  ut::Cloud<T, 2, 2>       dx{};
  ut::Cloud<T, 1, 2>       observations{};
  ut::Cloud<T, 1, 2>       dz{};
  math::Vector<T, 2>       meanX{};
  math::Vector<T, 1>       meanZ{};
  math::NumericalReport<T> report{};
  ASSERT_TRUE(ut::SigmaFromMoment(points, report, x, p, weights));
  for (sint32 k = 0; k < 5; ++k)
  {
    observations.at_unsafe(0, k) = T{2} * points.at_unsafe(0, k) - points.at_unsafe(1, k) + T{7};
  }
  ASSERT_TRUE(ut::MeanAndDeviations(meanX, dx, report, points, weights));
  ASSERT_TRUE(ut::MeanAndDeviations(meanZ, dz, report, observations, weights));
  math::Matrix<T, 2, 1, true> cross{};
  math::Matrix<T, 1, 1, true> variance{};
  ASSERT_TRUE(ut::CrossMoment(cross, report, dx, dz, weights));
  ASSERT_TRUE(ut::CrossMoment(variance, report, dz, dz, weights));
  expectScalar(meanZ.at_unsafe(0), T{15});
  expectScalar(cross.at_unsafe(0, 0), T{8});
  expectScalar(cross.at_unsafe(1, 0), T{0});
  expectScalar(variance.at_unsafe(0, 0), T{16});
}

// Required repository naming convention.
// NOLINTNEXTLINE(readability-function-cognitive-complexity) -- Assertion macros add branches to independent checks.
TYPED_TEST(
    UnscentedPrimitives,
    SquaredObservation__AnalyticNonlinearMomentsAndNonzeroResidual) // NOLINT(google-readability-avoid-underscore-in-googletest-name,readability-function-cognitive-complexity)
                                                                    // -- Assertion macros add branches to independent checks.
{
  using T                          = TypeParam;
  const auto               weights = ut::Weights<T, 1>::TryCreate().value();
  const auto               p       = math::CovarianceMatrixFull<T, 1>::FromList({{T{0.25}}}).value();
  const auto               x       = math::Vector<T, 1>::FromList({2}).value();
  ut::Cloud<T, 1, 1>       points{};
  ut::Cloud<T, 1, 1>       values{};
  ut::Cloud<T, 1, 1>       dx{};
  ut::Cloud<T, 1, 1>       dz{};
  ut::Cloud<T, 1, 1>       residual{};
  math::Vector<T, 1>       meanX{};
  math::Vector<T, 1>       meanZ{};
  math::NumericalReport<T> report{};
  ASSERT_TRUE(ut::SigmaFromMoment(points, report, x, p, weights));
  for (sint32 k = 0; k < 3; ++k)
  {
    values.at_unsafe(0, k) = points.at_unsafe(0, k) * points.at_unsafe(0, k);
  }
  ASSERT_TRUE(ut::MeanAndDeviations(meanX, dx, report, points, weights));
  ASSERT_TRUE(ut::MeanAndDeviations(meanZ, dz, report, values, weights));
  math::Matrix<T, 1, 1, true> cross{};
  math::Matrix<T, 1, 1, true> variance{};
  math::Matrix<T, 1, 1, true> residualVariance{};
  ASSERT_TRUE(ut::CrossMoment(cross, report, dx, dz, weights));
  ASSERT_TRUE(ut::CrossMoment(variance, report, dz, dz, weights));
  for (sint32 k = 0; k < 3; ++k)
  {
    residual.at_unsafe(0, k) = dz.at_unsafe(0, k) - T{4} * dx.at_unsafe(0, k);
  }
  ASSERT_TRUE(ut::CrossMoment(residualVariance, report, residual, residual, weights));
  expectScalar(meanZ.at_unsafe(0), T{4.25});
  expectScalar(cross.at_unsafe(0, 0), T{1});
  expectScalar(variance.at_unsafe(0, 0), T{4.125});
  expectScalar(residualVariance.at_unsafe(0, 0), T{0.125});
  expectScalar(residualVariance.at_unsafe(0, 0) + T{0.1}, T{0.225});
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    NegativeCentralWeight__MatchesDirectMomentWithoutClipping) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const auto               weights = ut::Weights<T, 1>::TryCreate({T{0.5}, T{0}, T{0}}).value();
  const auto               p       = math::CovarianceMatrixFull<T, 1>::FromList({{T{0.25}}}).value();
  const auto               x       = math::Vector<T, 1>::FromList({2}).value();
  ut::Cloud<T, 1, 1>       points{};
  ut::Cloud<T, 1, 1>       values{};
  ut::Cloud<T, 1, 1>       dz{};
  math::Vector<T, 1>       mean{};
  math::NumericalReport<T> report{};
  ASSERT_TRUE(ut::SigmaFromMoment(points, report, x, p, weights));
  for (sint32 k = 0; k < 3; ++k)
  {
    values.at_unsafe(0, k) = points.at_unsafe(0, k) * points.at_unsafe(0, k);
  }
  ASSERT_TRUE(ut::MeanAndDeviations(mean, dz, report, values, weights));
  math::CovarianceMatrixFactored<T, 1> factors{};
  ASSERT_TRUE(factors.assignWeighted_checked(report, dz, weights.diagonal()));
  expectScalar(mean.at_unsafe(0), T{4.25});
  expectScalar(factors.D().at_unsafe(0), T{4});
  EXPECT_EQ(report.accepted, 0U);
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    SemidefiniteNoise__PreservesCorrelatedAndZeroRankExactly) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                                         = TypeParam;
  const auto                                noise = math::SquareMatrix<T, 2, true>::FromList({{4, 2}, {2, 1}}).value();
  math::TriangularMatrix<T, 2, false, true> u{};
  math::DiagonalMatrix<T, 2>                d{};
  math::NumericalReport<T>                  report{};
  const math::NumericalOptions<T>           recovery{true};
  ASSERT_TRUE(noise.decomposeUDUT_checked(u, d, report, recovery, true));
  EXPECT_EQ(d.at_unsafe(0), T{0});
  math::Matrix<T, 2, 2, true> root{};
  ASSERT_TRUE(cvt::RootFromFactors(root, report, u, d, true));
  EXPECT_EQ(root.at_unsafe(0, 0), T{0});
  expectScalar(root.at_unsafe(0, 1), T{2});
  expectScalar(root.at_unsafe(1, 1), T{1});
  ASSERT_TRUE(
      (math::ModifiedGramSchmidt<T, 2>::run_checked(u, d, report, root, math::DiagonalMatrix<T, 2>::Identity(), recovery, true)));
  EXPECT_EQ(d.at_unsafe(0), T{0});
  const math::Matrix<T, 2, 2, true> zero{};
  ASSERT_TRUE(
      (math::ModifiedGramSchmidt<T, 2>::run_checked(u, d, report, zero, math::DiagonalMatrix<T, 2>::Identity(), recovery, true)));
  EXPECT_EQ(d.at_unsafe(0), T{0});
  EXPECT_EQ(d.at_unsafe(1), T{0});
  EXPECT_EQ(report.attempts, 0U);
}

// Required repository naming convention.
// NOLINTNEXTLINE(readability-function-cognitive-complexity) -- Assertion macros add branches to independent checks.
TYPED_TEST(
    UnscentedPrimitives,
    JointSigmaDimension__RetainsZeroEgoColumnsAndUnwrappedState) // NOLINT(google-readability-avoid-underscore-in-googletest-name,readability-function-cognitive-complexity)
                                                                 // -- Assertion macros add branches to independent checks.
{
  using T                             = TypeParam;
  const auto                  weights = ut::Weights<T, 4>::TryCreate().value();
  math::Matrix<T, 4, 4, true> root{};
  root.at_unsafe(0, 0)          = T{2};
  const auto               mean = math::Vector<T, 4>::FromList({10, 0, 0, 0}).value();
  ut::Cloud<T, 4, 4>       points{};
  ut::Cloud<T, 4, 4>       deviations{};
  math::Vector<T, 4>       result{};
  math::NumericalReport<T> report{};
  ASSERT_TRUE(ut::SigmaFromRoot(points, report, mean, root, weights));
  EXPECT_EQ(points.at_unsafe(0, 1), T{14});
  EXPECT_EQ(points.at_unsafe(0, 5), T{6});
  for (sint32 k = 2; k < 5; ++k)
  {
    EXPECT_EQ(points.at_unsafe(0, k), T{10});
  }
  ASSERT_TRUE(ut::MeanAndDeviations(result, deviations, report, points, weights));
  EXPECT_EQ(result.at_unsafe(0), T{10});
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    AngularChart__WrapsBranchCutAndRejectsAmbiguityAtomically) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const auto               weights = ut::Weights<T, 1>::TryCreate().value();
  const T                  pi      = std::acos(T{-1});
  auto                     points  = ut::Cloud<T, 1, 1>::FromList({{pi - T{0.1}, -pi + T{0.1}, pi - T{0.3}}}).value();
  math::Vector<T, 1>       mean{};
  ut::Cloud<T, 1, 1>       deviations{};
  math::NumericalReport<T> report{};
  ASSERT_TRUE(ut::MeanAndDeviations(mean, deviations, report, points, weights, {true}));
  expectScalar(mean.at_unsafe(0), pi - T{0.1});
  expectScalar(deviations.at_unsafe(0, 1), T{0.2});
  expectScalar(deviations.at_unsafe(0, 2), T{-0.2});
  const auto oldMean       = mean;
  const auto oldDeviations = deviations;
  points.at_unsafe(0, 1)   = T{0};
  const auto status        = ut::MeanAndDeviations(mean, deviations, report, points, weights, {true});
  ASSERT_FALSE(status);
  EXPECT_EQ(status.error(), math::Errors::ambiguous_angular_chart);
  EXPECT_EQ(mean.at_unsafe(0), oldMean.at_unsafe(0));
  EXPECT_EQ(deviations.at_unsafe(0, 1), oldDeviations.at_unsafe(0, 1));
  EXPECT_FALSE(report.committed);
}

// Required repository naming convention.
TYPED_TEST(UnscentedPrimitives,
           SmallPositivePivots__NeverClampedInStrictMode) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                                   = TypeParam;
  const T                              tiny = T{1e-20};
  const auto                           p    = math::CovarianceMatrixFull<T, 2>::FromList({{tiny, 0}, {0, T{1e20}}}).value();
  math::CovarianceMatrixFactored<T, 2> factors{};
  math::NumericalReport<T>             report{};
  ASSERT_TRUE(cvt::FactoredFromFull(factors, report, p));
  EXPECT_EQ(factors.D().at_unsafe(0), tiny);
  const auto                  a = math::TriangularMatrix<T, 2, false, true>::FromList({{tiny, 0}, {0, 1}}).value();
  const auto                  b = math::Matrix<T, 2, 1, true>::FromList({{tiny}, {2}}).value();
  math::Matrix<T, 2, 1, true> solution{};
  ASSERT_TRUE(a.solve_checked(solution, report, b));
  EXPECT_EQ(solution.at_unsafe(0, 0), T{1});
  EXPECT_EQ(report.accepted, 0U);
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    RankUpdate__MatchesIndependentAdditionAndRejectsMaterialDowndate) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                    = TypeParam;
  auto                     p = math::CovarianceMatrixFactored<T, 2>::Identity();
  const auto               v = math::Vector<T, 2>::FromList({1, 2}).value();
  math::NumericalReport<T> report{};
  ASSERT_TRUE(p.rank1Update_checked(report, T{2}, v));
  auto full = p();
  expectScalar(full.at_unsafe(0, 0), T{3});
  expectScalar(full.at_unsafe(0, 1), T{4});
  expectScalar(full.at_unsafe(1, 1), T{9});
  const auto before = p;
  report            = {};
  const auto status = p.rank1Update_checked(report, T{-100}, v, {true});
  ASSERT_FALSE(status);
  EXPECT_EQ(status.error(), math::Errors::recovery_limit_exceeded);
  EXPECT_EQ(report.outcome, math::NumericalOutcome::rejected);
  EXPECT_FALSE(report.committed);
  EXPECT_EQ(report.attempts, 1U);
  EXPECT_FALSE(report.interventions.at(0).accepted);
  EXPECT_EQ(p.D().at_unsafe(0), before.D().at_unsafe(0));
  EXPECT_EQ(p.U().at_unsafe(0, 1), before.U().at_unsafe(0, 1));
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    Recovery__ReportsBoundedRepairAndPreservesFullFactorCoherence) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const T                  epsilon = std::numeric_limits<T>::epsilon();
  const T                  weight  = -(T{1} + T{8} * epsilon);
  const auto               v       = math::Vector<T, 2>::FromList({1, 0}).value();
  auto                     factors = math::CovarianceMatrixFactored<T, 2>::Identity();
  auto                     full    = math::CovarianceMatrixFull<T, 2>::Identity();
  math::NumericalReport<T> strict{};
  math::NumericalReport<T> repaired{};
  math::NumericalReport<T> fullReport{};
  EXPECT_FALSE(factors.rank1Update_checked(strict, weight, v));
  EXPECT_EQ(factors.D().at_unsafe(0), T{1});
  ASSERT_TRUE(factors.rank1Update_checked(repaired, weight, v, {true}));
  ASSERT_TRUE(full.rank1Update_checked(fullReport, weight, v, {true}));
  EXPECT_EQ(repaired.outcome, math::NumericalOutcome::regularized);
  EXPECT_TRUE(repaired.committed);
  ASSERT_EQ(repaired.accepted, 1U);
  const auto event = repaired.interventions.at(0);
  EXPECT_EQ(event.stage, math::NumericalStage::rank_update);
  EXPECT_EQ(event.pivot, 0);
  EXPECT_EQ(event.original, -T{8} * epsilon);
  EXPECT_GT(event.correction, T{0});
  EXPECT_LE(event.correction / event.scale, T{128} * epsilon);
  EXPECT_TRUE(event.accepted);
  EXPECT_EQ(full.at_unsafe(0, 0), factors.D().at_unsafe(0));
  const auto                           x = math::Vector<T, 2>::FromList({2, -1}).value();
  math::Vector<T, 2>                   y{};
  math::Vector<T, 2>                   decodedX{};
  math::CovarianceMatrixFactored<T, 2> information{};
  math::CovarianceMatrixFactored<T, 2> decoded{};
  math::NumericalReport<T>             conversion{};
  ASSERT_TRUE(cvt::InformationFromMoment(y, information, conversion, x, factors));
  ASSERT_TRUE(cvt::MomentFromInformation(decodedX, decoded, conversion, y, information));
  expectScalar(decodedX.at_unsafe(0), T{2});
  expectScalar(decodedX.at_unsafe(1), T{-1});
  EXPECT_NEAR(decoded.D().at_unsafe(0), factors.D().at_unsafe(0), T{512} * epsilon * factors.D().at_unsafe(0));
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    RecoveryBudget__RetainsAttemptedRepairsOnAtomicRejection) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T = TypeParam;
  // Positive identity, followed by two exact-cancellation downdates.
  const auto                      columns = math::Matrix<T, 2, 4, true>::FromList({{1, 0, 1, 0}, {0, 1, 0, 1}}).value();
  const auto                      weights = math::DiagonalMatrix<T, 4>::FromList({1, 1, -1, -1}).value();
  auto                            factors = math::CovarianceMatrixFactored<T, 2>::Identity();
  math::NumericalReport<T>        report{};
  const math::NumericalOptions<T> options{true, T{64} * std::numeric_limits<T>::epsilon(), 1U};
  EXPECT_FALSE(factors.assignWeighted_checked(report, columns, weights, options));
  EXPECT_EQ(report.accepted, 1U);
  EXPECT_EQ(report.attempts, 2U);
  EXPECT_FALSE(report.interventions.at(1).accepted);
  EXPECT_FALSE(report.committed);
  EXPECT_EQ(factors.D().at_unsafe(0), T{1});
  EXPECT_EQ(factors.D().at_unsafe(1), T{1});
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    InvalidInputs__RejectWithoutChangingAnyNumericalOutputs) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T           = TypeParam;
  auto p            = math::CovarianceMatrixFull<T, 2>::Identity();
  auto information  = p;
  auto x            = math::Vector<T, 2>::FromList({1, 2}).value();
  auto y            = x;
  p.at_unsafe(0, 0) = T{0};
  math::NumericalReport<T> report{};
  EXPECT_FALSE(cvt::InformationFromMoment(y, information, report, x, p, {true}));
  EXPECT_EQ(y.at_unsafe(0), T{1});
  EXPECT_EQ(information.at_unsafe(0, 0), T{1});
  p.at_unsafe(0, 0) = std::numeric_limits<T>::quiet_NaN();
  EXPECT_FALSE(cvt::InformationFromMoment(y, information, report, x, p));
  EXPECT_EQ(report.reason, math::Errors::nonfinite_input);
  const auto singular = math::CovarianceMatrixFull<T, 2>{};
  EXPECT_FALSE(cvt::MomentFromInformation(x, p, report, y, singular, {true}));
  EXPECT_EQ(x.at_unsafe(0), T{1});
  const auto                  zero   = math::TriangularMatrix<T, 2, false, true>{};
  math::Matrix<T, 2, 1, true> output = x;
  EXPECT_FALSE(zero.solve_checked(output, report, x));
  EXPECT_EQ(output.at_unsafe(0, 0), T{1});
  auto factors = math::CovarianceMatrixFactored<T, 2>::Identity();
  EXPECT_FALSE(factors.rank1Update_checked(report, T{1}, x, {true, T{1}, 4U}));
  EXPECT_EQ(report.reason, math::Errors::invalid_numerical_policy);
  x.at_unsafe(1) = std::numeric_limits<T>::infinity();
  EXPECT_FALSE(factors.rank1Update_checked(report, T{0}, x));
  EXPECT_EQ(factors.D().at_unsafe(0), T{1});
}

// Required repository naming convention.
TYPED_TEST(UnscentedPrimitives,
           Overflow__RejectsFiniteInputsWithAtomicOutput) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const auto               weights = ut::Weights<T, 1>::TryCreate().value();
  auto                     points  = ut::Cloud<T, 1, 1>::FromList({{1, 2, 3}}).value();
  const auto               before  = points;
  const auto               mean    = math::Vector<T, 1>::FromList({std::numeric_limits<T>::max()}).value();
  const auto               root    = math::Matrix<T, 1, 1, true>::FromList({{std::numeric_limits<T>::max()}}).value();
  math::NumericalReport<T> report{};
  EXPECT_FALSE(ut::SigmaFromRoot(points, report, mean, root, weights));
  EXPECT_EQ(report.reason, math::Errors::nonfinite_arithmetic);
  EXPECT_EQ(points.at_unsafe(0, 0), before.at_unsafe(0, 0));
  auto factors = math::CovarianceMatrixFactored<T, 1>::Identity();
  EXPECT_FALSE(factors.rank1Update_checked(report, T{1}, mean));
  EXPECT_EQ(factors.D().at_unsafe(0), T{1});
}

// Required repository naming convention.
TYPED_TEST(UnscentedPrimitives,
           RecoveryScale__UsesLocalCoordinateUnits) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                                      = TypeParam;
  const T                              small   = std::ldexp(T{1}, -40);
  const T                              large   = std::ldexp(T{1}, 40);
  const T                              epsilon = std::numeric_limits<T>::epsilon();
  const auto                           p       = math::CovarianceMatrixFull<T, 2>::FromList({{small, 0}, {0, large}}).value();
  const auto                           column  = math::Vector<T, 2>::FromList({std::ldexp(T{1}, -20), 0}).value();
  math::CovarianceMatrixFactored<T, 2> factors{};
  math::NumericalReport<T>             report{};
  ASSERT_TRUE(cvt::FactoredFromFull(factors, report, p));
  report = {};
  ASSERT_TRUE(factors.rank1Update_checked(report, -(T{1} + T{8} * epsilon), column, {true}));
  EXPECT_GT(factors.D().at_unsafe(0), T{0});
  EXPECT_LT(factors.D().at_unsafe(0), epsilon);
  EXPECT_EQ(factors.D().at_unsafe(1), large);
  const auto event = report.interventions.at(0);
  EXPECT_LE(event.correction / event.scale, T{128} * epsilon);
  EXPECT_NEAR(event.scale, T{2} * small, T{16} * epsilon * small);
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    NoiseRecovery__RepairsNegativeRoundoffToZeroWithoutInventingRank) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const T                  epsilon = std::numeric_limits<T>::epsilon();
  const auto               noise   = math::SquareMatrix<T, 2, true>::FromList({{T{1} - T{8} * epsilon, 1}, {1, 1}}).value();
  auto                     u       = math::TriangularMatrix<T, 2, false, true>::Identity();
  auto                     d       = math::DiagonalMatrix<T, 2>::Identity();
  math::NumericalReport<T> report{};
  report.domain = math::NumericalDomain::noise;
  EXPECT_FALSE(noise.decomposeUDUT_checked(u, d, report, {}, true));
  EXPECT_EQ(d.at_unsafe(0), T{1});
  report        = {};
  report.domain = math::NumericalDomain::noise;
  ASSERT_TRUE(noise.decomposeUDUT_checked(u, d, report, {true}, true));
  EXPECT_EQ(d.at_unsafe(0), T{0});
  EXPECT_EQ(d.at_unsafe(1), T{1});
  EXPECT_EQ(report.interventions.at(0).domain, math::NumericalDomain::noise);
  EXPECT_EQ(report.interventions.at(0).correction, T{8} * epsilon);
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    RepresentationConversion__SupportsAliasingAndRejectsLateOverflowAtomically) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                    = TypeParam;
  auto                     p = math::CovarianceMatrixFull<T, 1>::FromList({{T{0.25}}}).value();
  auto                     x = math::Vector<T, 1>::FromList({2}).value();
  math::NumericalReport<T> report{};
  ASSERT_TRUE(cvt::InformationFromMoment(x, p, report, x, p));
  EXPECT_EQ(x.at_unsafe(0), T{8});
  EXPECT_EQ(p.at_unsafe(0, 0), T{4});
  ASSERT_TRUE(cvt::MomentFromInformation(x, p, report, x, p));
  EXPECT_EQ(x.at_unsafe(0), T{2});
  EXPECT_EQ(p.at_unsafe(0, 0), T{0.25});
  const auto badMean = math::Vector<T, 1>::FromList({std::numeric_limits<T>::max()}).value();
  EXPECT_FALSE(cvt::InformationFromMoment(x, p, report, badMean, p));
  EXPECT_FALSE(report.committed);
  EXPECT_EQ(x.at_unsafe(0), T{2});
  EXPECT_EQ(p.at_unsafe(0, 0), T{0.25});
}

// Required repository naming convention.
TYPED_TEST(
    UnscentedPrimitives,
    SignedColumns__RejectInvalidMomentAndNonfiniteInputsAtomically) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  auto                     columns = math::Matrix<T, 1, 2, true>::FromList({{1, 1}}).value();
  const auto               weights = math::DiagonalMatrix<T, 2>::FromList({1, -2}).value();
  auto                     factors = math::CovarianceMatrixFactored<T, 1>::Identity();
  auto                     full    = math::CovarianceMatrixFull<T, 1>::Identity();
  math::NumericalReport<T> report{};
  EXPECT_FALSE(factors.assignWeighted_checked(report, columns, weights));
  EXPECT_EQ(report.reason, math::Errors::signed_downdate_failed);
  EXPECT_EQ(factors.D().at_unsafe(0), T{1});
  EXPECT_FALSE(full.assignWeighted_checked(report, columns, weights));
  EXPECT_EQ(full.at_unsafe(0, 0), T{1});
  columns.at_unsafe(0, 0) = std::numeric_limits<T>::infinity();
  EXPECT_FALSE(factors.assignWeighted_checked(report, columns, weights));
  EXPECT_EQ(report.reason, math::Errors::nonfinite_input);
  EXPECT_EQ(factors.D().at_unsafe(0), T{1});
}

// Required repository naming convention.
TYPED_TEST(UnscentedPrimitives,
           AngularChart__RejectsSignedMeanOutsideAnchorChart) // NOLINT(google-readability-avoid-underscore-in-googletest-name)
{
  using T                          = TypeParam;
  const auto               weights = ut::Weights<T, 1>::TryCreate({T{0.5}, T{0}, T{0}}).value();
  const auto               points  = ut::Cloud<T, 1, 1>::FromList({{0, 1, 1}}).value();
  auto                     mean    = math::Vector<T, 1>::FromList({7}).value();
  ut::Cloud<T, 1, 1>       deviations{};
  math::NumericalReport<T> report{};
  EXPECT_FALSE(ut::MeanAndDeviations(mean, deviations, report, points, weights, {true}));
  EXPECT_EQ(report.reason, math::Errors::ambiguous_angular_chart);
  EXPECT_EQ(mean.at_unsafe(0), T{7});
}
