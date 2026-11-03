#ifndef TRACKINGLIB_UNSCENTED_INFORMATION_FILTER_H
#define TRACKINGLIB_UNSCENTED_INFORMATION_FILTER_H

#include "base/first_include.h" // IWYU pragma: keep

namespace tracking
{
namespace filter
{
/// \brief Scaled unscented information filter; stores y=Y*x and Y=P inverse.
/// \tparam CovarianceMatrixPolicy_ Full or native UDU storage policy
template <typename CovarianceMatrixPolicy_>
class UnscentedInformationFilter;
} // namespace filter
} // namespace tracking

#endif
