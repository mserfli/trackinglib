#ifndef BD748012_75B1_4D3B_92BA_BB7239E68CD5
#define BD748012_75B1_4D3B_92BA_BB7239E68CD5

#include "trackingLib/base/first_include.h" // IWYU pragma: keep

#include <cstdlib>
#include <iostream>
#include <utility>

/// \brief Unwrap a checked result, printing its error and exiting on failure.
/// \tparam T Value type returned by the factory.
/// \tparam E Error enum type returned by the factory.
/// \param[in] result Factory result to check and unwrap.
/// \return The successfully constructed value.
template <typename T, typename E>
auto checkedValue(tl::expected<T, E> result) -> T
{
  if (!result.has_value())
  {
    std::cerr << "Construction failed: " << static_cast<int>(result.error()) << '\n';
    std::exit(EXIT_FAILURE);
  }

  return std::move(result).value();
}

#endif // BD748012_75B1_4D3B_92BA_BB7239E68CD5
