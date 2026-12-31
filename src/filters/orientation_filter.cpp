/**
 * @file orientation_filter.cpp
 * @brief The choice of the filter.
 */

#include "filters/orientation_filter.hpp"

#include "filters/complementary_filter.hpp"
#include "filters/vqf_filter.hpp"

namespace xsens_mtw_client
{

std::unique_ptr<OrientationFilter> makeOrientationFilter(
  Filter filter, bool magnetic_heading, double rate)
{
  switch (filter) {
    case Filter::VQF:
      return std::make_unique<VqfFilter>(magnetic_heading, rate);
    case Filter::COMPLEMENTARY:
      return std::make_unique<ComplementaryFilter>(rate);
    case Filter::XSENS_HUMAN: /* the library of Xsens calculates these two */
    case Filter::XSENS_VRU:
    case Filter::NONE:
      break;
  }
  return nullptr;
}

}  // namespace xsens_mtw_client
