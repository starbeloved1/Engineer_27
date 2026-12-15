#pragma once
#include <limits>
namespace engineer_mtc::pick
{
struct SearchPolicy
{
  double timeout{}, improvement{};
  unsigned minimum{}, stagnation{}, effective{}, stalled{};
  bool early{};
  double reference = std::numeric_limits<double>::infinity();

  bool observe(unsigned before, unsigned count, double cost)
  {
    if (before == count)
      return false;
    if (!effective++ || cost <= reference * (1. - improvement))
    {
      reference = cost;
      stalled = 0;
    }
    else
      ++stalled;
    return early && count >= minimum && stalled >= stagnation;
  }
};
} // namespace engineer_mtc::pick
