#include "rover_localization_base/chi_square.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace rover_localization_base
{

namespace
{

// The regularised lower incomplete gamma function P(a, x), by its series for x < a + 1 and by its
// continued fraction otherwise (Numerical Recipes, gser and gcf).
double gamma_p(double a, double x)
{
  if (x <= 0.0) {
    return 0.0;
  }
  const double log_front = -x + a * std::log(x) - std::lgamma(a);
  if (x < a + 1.0) {
    double term = 1.0 / a;
    double sum = term;
    for (int n = 1; n < 1000; ++n) {
      term *= x / (a + n);
      sum += term;
      if (std::fabs(term) < std::fabs(sum) * 1e-16) {
        break;
      }
    }
    return sum * std::exp(log_front);
  }
  const double tiny = 1e-300;
  double b = x + 1.0 - a;
  double c = 1.0 / tiny;
  double d = 1.0 / b;
  double h = d;
  for (int i = 1; i < 1000; ++i) {
    const double an = -i * (i - a);
    b += 2.0;
    d = an * d + b;
    if (std::fabs(d) < tiny) {
      d = tiny;
    }
    c = b + an / c;
    if (std::fabs(c) < tiny) {
      c = tiny;
    }
    d = 1.0 / d;
    const double delta = d * c;
    h *= delta;
    if (std::fabs(delta - 1.0) < 1e-16) {
      break;
    }
  }
  return 1.0 - std::exp(log_front) * h;
}

}  // namespace

double chi_square_quantile(double p, int degrees)
{
  if (degrees < 1 || !(p > 0.0)) {
    throw std::invalid_argument("chi_square_quantile needs p above 0 and 1 or more degrees");
  }
  if (p >= 1.0) {
    return std::numeric_limits<double>::infinity();
  }
  const double a = 0.5 * degrees;
  double low = 0.0;
  double high = degrees + 10.0;
  while (gamma_p(a, 0.5 * high) < p) {
    high *= 2.0;
  }
  for (int i = 0; i < 200; ++i) {
    const double mid = 0.5 * (low + high);
    (gamma_p(a, 0.5 * mid) < p ? low : high) = mid;
  }
  return 0.5 * (low + high);
}

}  // namespace rover_localization_base
