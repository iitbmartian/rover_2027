// The quantile of the chi-square distribution, for the outlier gate of a filter. No ROS.
#pragma once

namespace rover_localization_base
{

// The value below which a chi-square variable with `degrees` degrees of freedom stays with
// probability `p` (0 < p < 1). Infinity for p >= 1.
double chi_square_quantile(double p, int degrees);

}  // namespace rover_localization_base
