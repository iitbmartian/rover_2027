#include "rover_histogram_filter/grid.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

#include "rover_localization_base/angles.hpp"

namespace rover_histogram_filter
{

namespace
{

constexpr double kTwoPi = 2.0 * rover_localization_base::kPi;
constexpr double kMinMass = 1e-12;
// cells, the blur is applied once the collected spread reaches this
constexpr double kMinBlur = 0.4;

// a moved by whole cells on its two spatial axes: what leaves is dropped, what enters is 0
void shift_plane(const double * from, double * to, int h, int w, int dy, int dx)
{
  std::fill(to, to + static_cast<size_t>(h) * w, 0.0);
  if (std::abs(dy) >= h || std::abs(dx) >= w) {
    return;
  }
  for (int i = std::max(0, dy); i < std::min(h, h + dy); ++i) {
    const double * src = from + static_cast<size_t>(i - dy) * w;
    double * dst = to + static_cast<size_t>(i) * w;
    for (int j = std::max(0, dx); j < std::min(w, w + dx); ++j) {
      dst[j] = src[j - dx];
    }
  }
}

// scipy's gaussian kernel: radius int(4 sigma + 0.5), exp(-x^2 / 2 sigma^2), summing to 1
std::vector<double> kernel(double sigma)
{
  const int radius = static_cast<int>(4.0 * sigma + 0.5);
  std::vector<double> k(2 * radius + 1);
  double sum = 0.0;
  for (int i = -radius; i <= radius; ++i) {
    k[i + radius] = std::exp(-0.5 * i * i / (sigma * sigma));
    sum += k[i + radius];
  }
  for (auto & v : k) {
    v /= sum;
  }
  return k;
}

// Blur along one axis of an array [bins, cells, cells]: `stride` between neighbours, `lines` start
// offsets of the lines along it, each `length` long. wrap picks the edge mode, else zeros.
void blur_axis(
  std::vector<double> & data, std::vector<double> & scratch, double sigma, size_t stride,
  int length,
  const std::vector<size_t> & starts, bool wrap)
{
  const auto k = kernel(sigma);
  const int radius = static_cast<int>(k.size() / 2);
  for (const size_t start : starts) {
    for (int n = 0; n < length; ++n) {
      double sum = 0.0;
      for (int t = -radius; t <= radius; ++t) {
        int m = n + t;
        if (wrap) {
          m = ((m % length) + length) % length;
        } else if (m < 0 || m >= length) {
          continue;
        }
        sum += k[t + radius] * data[start + m * stride];
      }
      scratch[start + n * stride] = sum;
    }
  }
  data.swap(scratch);
}

}  // namespace

double wrap_angle(double angle)
{
  return rover_localization_base::wrap(angle);
}

HistogramFilter::HistogramFilter(const GridSettings & settings, double x, double y, double yaw)
: s_(settings)
{
  if (s_.resolution <= 0 || s_.half_size < 4 * s_.resolution || s_.yaw_bins < 4) {
    throw std::invalid_argument(
      "the grid needs a resolution above 0, a window of 8 cells and 4 yaw bins");
  }
  cells_ = static_cast<int>(std::nearbyint(2.0 * s_.half_size / s_.resolution));
  yaw_step_ = kTwoPi / s_.yaw_bins;
  yaws_.resize(s_.yaw_bins);
  for (int k = 0; k < s_.yaw_bins; ++k) {
    yaws_[k] = k * yaw_step_ - rover_localization_base::kPi;
  }
  start(x, y, yaw, s_.start_position_sigma, s_.start_yaw_sigma);
}

void HistogramFilter::start(double x, double y, double yaw, double sigma, double yaw_sigma)
{
  const double r = s_.resolution;
  origin_x_ = x - r * (cells_ / 2);
  origin_y_ = y - r * (cells_ / 2);
  acc_.assign(s_.yaw_bins, {0.0, 0.0});
  yaw_acc_ = 0.0;
  blur_var_ = {0.0, 0.0};
  std::vector<double> px(cells_), py(cells_), pyaw(s_.yaw_bins);
  const double sx = std::max(sigma, r / 2);
  for (int j = 0; j < cells_; ++j) {
    px[j] = std::exp(-0.5 * std::pow((origin_x_ + r * j - x) / sx, 2));
    py[j] = std::exp(-0.5 * std::pow((origin_y_ + r * j - y) / sx, 2));
  }
  const double sy = std::max(yaw_sigma, yaw_step_ / 2);
  for (int k = 0; k < s_.yaw_bins; ++k) {
    pyaw[k] = std::exp(-0.5 * std::pow(wrap_angle(yaws_[k] - yaw) / sy, 2));
  }
  belief_.assign(static_cast<size_t>(s_.yaw_bins) * cells_ * cells_, 0.0);
  scratch_.assign(belief_.size(), 0.0);
  for (int k = 0; k < s_.yaw_bins; ++k) {
    for (int i = 0; i < cells_; ++i) {
      for (int j = 0; j < cells_; ++j) {
        belief_[at(k, i, j)] = pyaw[k] * py[i] * px[j];
      }
    }
  }
  const double total = std::accumulate(belief_.begin(), belief_.end(), 0.0);
  for (auto & v : belief_) {
    v /= total;
  }
}

void HistogramFilter::shift_all(int dy, int dx)
{
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    shift_plane(&belief_[k * plane], &scratch_[k * plane], cells_, cells_, dy, dx);
  }
  belief_.swap(scratch_);
}

bool HistogramFilter::predict(
  double vx, double vy, double wz, double dt, double var_velocity, double var_rate)
{
  if (!(0.0 < dt && dt < INFINITY) || !std::isfinite(vx) || !std::isfinite(vy) ||
    !std::isfinite(wz))
  {
    ++skipped;
    return false;
  }
  const double r = s_.resolution;
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    const double c = std::cos(yaws_[k]), n = std::sin(yaws_[k]);
    acc_[k][0] += (c * vx - n * vy) * dt;
    acc_[k][1] += (n * vx + c * vy) * dt;
    const int cx = static_cast<int>(std::nearbyint(acc_[k][0] / r));
    const int cy = static_cast<int>(std::nearbyint(acc_[k][1] / r));
    acc_[k][0] -= cx * r;
    acc_[k][1] -= cy * r;
    shift_plane(&belief_[k * plane], &scratch_[k * plane], cells_, cells_, cy, cx);
  }
  belief_.swap(scratch_);
  yaw_acc_ += wz * dt;
  const int turn = static_cast<int>(std::nearbyint(yaw_acc_ / yaw_step_));
  yaw_acc_ -= turn * yaw_step_;
  if (turn != 0) {
    for (int k = 0; k < s_.yaw_bins; ++k) {
      const int to = (((k + turn) % s_.yaw_bins) + s_.yaw_bins) % s_.yaw_bins;
      std::copy_n(&belief_[k * plane], plane, &scratch_[to * plane]);
    }
    belief_.swap(scratch_);
  }
  const double velocity_spread = std::max(var_velocity, 0.0) * dt * dt;
  blur_var_[0] += s_.position_noise * s_.position_noise * dt + velocity_spread;
  blur_var_[1] += s_.yaw_noise * s_.yaw_noise * dt + std::max(var_rate, 0.0) * dt * dt;
  blur();
  normalize();
  recenter();
  return true;
}

void HistogramFilter::blur()
{
  // Blur by the collected process noise, on each axis that has collected enough to show.
  const double position = std::sqrt(blur_var_[0]) / s_.resolution;
  const double yaw = std::sqrt(blur_var_[1]) / yaw_step_;
  const bool use_position = position >= kMinBlur, use_yaw = yaw >= kMinBlur;
  if (!use_position && !use_yaw) {
    return;
  }
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  if (use_yaw) {
    std::vector<size_t> starts(plane);
    std::iota(starts.begin(), starts.end(), 0);
    blur_axis(belief_, scratch_, yaw, plane, s_.yaw_bins, starts, true);
  }
  if (use_position) {
    std::vector<size_t> starts_y, starts_x;
    for (int k = 0; k < s_.yaw_bins; ++k) {
      for (int j = 0; j < cells_; ++j) {
        starts_y.push_back(at(k, 0, j));
      }
      for (int i = 0; i < cells_; ++i) {
        starts_x.push_back(at(k, i, 0));
      }
    }
    blur_axis(belief_, scratch_, position, cells_, cells_, starts_y, false);
    blur_axis(belief_, scratch_, position, 1, cells_, starts_x, false);
    blur_var_[0] = 0.0;
  }
  if (use_yaw) {
    blur_var_[1] = 0.0;
  }
}

bool HistogramFilter::correct_position(double x, double y, double var_x, double var_y)
{
  if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(var_x) && std::isfinite(var_y) &&
    var_x > 0 && var_y > 0))
  {
    return false;
  }
  std::vector<double> lx(cells_), ly(cells_);
  double peak = 0.0;
  for (int j = 0; j < cells_; ++j) {
    lx[j] = std::exp(-0.5 * std::pow(origin_x_ + s_.resolution * j - x, 2) / var_x);
    ly[j] = std::exp(-0.5 * std::pow(origin_y_ + s_.resolution * j - y, 2) / var_y);
  }
  for (int i = 0; i < cells_; ++i) {
    for (int j = 0; j < cells_; ++j) {
      peak = std::max(peak, ly[i] * lx[j]);
    }
  }
  const double scale = 1.0 / std::max(peak, kMinMass);
  const double floor = s_.likelihood_floor;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    for (int i = 0; i < cells_; ++i) {
      for (int j = 0; j < cells_; ++j) {
        belief_[at(k, i, j)] *= (1.0 - floor) * ly[i] * lx[j] * scale + floor;
      }
    }
  }
  ++corrections;
  normalize(false);
  return true;
}

bool HistogramFilter::correct_yaw(double yaw, double var)
{
  if (!(std::isfinite(yaw) && std::isfinite(var) && var > 0)) {
    return false;
  }
  std::vector<double> l(s_.yaw_bins);
  double peak = 0.0;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    l[k] = std::exp(-0.5 * std::pow(wrap_angle(yaws_[k] - yaw), 2) / var);
    peak = std::max(peak, l[k]);
  }
  const double floor = s_.likelihood_floor;
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    const double factor = (1.0 - floor) * l[k] / std::max(peak, kMinMass) + floor;
    for (size_t n = 0; n < plane; ++n) {
      belief_[k * plane + n] *= factor;
    }
  }
  ++corrections;
  normalize(false);
  return true;
}

void HistogramFilter::normalize(bool count_loss)
{
  const double total = std::accumulate(belief_.begin(), belief_.end(), 0.0);
  if (!std::isfinite(total) || total < kMinMass) {
    reset();
    return;
  }
  if (count_loss) {
    mass_lost += std::max(0.0, 1.0 - total);
  }
  for (auto & v : belief_) {
    v /= total;
  }
}

void HistogramFilter::reset()
{
  // A wide prior around the last mean, when the belief is lost.
  const Mean m = mean_safe();
  ++resets;
  start(m.x, m.y, m.yaw, s_.reset_sigma, 1.0);
}

Mean HistogramFilter::mean_safe() const
{
  const double total = std::accumulate(belief_.begin(), belief_.end(), 0.0);
  // a NaN or an infinity in any cell makes the total one too
  const bool finite = std::isfinite(total);
  if (finite && total > 0) {
    return mean();
  }
  return {origin_x_ + s_.half_size, origin_y_ + s_.half_size, 0.0};
}

void HistogramFilter::recenter()
{
  // Move the window by whole cells when the mean has gone far from its middle.
  const Mean m = mean();
  const double r = s_.resolution;
  const double mid_x = origin_x_ + r * (cells_ / 2), mid_y = origin_y_ + r * (cells_ / 2);
  const int dx = std::fabs(m.x - mid_x) > s_.recenter_fraction * s_.half_size ?
    static_cast<int>(std::nearbyint((m.x - mid_x) / r)) : 0;
  const int dy = std::fabs(m.y - mid_y) > s_.recenter_fraction * s_.half_size ?
    static_cast<int>(std::nearbyint((m.y - mid_y) / r)) : 0;
  if (dx || dy) {
    shift_all(-dy, -dx);
    origin_x_ += dx * r;
    origin_y_ += dy * r;
    normalize();
  }
}

Mean HistogramFilter::mean() const
{
  double x = 0.0, y = 0.0, sin = 0.0, cos = 0.0;
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    double slice = 0.0;
    for (int i = 0; i < cells_; ++i) {
      double row = 0.0;
      for (int j = 0; j < cells_; ++j) {
        const double p = belief_[k * plane + static_cast<size_t>(i) * cells_ + j];
        row += p;
        x += p * (origin_x_ + s_.resolution * j);
      }
      y += row * (origin_y_ + s_.resolution * i);
      slice += row;
    }
    sin += slice * std::sin(yaws_[k]);
    cos += slice * std::cos(yaws_[k]);
  }
  return {x, y, std::atan2(sin, cos)};
}

Eigen::Matrix3d HistogramFilter::covariance() const
{
  const Mean m = mean();
  double cxx = 0, cyy = 0, cxy = 0, cyaw = 0, cx_yaw = 0, cy_yaw = 0;
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  for (int k = 0; k < s_.yaw_bins; ++k) {
    const double dyaw = wrap_angle(yaws_[k] - m.yaw);
    for (int i = 0; i < cells_; ++i) {
      const double dy = origin_y_ + s_.resolution * i - m.y;
      for (int j = 0; j < cells_; ++j) {
        const double dx = origin_x_ + s_.resolution * j - m.x;
        const double p = belief_[k * plane + static_cast<size_t>(i) * cells_ + j];
        cxx += p * dx * dx;
        cyy += p * dy * dy;
        cxy += p * dx * dy;
        cyaw += p * dyaw * dyaw;
        cx_yaw += p * dyaw * dx;
        cy_yaw += p * dyaw * dy;
      }
    }
  }
  Eigen::Matrix3d c;
  c << cxx, cxy, cx_yaw, cxy, cyy, cy_yaw, cx_yaw, cy_yaw, cyaw;
  return c;
}

std::vector<double> HistogramFilter::marginal() const
{
  const size_t plane = static_cast<size_t>(cells_) * cells_;
  std::vector<double> out(plane, 0.0);
  for (int k = 0; k < s_.yaw_bins; ++k) {
    for (size_t n = 0; n < plane; ++n) {
      out[n] += belief_[k * plane + n];
    }
  }
  return out;
}

}  // namespace rover_histogram_filter
