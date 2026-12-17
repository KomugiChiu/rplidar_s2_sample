#pragma once
#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

namespace deskew {
struct Rate { double t, w; };
constexpr double rad = 3.141592653589793 / 180;

// Integrate the piecewise linear yaw rate at each ray, in acquisition order.
// Small uncovered endpoints use the closest sample. Reject longer dropouts.
inline bool integrate(const std::deque<Rate>& samples, double start, double dt,
                      std::vector<double>& yaw, double& peak, double bias=0) {
  const auto n = yaw.size();
  if (n < 2 || samples.size() < 2 || !(dt > 0 && dt*n < 0.5)) return false;
  const double end = start + dt*(n-1);
  constexpr double gap = 0.025;
  if (samples.front().t > start+gap || samples.back().t < end-gap) return false;
  size_t j = 0;
  while (j+1 < samples.size() && samples[j+1].t <= start) ++j;
  double prev = 0;
  peak = 0;
  yaw[0] = 0;
  for (size_t i=0; i<n; ++i) {
    double t = start + i*dt;
    while (j+1 < samples.size() && samples[j+1].t <= t) ++j;
    const auto& a = samples[j];
    double w = a.w;
    if (j+1 < samples.size() && t > a.t) {
      const auto& b = samples[j+1];
      if (b.t-a.t > gap) return false;
      w += (b.w-a.w)*(t-a.t)/(b.t-a.t);
    }
    w -= bias;
    if (!std::isfinite(w)) return false;
    peak = std::max(peak, std::abs(w));
    if (i) yaw[i] = yaw[i-1] + (w+prev)*dt*0.5;
    prev = w;
  }
  return true;
}

// Keep the original angular grid. Leave unobserved sectors empty and keep
// the nearer return where two rays fall into one cell.
inline void rebin(std::vector<float>& ranges, std::vector<float>& intensities,
                  const std::vector<double>& yaw, double step, bool reverse) {
  const int n = static_cast<int>(ranges.size());
  const double mid = (yaw[(n-1)/2]+yaw[n/2])*0.5;
  const double period = 360*rad/step;
  std::vector<float> out(n, std::numeric_limits<float>::infinity());
  std::vector<float> power(intensities.size());
  for (int i=0; i<n; ++i) {
    if (!std::isfinite(ranges[i]) || ranges[i]<=0) continue;
    double index = i + (yaw[reverse ? n-1-i : i]-mid)/step;
    if (index < -0.5) index += period;
    if (index >= n-0.5) index -= period;
    long k = std::lround(index);
    if (k<0 || k>=n || ranges[i]>=out[k]) continue;
    out[k] = ranges[i];
    if (!power.empty()) power[k] = intensities[i];
  }
  ranges.swap(out);
  intensities.swap(power);
}
}
