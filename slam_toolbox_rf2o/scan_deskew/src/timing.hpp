#pragma once
#include "rotation.hpp"

namespace deskew {
// Robust recent per-revolution duration. Do not train on rejected intervals.
struct ScanClock {
  std::deque<double> history;
  double nominal;
  explicit ScanClock(double seconds) : nominal(seconds) {}
  double duration(double reported, bool& repaired) {
    double ref = nominal;
    if (history.size() >= 5) {
      auto copy = history;
      std::sort(copy.begin(), copy.end());
      ref = copy[copy.size()/2];
    }
    repaired = !std::isfinite(reported) || reported < 0.8*ref || reported > 1.2*ref;
    if (repaired) return ref;
    history.push_back(reported);
    if (history.size()>21) history.pop_front();
    return reported;
  }
};

// Require both a stable scene over the entire interval and quiet gyro samples.
// Stationary windows are independent, so repeated scan callbacks don't overweight them.
struct Bias {
  double value = 0, since = 0;
  double valid_from = 0;
  bool learned = false;
  std::vector<float> reference;
  // A scan may have been queued before a gyro gap. Start the next still
  // window with a fresh scan instead of rejecting a whole window two seconds later.
  void restart_window(double t) {
    reference.clear();
    valid_from = t;
  }
  bool update(double stamp, const std::vector<float>& r, const std::deque<Rate>& rates) {
    if (stamp < valid_from) return false;
    if (reference.size()!=r.size() || stamp<=since || stamp-since>3) {
      since=stamp;
      reference=r;
      return false;
    }
    size_t valid=0, changed=0;
    for (size_t i=0; i<r.size(); i+=4) {
      if (!std::isfinite(r[i]) || !std::isfinite(reference[i])) continue;
      ++valid;
      if (std::abs(r[i]-reference[i])>.035) ++changed;
    }
    if (valid<80 || changed>valid*.12) {
      reference=r;
      since=stamp;
      return false;
    }
    if (stamp-since<2.) return false;
    const double start=since;
    reference=r;
    since=stamp;
    double sum=0, sq=0, prev=start;
    size_t count=0;
    for (auto sample:rates) {
      if (sample.t<start || sample.t>stamp) continue;
      if (sample.t-prev>.025 || std::abs(sample.w)>.03) return false;
      sum+=sample.w;
      sq+=sample.w*sample.w;
      ++count;
      prev=sample.t;
    }
    if (stamp-prev>.025 || count<300) return false;
    double mean=sum/count;
    if (!std::isfinite(mean) || std::abs(mean)>.01 || sq/count-mean*mean>.006*.006) return false;
    value=learned ? .8*value+.2*mean : mean;
    learned=true;
    return true;
  }
};
}
