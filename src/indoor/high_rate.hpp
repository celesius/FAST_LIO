#pragma once

#include "motion.hpp"
#include <mutex>

namespace indoor {

// Independent of the slower wall/floor outputs. A scan anchor already
// contains the Kalman propagation up to its exact (possibly partial) end.
class HighRate {
  std::deque<Sample> history_;
  State current_;
  Time anchor_ = -1, last_pub_ = -1;
  Vec bg_ = Vec::Zero(), ba_ = Vec::Zero(), gravity_ = Vec::Zero();
  double scale_ = 1.;
  bool interval_ = true;
  std::mutex mutex_;

  void step(const Sample &prev, const Sample &s) {
    const double dt = seconds(s.stamp - current_.stamp);
    const Vec omega = (interval_ ? s.gyro : Vec(.5*(prev.gyro + s.gyro))) - bg_;
    const Quat end = (current_.q * rotation(dt * omega)).normalized();
    const Vec force = interval_ ? s.accel : Vec(.5 * scale_ * (s.accel + prev.accel));
    const Vec acc = (interval_ ? end : current_.q) * (force - ba_) + gravity_;
    current_.p += dt * current_.v + .5 * dt * dt * acc;
    current_.v += dt * acc;
    current_.q = end;
    current_.stamp = s.stamp;
  }

 public:
  void correct(const State &scan, const Vec &bg, const Vec &ba, const Vec &gravity,
               bool interval, double scale) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (history_.empty() || history_.front().stamp > scan.stamp ||
        history_.back().stamp - scan.stamp > Motion::horizon || scan.stamp <= anchor_) return;
    anchor_ = scan.stamp;
    current_ = scan;
    bg_ = bg;
    ba_ = ba;
    gravity_ = gravity;
    interval_ = interval;
    scale_ = scale;
    for (size_t i = 1; i < history_.size(); ++i)
      if (history_[i].stamp > current_.stamp) step(history_[i-1], history_[i]);
  }

  bool push(const Sample &s, State &out, Vec &omega) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!s.accel.allFinite() || !s.gyro.allFinite()) return false;
    if (!history_.empty()) {
      const Time dt = s.stamp - history_.back().stamp;
      if (dt <= 0) return false;
      if (dt > Motion::max_gap) {
        history_.clear();
        anchor_ = -1;
      }
    }
    history_.push_back(s);
    while (s.stamp - history_.front().stamp > 1000000000) history_.pop_front();
    if (anchor_ < 0 || history_.size() < 2 || s.stamp <= current_.stamp ||
        s.stamp <= last_pub_ || s.stamp - anchor_ > Motion::horizon) return false;
    step(history_[history_.size()-2], s);
    out = current_;
    omega = s.gyro - bg_;
    last_pub_ = s.stamp;
    return true;
  }
};
}  // namespace indoor
