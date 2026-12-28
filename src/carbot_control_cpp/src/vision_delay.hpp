#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

// All timestamps use CLOCK_MONOTONIC on the RDK, in nanoseconds.
// Pure state/queue logic: no ROS, UART, wall clock, or sleeps.
class VisionDelay {
 public:
  enum class Phase { WaitGreen, GreenWait, ResetWait, Buffering, Tracking, Suspended, Fault };
  struct Sample {
    uint64_t sequence;
    int64_t generated_ns;
    double error;
    bool valid, held;
  };
  Phase phase{Phase::WaitGreen};
  uint64_t session{0}, received_sequence{0}, applied_sequence{0};
  int64_t session_ns{0}, last_generated_ns{0}, last_received_ns{0};
  double delay_s{0.0}, applied_age_s{0.0};
  std::string error;
  std::deque<Sample> queue;

  void Pause(int64_t now, Phase value = Phase::Suspended) {
    NewSession(now); phase = value;
  }
  void Green(int64_t now, double green_s, double delay) {
    NewSession(now); phase = Phase::GreenWait; delay_s = delay;
    green_end_ns_ = now + static_cast<int64_t>(green_s * 1e9);
  }
  void Reset(int64_t now, double delay) {
    NewSession(now); delay_s = delay; phase = Phase::ResetWait;
  }
  void Advance(int64_t now) {
    if (phase == Phase::GreenWait && now >= green_end_ns_) Reset(now, delay_s);
    if (phase == Phase::ResetWait && now - session_ns > 3000000000LL) Fail("vision_reset_timeout");
  }
  bool Ready(uint64_t token, int64_t now) {
    if (token != session || phase != Phase::ResetWait) return false;
    phase = Phase::Buffering; last_received_ns = now; return true;
  }
  bool Push(uint64_t token, const Sample &sample, int64_t now) {
    if (token != session || (phase != Phase::Buffering && phase != Phase::Tracking)) return false;
    if (sample.sequence != received_sequence + 1) { Fail("vision_sample_sequence_gap"); return false; }
    if (sample.generated_ns < session_ns || sample.generated_ns <= last_generated_ns ||
        sample.generated_ns > now + 1000000LL || !std::isfinite(sample.error)) {
      Fail("invalid_vision_sample"); return false;
    }
    if (queue.size() >= 1024) { Fail("vision_queue_overflow"); return false; }
    received_sequence = sample.sequence; last_generated_ns = sample.generated_ns; last_received_ns = now;
    queue.push_back(sample); return true;
  }
  std::optional<Sample> Pop(int64_t now) {
    if (queue.empty() || (phase != Phase::Buffering && phase != Phase::Tracking)) return {};
    const double age = (now - queue.front().generated_ns) * 1e-9;
    if (age < delay_s) return {};
    // A stalled consumer must not replay a long backlog of obsolete steering.
    if (age - delay_s > 0.5) { Fail("vision_queue_overdue"); return {}; }
    const Sample sample = queue.front(); queue.pop_front();
    applied_sequence = sample.sequence; applied_age_s = age;
    if (sample.valid && !sample.held) phase = Phase::Tracking;
    return sample;
  }
  void Fail(const std::string &reason) { phase = Phase::Fault; error = reason; queue.clear(); }
  bool Active() const {
    return phase == Phase::GreenWait || phase == Phase::ResetWait ||
      phase == Phase::Buffering || phase == Phase::Tracking;
  }
  const char *Gate() const {
    if (phase == Phase::WaitGreen || phase == Phase::Suspended) return "preview";
    if (phase == Phase::ResetWait) return "reset";
    if (phase == Phase::Buffering || phase == Phase::Tracking) return "run";
    return "pause";
  }
  const char *Name() const {
    switch (phase) {
      case Phase::WaitGreen: return "WAIT_GREEN";
      case Phase::GreenWait: return "GREEN_WAIT";
      case Phase::ResetWait: return "RESET_WAIT";
      case Phase::Buffering: return "BUFFERING";
      case Phase::Tracking: return "TRACKING";
      case Phase::Suspended: return "SUSPENDED";
      default: return "FAULT";
    }
  }
  double GreenRemaining(int64_t now) const {
    return phase == Phase::GreenWait && now < green_end_ns_ ? (green_end_ns_ - now) * 1e-9 : 0.0;
  }
 private:
  int64_t green_end_ns_{0};
  void NewSession(int64_t now) {
    session = static_cast<uint64_t>(now) > session ? static_cast<uint64_t>(now) : session + 1;
    session_ns = now; received_sequence = applied_sequence = 0;
    last_generated_ns = 0; last_received_ns = now; applied_age_s = 0.0;
    error.clear(); queue.clear();
  }
};
