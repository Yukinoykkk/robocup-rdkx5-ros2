#include "../src/vision_delay.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

void check(bool value, const char *why) {
  if (!value) { std::cerr << "FAIL: " << why << '\n'; std::exit(1); }
}
int64_t ns(double seconds) { return static_cast<int64_t>(seconds * 1e9); }

int main() {
  VisionDelay d;
  d.Green(ns(1), 2.0, 0.5);
  d.Advance(ns(2.99)); check(d.phase == VisionDelay::Phase::GreenWait, "green guard");
  const auto old = d.session;
  d.Advance(ns(3)); check(d.phase == VisionDelay::Phase::ResetWait, "reset after G");
  check(!d.Ready(old, ns(3.01)), "reject old ACK");
  check(d.Ready(d.session, ns(3.01)), "accept matching reset ACK");
  check(d.Push(d.session, {1, ns(3.1), 12., true, false}, ns(3.11)), "enqueue first");
  check(d.Push(d.session, {2, ns(3.2), -8., true, false}, ns(3.21)), "enqueue second");
  check(!d.Pop(ns(3.599)), "no early execution");
  auto first = d.Pop(ns(3.6)); check(first && first->sequence == 1 && first->error == 12., "FIFO first");
  check(d.phase == VisionDelay::Phase::Tracking, "first valid starts tracking");
  check(!d.Pop(ns(3.61)), "next sample has independent deadline");
  auto second = d.Pop(ns(3.7)); check(second && second->sequence == 2, "FIFO second");

  d.Reset(ns(4), 0.0); d.Ready(d.session, ns(4));
  d.Push(d.session, {1, ns(4.01), 0., false, false}, ns(4.01)); d.Pop(ns(4.02));
  check(d.phase == VisionDelay::Phase::Buffering, "invalid first doesn't start tracking");
  d.Push(d.session, {2, ns(4.03), 8., true, true}, ns(4.03)); d.Pop(ns(4.04));
  check(d.phase == VisionDelay::Phase::Buffering, "held first doesn't start tracking");
  d.Push(d.session, {3, ns(4.05), 8., true, false}, ns(4.05));
  check(d.Pop(ns(4.05)).has_value(), "zero delay works");
  auto prior_session = d.session;
  d.Pause(ns(5)); check(d.queue.empty() && !d.Pop(ns(6)), "manual/inertial/stop cancel queue");
  d.Reset(ns(7), 1.0); d.Ready(d.session, ns(7));
  check(!d.Push(prior_session, {4, ns(7.1), 1., true, false}, ns(7.1)), "old in-flight sample rejected");
  check(d.Push(d.session, {1, ns(7.2), 1., true, false}, ns(7.2)), "fresh sequence starts at one");
  check(!d.Pop(ns(7.3)), "resume warms queue again");
  d.Push(d.session, {3, ns(7.4), 1., true, false}, ns(7.4));
  check(d.phase == VisionDelay::Phase::Fault && d.error == "vision_sample_sequence_gap", "detect transport loss");

  d.Reset(ns(8), 0.1); d.Ready(d.session, ns(8));
  d.Push(d.session, {1, ns(8.01), 1., true, false}, ns(8.01));
  check(!d.Pop(ns(8.7)) && d.phase == VisionDelay::Phase::Fault, "no obsolete backlog replay");
  d.Reset(ns(9), 0.); d.Advance(ns(12.1));
  check(d.error == "vision_reset_timeout", "missing reset ACK faults");
  d.Reset(ns(13), 0.); d.Ready(d.session, ns(13)); d.Advance(ns(14.1));
  check(d.phase == VisionDelay::Phase::Buffering && d.error.empty(), "input stalls do not fault");
  d.Reset(ns(15), 0.); d.Ready(d.session, ns(15));
  d.Push(d.session, {1, ns(15.01), std::numeric_limits<double>::quiet_NaN(), true, false}, ns(15.01));
  check(d.error == "invalid_vision_sample", "NaN rejected");
  d.Reset(ns(16), 10.); d.Ready(d.session, ns(16));
  for (uint64_t i = 1; i <= 1025; ++i)
    d.Push(d.session, {i, ns(16) + static_cast<int64_t>(i), 0., true, false}, ns(16) + i);
  check(d.error == "vision_queue_overflow", "bounded queue");

  // 12.5, 30, and 50 Hz production, 50 Hz consumer; every sequence must execute.
  for (double fps : {12.5, 30., 50.}) {
    d.Reset(ns(20), 0.37); d.Ready(d.session, ns(20));
    uint64_t produced = 0, consumed = 0;
    for (int tick = 1; tick <= 600; ++tick) {
      const int64_t now = ns(20 + tick * 0.02);
      while (produced < 300 && ns(20 + (produced + 1) / fps) <= now) {
        ++produced;
        check(d.Push(d.session, {produced, ns(20 + produced / fps), double(produced), true, false}, now), "stream push");
      }
      if (auto sample = d.Pop(now)) {
        check(sample->sequence == ++consumed, "stream preserves every sequence");
        check(d.applied_age_s >= 0.37 && d.applied_age_s < 0.411, "bounded scheduling jitter");
      }
      check(d.phase != VisionDelay::Phase::Fault, "no normal backlog fault");
    }
    check(consumed > 100, "sustained stream consumed");
  }
  std::cout << "Vision delay state, order, fault, and rate tests passed\n";
}
