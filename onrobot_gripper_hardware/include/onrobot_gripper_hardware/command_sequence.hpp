#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace onrobot_gripper_hardware {

// Command and state interfaces expose sequence identifiers as doubles. Only
// integers through 2^53-1 survive that representation exactly.
// The manager thread uses conventional_command_sequence to track command
// acceptance. +token means pending, including when a lock is unavailable.
// NaN means accepted. -token means rejected or no longer active and blocks stored
// motion outputs until a new positive token arrives. Stop cancels all earlier
// tokens; a replacement must be written after the backend processes Stop.
// Reading NaN alone is not an acknowledgement unless a goal is pending.
// Stop and recovery sequences only use positive tokens.
constexpr double kMaximumExactCommandSequence = 9007199254740991.0;

inline bool decodeCommandSequence(const double value, std::uint64_t &sequence) {
  if (!std::isfinite(value) || value < 1.0 ||
      value > kMaximumExactCommandSequence || std::floor(value) != value) {
    return false;
  }
  sequence = static_cast<std::uint64_t>(value);
  return true;
}

/// @cond INTERNAL
// The manager owns the realtime slots even when the executor holds the
// conventional Stop handle. Retain the event before a later motion can
// replace the slots. The backend still owns dispatch and acknowledgement.
class DeferredRealtimeStop {
public:
  void retain(double mode, double &sequence, uint64_t seen) noexcept {
    uint64_t token = 0;
    if (mode == -1.0 && decodeCommandSequence(sequence, token) && token != seen) {
      pending_ = token;
      sequence = std::numeric_limits<double>::quiet_NaN();
    }
  }

  uint64_t pending() const noexcept { return pending_; }
  void clear() noexcept { pending_ = 0; }

private:
  uint64_t pending_{0};
};

// A conventional action claims its sequence along with the payload interfaces.
// Position-only clients and direct hardware users can still submit raw position.
class ConventionalCommandClaim {
public:
  void configure(const std::string &resource) {
    interface_ = resource + "/conventional_command_sequence";
  }

  bool perform_switch(const std::vector<std::string> &start,
                      const std::vector<std::string> &stop) {
    const bool starting = std::find(start.begin(), start.end(), interface_) != start.end();
    if (!starting && std::find(stop.begin(), stop.end(), interface_) == stop.end()) {
      return false;
    }
    // A simultaneous release and claim belongs to the new controller.
    active_ = starting;
    return true;
  }

  bool active() const { return active_; }

private:
  std::string interface_;
  bool active_{false};
};
/// @endcond

} // namespace onrobot_gripper_hardware
