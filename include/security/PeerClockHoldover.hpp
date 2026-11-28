#pragma once

#include <cstdint>
#include <limits>
#include <optional>

namespace drone::security {

// Trusted startup synchronization is an external assumption. This component
// never learns time from peer packets or silently widens the freshness budget.
struct PeerClockHoldoverPolicy {
    uint64_t max_elapsed_ms{0}; // zero disables holdover in the runtime
    uint64_t initial_uncertainty_ms{0};
    uint32_t oscillator_bound_ppm{0};
    uint64_t max_uncertainty_ms{0};
};

struct PeerClockReading {
    uint64_t timestamp_ms;
    uint64_t uncertainty_ms;
};

[[nodiscard]] inline bool valid_holdover_policy(const PeerClockHoldoverPolicy& policy) {
    return policy.max_elapsed_ms > 0u && policy.oscillator_bound_ppm > 0u &&
           policy.oscillator_bound_ppm <= 1000000u &&
           policy.initial_uncertainty_ms <= policy.max_uncertainty_ms;
}

// Elapsed time is supplied by a monotonic clock. The configured oscillator bound
// and initial error bound are assumptions, not measured hardware properties.
[[nodiscard]] inline std::optional<PeerClockReading>
read_peer_clock_holdover(uint64_t anchor_ms, uint64_t elapsed_ms,
                         const PeerClockHoldoverPolicy& policy) {
    if (!valid_holdover_policy(policy) || elapsed_ms > policy.max_elapsed_ms ||
        elapsed_ms > std::numeric_limits<uint64_t>::max() - anchor_ms) {
        return std::nullopt;
    }
    constexpr uint64_t scale = 1000000u;
    const uint64_t ppm = policy.oscillator_bound_ppm;
    // ceil(elapsed * ppm / 1e6), without overflow.
    const auto whole = (elapsed_ms / scale) * ppm;
    const auto remainder = ((elapsed_ms % scale) * ppm + scale - 1u) / scale;
    const auto drift = whole + remainder;
    if (drift > policy.max_uncertainty_ms - policy.initial_uncertainty_ms) {
        return std::nullopt;
    }
    return PeerClockReading{anchor_ms + elapsed_ms, policy.initial_uncertainty_ms + drift};
}

} // namespace drone::security
