// Clock for measuring and limiting solver time. CLOCK_MONOTONIC may be rate-adjusted (on one WSL
// host it ran 5% fast), so Linux builds read the unadjusted hardware clock instead.
#pragma once
#include <time.h>

#include <chrono>

namespace fleet_core {

struct WallClock {
  using duration = std::chrono::nanoseconds;
  using rep = duration::rep;
  using period = duration::period;
  using time_point = std::chrono::time_point<WallClock>;
  static constexpr bool is_steady = true;
  static time_point now() noexcept {
#ifdef CLOCK_MONOTONIC_RAW
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC_RAW, &t);
    return time_point(std::chrono::seconds(t.tv_sec) + std::chrono::nanoseconds(t.tv_nsec));
#else
    return time_point(std::chrono::steady_clock::now().time_since_epoch());
#endif
  }
};

}  // namespace fleet_core
