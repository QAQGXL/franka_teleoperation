#include <dlfcn.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <thread>

#include "cbf_safety_filter/safety_filter.hpp"

// Interpose one call in the mock-owner integration test. The real filter's
// deadline check measures from prepare(), so this delay trips its own budget.
const cbf_safety_filter::Result& cbf_safety_filter::SafetyFilter::solve_prepared(
    const Vec7& nominal) noexcept {
  using Solve = const Result& (*)(SafetyFilter*, const Vec7&);
  static const auto solve = reinterpret_cast<Solve>(
      dlsym(RTLD_NEXT, "_ZN17cbf_safety_filter12SafetyFilter14solve_preparedERKN5Eigen6MatrixIdLi7ELi1ELi0ELi7ELi1EEE"));
  static std::atomic<bool> first_owner{true};
  static thread_local bool first = true;
  if (first) {
    first = false;
    if (!std::getenv("TELEOP_TEST_CBF_OVERRUN_ONE_OWNER") || first_owner.exchange(false))
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  return solve(this, nominal);
}
