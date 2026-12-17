// Plain-assert logic tests for active_perception/retire_policy.h (no ROS, no gtest).
//   g++ -std=c++14 -I/usr/include/eigen3 -I../include retire_policy_test.cpp -o /tmp/rp_test && /tmp/rp_test
#include <active_perception/retire_policy.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>

using fast_planner::EscalatingCooldown;
using fast_planner::KinoFailCounter;
typedef Eigen::Vector3d V;

static int failures = 0;
#define CHECK(c)                                                         \
  do {                                                                   \
    if (!(c)) {                                                          \
      std::printf("FAIL line %d: %s\n", __LINE__, #c);                   \
      ++failures;                                                        \
    }                                                                    \
  } while (0)

int main() {
  {  // 60 / 120 / 240 / 240 for the same region
    EscalatingCooldown e;
    e.configure(60.0, 240.0, 1.5, true);
    int n = 0;
    CHECK(e.record(V(3, 4, 1), &n) == 60.0 && n == 1);
    CHECK(e.record(V(3.5, 4.2, 1), &n) == 120.0 && n == 2);   // within 1.5 m: same region
    CHECK(e.record(V(2.9, 3.8, 1.2), &n) == 240.0 && n == 3);  // z ignored
    CHECK(e.record(V(3, 4, 1), &n) == 240.0 && n == 4);        // capped
    CHECK(e.regions() == 1);
  }
  {  // a different region starts again at the base
    EscalatingCooldown e;
    e.configure(60.0, 240.0, 1.5, true);
    int n = 0;
    e.record(V(0, 0, 1), &n);
    e.record(V(0, 0, 1), &n);
    CHECK(e.record(V(10, 0, 1), &n) == 60.0 && n == 1);
    CHECK(e.regions() == 2);
  }
  {  // escalation off = flat base (the old behaviour)
    EscalatingCooldown e;
    e.configure(60.0, 240.0, 1.5, false);
    CHECK(e.record(V(0, 0, 1)) == 60.0);
    CHECK(e.record(V(0, 0, 1)) == 60.0);
  }
  {  // max below base is lifted to base (never a cooldown shorter than the old flat one)
    EscalatingCooldown e;
    e.configure(60.0, 10.0, 1.5, true);
    CHECK(e.cooldownFor(1) == 60.0 && e.cooldownFor(5) == 60.0);
  }
  {  // kino: K consecutive failures on the same target retire it; a success resets
    KinoFailCounter k;
    int lim = 0;
    CHECK(!k.onFail(V(5, 5, 1), 2.0, 5.0, 1.0, 4, 2, &lim) && lim == 4);
    CHECK(!k.onFail(V(5.2, 5, 1), 2.0, 5.0, 1.0, 4, 2));
    CHECK(!k.onFail(V(5, 5.1, 1), 2.0, 5.0, 1.0, 4, 2));
    CHECK(k.onFail(V(5, 5, 1), 2.0, 5.0, 1.0, 4, 2));
    CHECK(k.count() == 0);
    k.onFail(V(5, 5, 1), 2.0, 5.0, 1.0, 4, 2);
    k.onSuccess();
    CHECK(k.count() == 0);
  }
  {  // a different target restarts the count (no retirement by thrashing between targets)
    KinoFailCounter k;
    for (int i = 0; i < 10; ++i)
      CHECK(!k.onFail(V(i % 2 ? 0 : 9, 0, 1), 2.0, 5.0, 1.0, 4, 2));
  }
  {  // map-edge target: the smaller limit applies
    KinoFailCounter k;
    int lim = 0;
    CHECK(!k.onFail(V(9.5, 0, 1), 2.0, 0.4, 1.0, 4, 2, &lim) && lim == 2);
    CHECK(k.onFail(V(9.5, 0, 1), 2.0, 0.4, 1.0, 4, 2));
  }
  {  // edge limit above the general one is clamped; limits below 1 behave as 1
    KinoFailCounter k;
    int lim = 0;
    k.onFail(V(0, 0, 1), 2.0, 0.1, 1.0, 3, 9, &lim);
    CHECK(lim == 3);
    KinoFailCounter k2;
    CHECK(k2.onFail(V(0, 0, 1), 2.0, 5.0, 1.0, 0, 0));
  }
  if (failures) {
    std::printf("%d FAILED\n", failures);
    return 1;
  }
  std::printf("retire_policy_test: all passed\n");
  return 0;
}
