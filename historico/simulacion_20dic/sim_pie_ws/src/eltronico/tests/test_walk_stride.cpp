#include "eltronico/ControlCore.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

int main()
{
  using namespace eltronico;
  ControlCore baseline, longer;
  assert(baseline.walk_hip_amp() == 7.2 && baseline.walk_knee_amp() == 9.6);
  assert(!longer.set_walk_amplitudes(20.0, 10.5));
  assert(!longer.set_walk_amplitudes(9.0, std::numeric_limits<double>::quiet_NaN()));
  assert(longer.set_walk_amplitudes(9.0, 10.5));
  for (auto mode : {Behavior::WALK, Behavior::TURN_LEFT, Behavior::CLIMB}) {
    for (int scenario = 0; scenario < 4; ++scenario) {
      // Robot nuevo por escenario: cada uno arranca desde una postura distinta.
      ControlCore baseline, longer;
      assert(longer.set_walk_amplitudes(9.0, 10.5));
      baseline.set_behavior(mode);
      longer.set_behavior(mode);
      Feedback a, b;
      a.joints_valid = a.pose_valid = a.imu_valid = true;
      if (scenario == 1) a.joints_rad[FRONT_PITCH] = 90 * DEG;
      if (scenario == 2) a.edge_clearance_m = 0.02;
      if (scenario == 3) a.edge_clearance_m = 0.05;
      b = a;
      bool different = false;
      double hip_min_a = 100, hip_max_a = -100, hip_min_b = 100, hip_max_b = -100;
      double knee_max_a = -100, knee_max_b = -100;
      for (int i = 0; i < 900; ++i) {
        auto x = baseline.step(0.02, a), y = longer.step(0.02, b);
        assert(x.valid && y.valid && !baseline.faulted() && !longer.faulted());
        different |= x.target_rad != y.target_rad;
        assert(x.target_rad[FRONT_PITCH] == y.target_rad[FRONT_PITCH]);
        for (std::size_t j = 0; j < FRONT_PITCH; ++j) {
          assert(std::abs(y.target_rad[j]-b.joints_rad[j]) <= 30*DEG*0.02+1e-12);
        }
        if (i > 300) {
          hip_min_a = std::min(hip_min_a, x.target_rad[HIP_LEFT]);
          hip_max_a = std::max(hip_max_a, x.target_rad[HIP_LEFT]);
          hip_min_b = std::min(hip_min_b, y.target_rad[HIP_LEFT]);
          hip_max_b = std::max(hip_max_b, y.target_rad[HIP_LEFT]);
          knee_max_a = std::max(knee_max_a, x.target_rad[KNEE_LEFT]);
          knee_max_b = std::max(knee_max_b, y.target_rad[KNEE_LEFT]);
        }
        a.joints_rad = x.target_rad;
        b.joints_rad = y.target_rad;
      }
      assert(different == (mode == Behavior::WALK && (scenario == 0 || scenario == 3)));
      if (different) {
        std::cout << "Recorrido cadera: " << (hip_max_a-hip_min_a)/DEG << " -> " << (hip_max_b-hip_min_b)/DEG << " grados\n";
        std::cout << "Pico rodilla: " << knee_max_a/DEG << " -> " << knee_max_b/DEG << " grados\n";
        assert(hip_max_b-hip_min_b > hip_max_a-hip_min_a);
        assert(knee_max_b > knee_max_a);
      }
    }
  }
  ControlCore core;
  core.set_behavior(Behavior::WALK);
  Feedback fb;
  fb.joints_valid = fb.pose_valid = fb.imu_valid = true;
  for (int i = 0; i < 1000; ++i) {
    if (i == 200) { assert(core.set_walk_amplitudes(12.0, 15.0)); assert(core.set_walk_period(2.0)); }
    if (i == 600) { assert(core.set_walk_amplitudes(7.2, 9.6)); assert(core.set_walk_period(3.0)); }
    auto cmd = core.step(0.02, fb);
    assert(cmd.valid && !core.faulted());
    for (std::size_t j = 0; j < FRONT_PITCH; ++j)
      assert(std::abs(cmd.target_rad[j]-fb.joints_rad[j]) <= 30*DEG*0.02+1e-12);
    fb.joints_rad = cmd.target_rad;
  }
  std::cout << "OK: amplitudes, cambios en caliente, limite y aislamiento de otros modos.\n";
}
