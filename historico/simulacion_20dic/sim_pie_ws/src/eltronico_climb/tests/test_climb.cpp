#include "eltronico_climb/ControlCore.hpp"
#include <cassert>
#include <iostream>
using namespace eltronico_climb;
int main()
{
  ControlCore core;
  Feedback fb; fb.joints_valid = fb.pose_valid = fb.imu_valid = true;
  // No hay contacto ni proximidad, nunca deben bloquear una orden.
  const double dt = 0.02;
  auto tick = [&](double max_speed = 13.0) {
    auto cmd = core.step(dt, fb); assert(cmd.valid);
    for (std::size_t i=0; i<JOINT_COUNT; ++i)
      assert(std::abs(cmd.target_rad[i]-fb.joints_rad[i]) <= max_speed*DEG*dt+1e-8);
    fb.joints_rad = cmd.target_rad;
  };
  for(int i=0;i<100;i++) tick();
  assert(fb.joints_rad == JointArray{});
  Behavior b; assert(!parse_behavior("climb",b));
  assert(!core.set_joint_speed(14));
  assert(core.set_behavior(Behavior::RETRACT_FRONT));
  for(int i=0;i<1000;i++) tick();
  assert(std::abs(fb.joints_rad[FRONT_PITCH]-PI/2)<1e-8);
  for(std::size_t i=0;i<FRONT_PITCH;i++) assert(fb.joints_rad[i]==0.0);
  assert(core.behavior()==Behavior::RETRACT_FRONT);
  const auto retracted = fb.joints_rad;
  assert(core.set_behavior(Behavior::ADVANCE));
  for(int i=0;i<500;i++) tick();
  assert(fb.joints_rad!=retracted && fb.joints_rad[FRONT_PITCH]==PI/2);
  assert(core.behavior()==Behavior::ADVANCE);
  assert(core.set_behavior(Behavior::IDLE));
  const auto stopped = fb.joints_rad;
  for(int i=0;i<500;i++) tick();
  assert(fb.joints_rad==stopped);
  assert(core.set_behavior(Behavior::MOVIMIENTO_EFICIENTE));
  for(int i=0;i<2600;i++) tick(4.0);
  assert(std::abs(fb.joints_rad[HIP_LEFT]-stopped[HIP_LEFT]+PI/2)<1e-8);
  assert(std::abs(fb.joints_rad[KNEE_LEFT]-stopped[KNEE_LEFT]-PI)<1e-8);
  assert(core.behavior()==Behavior::MOVIMIENTO_EFICIENTE);
  const auto lifted=fb.joints_rad;
  assert(core.set_behavior(Behavior::MOVIMIENTO_EFICIENTE));
  for(int i=0;i<100;i++) tick();
  assert(fb.joints_rad==lifted);
  // Ensayar la nueva trayectoria desde una postura normal tras advance.
  ControlCore new_core;
  Feedback nf; nf.joints_valid = nf.pose_valid = nf.imu_valid = true;
  nf.joints_rad = {{-10*DEG, 8*DEG, -10*DEG, 8*DEG, PI/2}};
  assert(parse_behavior("movimiento_eficiente", b) && b==Behavior::MOVIMIENTO_EFICIENTE);
  assert(parse_behavior("lift_legs", b) && b==Behavior::LIFT_LEGS);
  assert(new_core.set_behavior(b));
  const auto initial = nf.joints_rad;
  double prev_hip = nf.joints_rad[HIP_LEFT], prev_knee = nf.joints_rad[KNEE_LEFT];
  for(int i=0;i<5000;i++) {
    auto cmd = new_core.step(dt,nf); assert(cmd.valid);
    for(std::size_t j=0;j<JOINT_COUNT;j++)
      assert(std::abs(cmd.target_rad[j]-nf.joints_rad[j]) <= 4.0*DEG*dt+1e-8);
    assert(cmd.target_rad[FRONT_PITCH]==PI/2);
    assert(cmd.target_rad[HIP_LEFT]==cmd.target_rad[HIP_RIGHT]);
    assert(cmd.target_rad[KNEE_LEFT]==cmd.target_rad[KNEE_RIGHT]);
    assert(cmd.target_rad[HIP_LEFT]<=prev_hip+1e-9);
    assert(cmd.target_rad[KNEE_LEFT]>=prev_knee-1e-9);
    const double knee_delta = cmd.target_rad[KNEE_LEFT]-initial[KNEE_LEFT];
    const double hip_delta = initial[HIP_LEFT]-cmd.target_rad[HIP_LEFT];
    assert(std::abs(hip_delta-std::min(105*DEG,knee_delta*105.0/135.0))<1e-8);
    prev_hip=cmd.target_rad[HIP_LEFT]; prev_knee=cmd.target_rad[KNEE_LEFT];
    nf.joints_rad=cmd.target_rad;
  }
  assert(std::abs(nf.joints_rad[HIP_LEFT]-initial[HIP_LEFT]+105*DEG)<1e-8);
  assert(std::abs(nf.joints_rad[KNEE_LEFT]-initial[KNEE_LEFT]-180*DEG)<1e-8);
  assert(new_core.behavior()==Behavior::LIFT_LEGS);
  assert(new_core.set_behavior(Behavior::IDLE));
  auto manual_hold=new_core.step(dt,nf); assert(manual_hold.target_rad==nf.joints_rad);
  assert(core.set_behavior(Behavior::EXTEND_FRONT));
  for(int i=0;i<500;i++) tick();
  assert(std::abs(fb.joints_rad[FRONT_PITCH])<1e-8);
  fb.pitch_rad=11*DEG; core.step(dt,fb); assert(core.faulted());
  assert(!core.set_behavior(Behavior::ADVANCE));
  assert(core.set_behavior(Behavior::IDLE)); assert(!core.faulted());
  fb.pitch_rad=0; assert(core.set_behavior(Behavior::ADVANCE));
  fb.joints_valid=false; core.step(dt,fb); assert(core.faulted());
  std::cout << "OK: ordenes independientes, sin contactos ni transiciones, limites y parada\n";
}
