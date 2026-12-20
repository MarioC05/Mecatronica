#include "eltronico_climb/ControlCore.hpp"
namespace eltronico_climb
{
bool ControlCore::finite_joints(const JointArray & q)
{
  return std::all_of(q.begin(), q.end(), [](double v){return std::isfinite(v);});
}
bool ControlCore::set_behavior(Behavior next)
{
  if (faulted_ && next != Behavior::IDLE) return false;
  if (next == Behavior::IDLE) {faulted_ = false; fault_reason_.clear();}
  // Repetir una orden no reinicia ni acumula movimientos; usar idle para repetir.
  if (next != behavior_ || next == Behavior::IDLE) {
    behavior_ = next;
    initialized_ = hold_captured_ = completed_ = false;
    elapsed_ = lift_progress_ = 0.0;
  }
  return true;
}
bool ControlCore::set_joint_speed(double v)
{
  if (!std::isfinite(v) || v <= 0.0 || v > 13.0) return false;
  speed_ = v * DEG;
  return true;
}
Command ControlCore::hold(const Feedback & fb, const std::string & detail)
{
  if (!hold_captured_) {
    if (fb.joints_valid && finite_joints(fb.joints_rad)) held_ = fb.joints_rad;
    else if (have_finite_joints_) held_ = last_finite_;
    else return {false, {}, detail};
    hold_captured_ = true;
  }
  return {true, held_, detail};
}
Command ControlCore::fail(const std::string & reason, const Feedback & fb)
{
  faulted_ = true; fault_reason_ = reason; behavior_ = Behavior::IDLE;
  initialized_ = completed_ = hold_captured_ = false;
  return hold(fb, "PARADA: " + reason);
}
Command ControlCore::interrupt(const std::string & reason, const Feedback & fb)
{
  if (behavior_ != Behavior::IDLE) return fail(reason, fb);
  return hold(fb, reason);
}
Command ControlCore::move(double dt, const JointArray & goal, double speed, const std::string & detail)
{
  JointArray target{};
  for (std::size_t i = 0; i < JOINT_COUNT; ++i) {
    // Consigna continua, sin wrap: un objetivo relativo de +180 grados
    // debe conservar el sentido elegido por el operador.
    const double g = i == FRONT_PITCH ? clamp(goal[i], 0.0, PI/2.0) : goal[i];
    target[i] = previous_[i] + clamp(g - previous_[i], -speed * dt, speed * dt);
  }
  previous_ = target;
  return {true, target, detail};
}
Command ControlCore::step(double dt, const Feedback & fb)
{
  if (!std::isfinite(dt) || dt <= 0 || dt > 0.2) return interrupt("dt no valido", fb);
  if (!fb.joints_valid || !finite_joints(fb.joints_rad)) return interrupt("Estado articular no valido", fb);
  last_finite_ = fb.joints_rad; have_finite_joints_ = true;
  if (behavior_ == Behavior::IDLE) return hold(fb, faulted_ ? "PARADA: " + fault_reason_ : "IDLE: mantener postura");
  if (!fb.imu_valid || !fb.pose_valid || !std::isfinite(fb.roll_rad) || !std::isfinite(fb.pitch_rad))
    return fail("Orientacion no disponible", fb);
  if (std::max(std::abs(fb.roll_rad), std::abs(fb.pitch_rad)) > 10.0 * DEG)
    return fail("Inclinacion absoluta >10 grados", fb);
  if (!initialized_) {
    start_ = previous_ = fb.joints_rad;
    initialized_ = true;
  }
  // Nunca se consulta la escalera ni los contactos para decidir movimientos.
  if (completed_) return {true, previous_, std::string(to_string(behavior_)) + ": terminado; esperando orden manual"};
  elapsed_ += dt;
  JointArray goal = start_;
  if (behavior_ == Behavior::RETRACT_FRONT || behavior_ == Behavior::EXTEND_FRONT) {
    goal[FRONT_PITCH] = behavior_ == Behavior::RETRACT_FRONT ? PI/2.0 : 0.0;
    auto cmd = move(dt, goal, speed_, to_string(behavior_));
    if (std::abs(goal[FRONT_PITCH]-cmd.target_rad[FRONT_PITCH]) < 1e-8 &&
        std::abs(goal[FRONT_PITCH]-fb.joints_rad[FRONT_PITCH]) < 2.0*DEG) completed_ = true;
    return cmd;
  }
  if (behavior_ == Behavior::ADVANCE) {
    // Trayectoria emparejada nominal anterior, sin PID ni disparadores geometricos.
    const double phase = std::fmod(elapsed_/3.0 + 0.92, 1.0);
    double hip, knee = 0.0;
    if (phase < 0.62) hip = 9.6*DEG*std::cos(PI*phase/0.62);
    else {
      const double u = (phase-0.62)/0.38;
      hip = -9.6*DEG*std::cos(PI*u);
      knee = 12.8*DEG*std::sin(PI*u);
    }
    const double t = clamp(elapsed_/2.0, 0.0, 1.0);
    const double blend = t*t*t*(10.0-15.0*t+6.0*t*t);
    for (const auto i : {HIP_LEFT, HIP_RIGHT}) goal[i] = start_[i] + blend*wrap(hip-10.0*DEG-start_[i]);
    for (const auto i : {KNEE_LEFT, KNEE_RIGHT}) goal[i] = start_[i] + blend*wrap(knee-start_[i]);
    // Mantener la palanca donde la dejo el operario.
    return move(dt, goal, speed_, "ADVANCE: avance manual continuo; idle para parar");
  }
  // Ambos plegados conservan el perfil bilateral relativo original.
  // lift_legs aumenta ligeramente la apertura de cadera, sin extender
  // previamente las patas ni invertir el giro positivo de las rodillas.
  const bool slightly_open = behavior_ == Behavior::LIFT_LEGS;
  const double hip_limit = (slightly_open ? 105.0 : 90.0)*DEG;
  const double lift_speed = std::min(speed_, 4.0*DEG);
  lift_progress_ = std::min(180.0*DEG, lift_progress_ + lift_speed*dt);
  for (const auto i : {HIP_LEFT, HIP_RIGHT}) goal[i] -= std::min(hip_limit, slightly_open ? lift_progress_*105.0/135.0 : lift_progress_/1.5);
  for (const auto i : {KNEE_LEFT, KNEE_RIGHT}) goal[i] += lift_progress_;
  auto cmd = move(dt, goal, lift_speed, slightly_open ? "LIFT_LEGS: plegado bilateral con caderas mas abiertas" :
    "MOVIMIENTO_EFICIENTE: plegado bilateral manual original");
  if (lift_progress_ >= PI-1e-8) {
    bool reached = true;
    for (std::size_t i=0; i<FRONT_PITCH; ++i)
      reached = reached && std::abs(wrap(fb.joints_rad[i]-goal[i])) < 5.0*DEG;
    completed_ = reached;
  }
  return cmd;
}
}
