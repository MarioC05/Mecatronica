#ifndef ELTRONICO_CLIMB__CONTROL_CORE_HPP_
#define ELTRONICO_CLIMB__CONTROL_CORE_HPP_
#include "eltronico_climb/Types.hpp"
namespace eltronico_climb
{
class ControlCore
{
public:
  Behavior behavior() const {return behavior_;}
  bool faulted() const {return faulted_;}
  const std::string & fault_reason() const {return fault_reason_;}
  bool set_behavior(Behavior next);
  bool set_joint_speed(double degrees_per_second);
  Command step(double dt, const Feedback & fb);
  Command interrupt(const std::string & reason, const Feedback & fb);
private:
  static bool finite_joints(const JointArray & joints);
  Command hold(const Feedback & fb, const std::string & detail);
  Command fail(const std::string & reason, const Feedback & fb);
  Command move(double dt, const JointArray & goal, double speed, const std::string & detail);
  Behavior behavior_ = Behavior::IDLE;
  bool faulted_ = false, initialized_ = false, hold_captured_ = false;
  bool have_finite_joints_ = false, completed_ = false;
  std::string fault_reason_;
  JointArray start_{}, previous_{}, held_{}, last_finite_{};
  double elapsed_ = 0.0, speed_ = 13.0 * DEG;
  double lift_progress_ = 0.0;
};
}
#endif
