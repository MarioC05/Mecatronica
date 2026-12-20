#ifndef ELTRONICO_CLIMB__GAZEBO_FEEDBACK_HPP_
#define ELTRONICO_CLIMB__GAZEBO_FEEDBACK_HPP_

#include "eltronico_climb/Types.hpp"
#include "ros_gz_interfaces/msg/contacts.hpp"

namespace eltronico_climb::gazebo_feedback
{

// Aristas relativas al origen del modelo de escaleras (leído del SDF en launch).
constexpr std::array<double, 11> STEP_EDGES = {{
  0.000, 0.299, 0.597, 0.894, 1.191, 1.489, 1.787, 2.085, 2.384, 2.682, 2.981
}};
constexpr std::array<double, 11> STEP_TOPS = {{
  0.179, 0.357, 0.535, 0.713, 0.891, 1.068, 1.245, 1.422, 1.599, 1.780, 1.958
}};
constexpr double CASTER_RADIUS = 0.0047625;
std::array<double, 3> to_rpy(const std::array<double, 4> & q);
bool is_stair_contact(const ros_gz_interfaces::msg::Contacts & msg, double top_z);
void update_geometry(
  Feedback & feedback, const std::array<double, 4> & quaternion_xyzw,
  int step_number, double stair_origin_x, bool geometric_clearance);

}  // namespace eltronico_climb::gazebo_feedback

#endif  // ELTRONICO_CLIMB__GAZEBO_FEEDBACK_HPP_
