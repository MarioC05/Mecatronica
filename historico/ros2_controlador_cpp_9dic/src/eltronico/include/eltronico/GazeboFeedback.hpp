#ifndef ELTRONICO__GAZEBO_FEEDBACK_HPP_
#define ELTRONICO__GAZEBO_FEEDBACK_HPP_

#include "eltronico/Types.hpp"
#include "ros_gz_interfaces/msg/contacts.hpp"

namespace eltronico::gazebo_feedback
{

// En el mundo SDF la escalera comienza en x=0.2 m.
constexpr std::array<double, 11> STEP_EDGES = {{
  0.200, 0.499, 0.797, 1.094, 1.391, 1.689, 1.987, 2.285, 2.584, 2.882, 3.181
}};
constexpr std::array<double, 11> STEP_TOPS = {{
  0.179, 0.357, 0.535, 0.713, 0.891, 1.068, 1.245, 1.422, 1.599, 1.780, 1.958
}};
constexpr double CASTER_RADIUS = 0.0047625;
std::array<double, 3> to_rpy(const std::array<double, 4> & q);
bool is_stair_contact(const ros_gz_interfaces::msg::Contacts & msg, double top_z);
void update_geometry(
  Feedback & feedback, const std::array<double, 4> & quaternion_xyzw,
  int step_number, bool geometric_clearance);

}  // namespace eltronico::gazebo_feedback

#endif  // ELTRONICO__GAZEBO_FEEDBACK_HPP_
