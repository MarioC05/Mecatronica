#ifndef ELTRONICO_CLIMB__GEAR_TRANSMISSION_HPP_
#define ELTRONICO_CLIMB__GEAR_TRANSMISSION_HPP_

#include "eltronico_climb/Types.hpp"

namespace eltronico_climb
{

constexpr double GEAR_RATIO = 3.0;
using ActuatorArray = std::array<double, JOINT_COUNT + 4>;

// Orden idéntico a config/controllers.yaml. Los ejes de salida son -Y y los
// de los piñones +Y: el multiplicador positivo ya produce contrarrotación.
// No se aplica la reducción a la salida (WALK y CLIMB trabajan en ese eje).
// Acoplamiento cinemático de consignas, no transmisión física de esfuerzos.
inline ActuatorArray actuator_targets(const JointArray & q)
{
  return {{q[HIP_LEFT], q[KNEE_LEFT], q[HIP_RIGHT], q[KNEE_RIGHT],
           q[FRONT_PITCH], GEAR_RATIO * q[HIP_LEFT],
           GEAR_RATIO * q[KNEE_LEFT], GEAR_RATIO * q[HIP_RIGHT],
           GEAR_RATIO * q[KNEE_RIGHT]}};
}

}  // namespace eltronico_climb

#endif  // ELTRONICO_CLIMB__GEAR_TRANSMISSION_HPP_
