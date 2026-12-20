# Eltronico — Gazebo

## Compilación y lanzamiento

Desde `control_work/controller-ws/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select eltronico
source install/setup.bash
ros2 launch eltronico eltronico_launch.py
```

El lanzamiento abre Gazebo Harmonic e inserta el robot en el mundo `eltronico_world`. La simulación arranca pausada y pulsar **Play** para iniciarla.

## Problema de carga resuelto

La primera versión del URDF provocaba errores de Gazebo como `Non-unique name`, `name collision`, `FrameAttachedToGraph` y `PoseRelativeToGraph`.

La causa era que cuatro `joint` tenían exactamente el mismo nombre que sus correspondientes `link`. Se renombraron únicamente las articulaciones:

| Antes | Después |
|---|---|
| `motor_hip_left` | `motor_hip_left_joint` |
| `motor_hip_right` | `motor_hip_right_joint` |
| `motor_knee_left` | `motor_knee_left_joint` |
| `motor_knee_right` | `motor_knee_right_joint` |

Tras esta corrección, se comprobó que **Eltronico carga correctamente en Gazebo**.

Falta la escalera, y ponerlo en la posicion correcta en referencia con ella. El codigo todavia no lo he seguido :)
