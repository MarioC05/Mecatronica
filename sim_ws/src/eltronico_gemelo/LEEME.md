# eltronico_gemelo — gemelo digital de Eltronico en Gazebo

Paquete separado de `eltronico_common` para la entrega. El código es el de la rama del gemelo
(10–16/12/2026) y sólo cambian el nombre del paquete en imports, launch y rutas `share`.
Los nodos `servidor` y `posicion` siguen en `eltronico_common` (workspace `real_ws`).

Para ejecutarlo hay que cargar antes `real_ws` y `sim_ws`:

```bash
source /opt/ros/jazzy/setup.bash
source real_ws/install/setup.bash
source sim_ws/install/setup.bash
```

| Ejecutable | Qué hace |
|---|---|
| `gemelo_gazebo` | Copia `/joint_states` del robot en el modelo de Gazebo |
| `servos_gazebo` | Servidor de servos simulado en Gazebo, con la interfaz del real |
| `mando_gemelo`, `panel_gemelo` | Sliders para mover el gemelo y elegir modo |
| `calibrar_imu`, `calibrar_desplazamiento` | Asistentes de calibración de la IMU para el gemelo |

## Servos simulados en Gazebo: `servos_gazebo` (/eltronico_servos_gazebo)

Sustituye al servidor cuando el robot está en Gazebo: misma interfaz (`/servos/servoN/set`, `/robot/set`,
heartbeat, `/robot/state`) y mueve las patas por VELOCIDAD con el modelo de servo de `--simulate`
(margen de arranque 25 µs → mínimo ~27°/s de articulación y 120 rpm de motor a mando 1). La palanca
`front_pitch` se reenvía por posición. Parámetros en `config/servos_gazebo.yaml` y para el nodo de
posición en simulación, `config/posicion_gazebo.yaml` (límites ampliados SÓLO para simulación).

**Requiere** un Gazebo con `leg_velocity_controller` (interfaz `velocity` en hip/knee) y
`front_pitch_controller`. El paquete `eltronico` todavía no lo ofrece: su launch sólo tiene mando por posición.


## Gemelo digital en Gazebo: `gemelo_gazebo.launch.py`

Gazebo muestra el URDF de `eltronico` copiando la postura del robot real.
El modelo no se controla con física propia: sigue lo que el robot mide.

`/joint_states` (del nodo `posicion`) → `gemelo_gazebo` → `/gemelo_position_controller/commands`
→ Gazebo. Los piñones reciben 3 × su articulación, como en `eltronico`. `front_pitch` es la última
consigna, no una medida.

El gemelo usa topics propios: `gemelo_position_controller` y `/joint_state_broadcaster/joint_states`.
Nunca publica en `/forward_position_controller/commands` (las consignas del robot real) ni en `/joint_states`.

```bash
# PC, con el robot real (en la Pi: servidor + posicion, mismo ROS_DOMAIN_ID, contenedor = 67)
export ROS_DOMAIN_ID=67
ros2 launch eltronico_gemelo gemelo_gazebo.launch.py

# PC sin robot: servidor --simulate y posicion en el propio PC. Usar OTRO dominio,
# para no mezclarse con el robot real.
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch eltronico_gemelo gemelo_gazebo.launch.py simulate:=true
```

Lados: en el URDF, `*_left` está en −Y, que mirando hacia +X (delante) es el lado derecho. Por eso
`swap_sides:=true` (por defecto) lleva la pata izquierda real a `*_right` del modelo.
Para varias simulaciones en el mismo PC, usar `GZ_PARTITION` distintos: Gazebo no separa por `ROS_DOMAIN_ID`.

Opciones: `swap_sides:=false`, `headless:=true` (sin ventana) y `params_file:=...` (YAML de `posicion`, sólo con `simulate:=true`).
`posicion` publica `/joint_states` aunque esté desarmado: al mover las patas a mano, el gemelo las sigue.
Probado el 10/12/2026 con `--simulate`: en el PC, y con la Pi publicando y el PC con Gazebo por red.
En la Pi (`~/ros2_ws`) sólo se añadió `posicion` a su propia versión de `eltronico_common` y el gemelo corre en el PC.
Sin probar con el hardware real.
