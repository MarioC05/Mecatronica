# Eltronico — subida manual (Gazebo)

Paquete independiente `eltronico_climb` dentro de `controller-ws`. El paquete `eltronico` original no se modifica. La escalera se mantiene en x=0.10 m y el launch lee el SDF para los diagnosticos.

## Compilar y lanzar

Desde controller-ws, en una terminal nueva:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch eltronico_climb climb.launch.py
```

En otra terminal, cargar ROS y el workspace, y activar:

```bash
ros2 lifecycle set /eltronico_climb configure
ros2 lifecycle set /eltronico_climb activate
```

## Ordenes independientes (sin secuencia CLIMB)

```bash
ros2 param set /eltronico_climb behavior retract_front
ros2 param set /eltronico_climb behavior extend_front
ros2 param set /eltronico_climb behavior advance
ros2 param set /eltronico_climb behavior idle
ros2 param set /eltronico_climb behavior lift_legs
ros2 param set /eltronico_climb behavior movimiento_eficiente
```

No ejecutar todas de golpe. Cada orden sustituye a la anterior. Al activar el nodo queda en idle. `retract_front` lleva la palanca a 90 grados, `extend_front` a 0, sin mover patas. `advance` ejecuta la trayectoria bilateral nominal continuamente, sin PID de rumbo ni parada por proximidad y la palanca conserva su posición inicial. Detener con `idle` al acercarse los motores al escalón. `movimiento_eficiente` conserva el plegado anterior: toma las posiciones medidas al recibir la orden y realiza el plegado bilateral relativo: caderas -90 grados, rodillas +180 grados, perfil intermedio 90/135, a 4 grados/s máximo. Al alcanzar la consigna, la mantiene, aunque no inicia otra orden. Repetir la misma orden no reinicia el movimiento y pasar por idle para repetirlo deliberadamente. Evitar repetir plegado sin comprobar la postura porque es relativo.

No existen `climb`, `climb_phase_limit`, `climb_manual_support` ni fases de comprobación. Contactos, geometría y distancias son solo diagnóstico. El operador decide cuándo cambiar de movimiento. Se conserva límite de variación de consigna de 13 grados/s en articulaciones de salida (4 en plegado), transmisión de consignas 3:1, comprobación de estados recientes y parada por inclinación absoluta superior a 10 grados. `idle` retiene la postura medida y rearma un fallo y después se requiere otra orden explícita. No es un sistema de parada de emergencia certificado ni un mando físico: ensayo supervisado en Gazebo con `use_sim_time=true`.

## Prueba sin ROS

```bash
g++ -std=c++17 -Wall -Wextra -Wpedantic -Iinclude src/ControlCore.cpp tests/test_climb.cpp -o /tmp/test_climb
/tmp/test_climb
```

Prueba con realimentación sintética, aunque no demuestra viabilidad mecánica en Gazebo.

## Contrapeso delantero (solo CLIMB)

Por defecto se agregan 0.20 kg en x=0.105 m, y=0, z=0.216 m del chasis. Se recalculan masa, centro de masas e inercia del link base en el URDF temporal, aunque no se modifican las colisiones ni el URDF original.

```bash
ELTRONICO_FRONT_BALLAST_KG=0.20 ros2 launch eltronico_climb climb.launch.py
```

Usar 0 para desactivar. Cambiar la masa requiere relanzar Gazebo. Es una prueba de simulacion, no una validacion de capacidad de los motores.

## Subida de patas: lift_legs

`lift_legs` recupera el plegado bilateral relativo anterior, con rodillas en sentido positivo (+180 grados) y caderas ligeramente mas abiertas (-105 grados en lugar de -90). Ambas articulaciones se mueven simultaneamente desde la postura medida al recibir la orden: la cadera completa su recorrido cuando la rodilla alcanza +135 grados, y esta continua hasta +180. Limite de 4 grados/s, palanca inmovil. No se realiza una extension previa de las patas. `movimiento_eficiente` conserva exactamente la trayectoria original (-90/+180). `idle` detiene cualquier movimiento. El contrapeso se mantiene en 0.20 kg. Los 15 grados adicionales son una prueba de simulacion y comprobar interferencias, apoyos y estabilidad en Gazebo.
