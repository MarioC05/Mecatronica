# Eltronico — ROS 2 Jazzy + Gazebo Harmonic

Paquete de simulación y control de Eltronico. Incluye el URDF y sus mallas, el mundo con escaleras, `gz_ros2_control` y un nodo C++ con modos `IDLE`, `WALK`, `TURN_LEFT`, `TURN_RIGHT` y `CLIMB`. `AVOID_OBSTACLE` queda reservado y no se acepta como orden de movimiento.

## Compilar

Desde sim_pie_ws:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select eltronico --symlink-install
source install/setup.bash
```

## Ejecutar

```bash
ros2 launch eltronico eltronico_launch.py
```

El lanzamiento inicia Gazebo, el nodo `/eltronico`, los controladores y los puentes de `/clock`, odometría y contactos. **No es necesario iniciarlos por separado.**

En otra terminal, con el entorno cargado:

```bash
ros2 control list_controllers
ros2 topic echo /eltronico/odom --once
ros2 lifecycle set /eltronico configure
ros2 lifecycle set /eltronico activate
ros2 param set /eltronico behavior walk
```

Para iniciar el mismo robot y control con el mundo del pilar (Ø10 cm, 40 cm de alto, situado a 40 cm del frente del chasis):

```bash
ros2 launch eltronico pilar.launch.py
```

El mundo original con escaleras sigue disponible mediante `eltronico_launch.py`.

Para cambiar al giro, con el nodo activo:

```bash
ros2 param set /eltronico behavior turn_right
ros2 param set /eltronico behavior turn_left
```

Al cambiar de behaviour (también a `idle`), el robot vuelve primero a la postura articular
registrada al arrancar (tolerancia de 1 grado) y después inicia el nuevo movimiento. Es un
retorno articular, no un equilibrio activo: durante el retorno no se comprueba la inclinación.
Un fallo detiene el movimiento y al poner `idle` después, el robot regresa a la postura inicial.

Para detener la marcha:

```bash
ros2 param set /eltronico behavior idle
```

## Estado y limitaciones

- `WALK`: conserva el comportamiento anteriormente llamado `TURN_RIGHT`, observado como marcha recta con bola rodante.
- `TURN_LEFT`: conserva el giro experimental observado en Gazebo, aunque no regula un ángulo de giro.
- `TURN_RIGHT`: invierte la alternancia de patas de `TURN_LEFT` y es experimental y tampoco regula un ángulo de giro.
- `CLIMB`: contiene la secuencia de aproximación, repliegue de la palanca, avance y comprobación de apoyos, aunque **no está validado subiendo escalones**.
- Los cuatro piñones reciben consignas explícitas de posición con relación 3:1 respecto a su articulación de salida. No se usa `mimic` y el acoplamiento es cinemático, no una transmisión física de esfuerzos.
- La lógica C++ se probó con datos simulados y hay que verificar sensores, contactos y actuadores en Gazebo antes de dar la subida por funcional.

## Corrección del engranaje (pendiente de validar en Gazebo)

- Se refleja la colisión del piñón de la cadera derecha respecto a la izquierda.
- Se conservan los ejes, límites, mallas y trayectoria de `WALK` y `CLIMB`.
- El controlador de posición ahora espera 9 valores: los 5 originales y los 4 piñones en el orden de `config/controllers.yaml`.
- Para verificar el giro, con el nodo en `walk`, consultar `ros2 topic echo /joint_states` y comprobar que cada piñón sigue aproximadamente tres veces el ángulo de su salida (ejes opuestos). Si la rodilla derecha sigue inmóvil, comparar su estado medido con las consignas de `/forward_position_controller/commands`.

Pruebas sin ROS, desde el directorio raíz del paquete `eltronico`:

```bash
g++ -std=c++17 -Iinclude src/eltronico/ControlCore.cpp tests/test_controlcore.cpp -o /tmp/test_eltronico
/tmp/test_eltronico
```

## Ajuste de velocidad de WALK (experimental)

La configuración experimental de WALK se documentó cuando la escalera estaba a 20 cm
el mundo actual sitúa la primera cara de la escalera a 50 cm del frente del chasis.
Usa `walk_period_s: 2.5`,
`walk_hip_amp_deg: 9.0` y `walk_knee_amp_deg: 10.5`. WALK conserva la marcha
lenta a menos de 3 cm de la arista (medidos desde el centro de la bola más
adelantada) y CLIMB y TURN_LEFT conservan el umbral original de 6 cm.
El periodo lento sigue siendo 6 s. El perfil es experimental y no se ha
validado en Gazebo ni en hardware. Se puede modificar el periodo mientras
el robot camina:

```bash
ros2 param set /eltronico walk_period_s 2.7
ros2 param set /eltronico walk_period_s 2.5
ros2 param set /eltronico walk_period_s 3.0
```

Rango 2–6 s. Los periodos inferiores a 2.7 s pueden recortar las consignas
por el limitador de 30 grados/s, especialmente en las rodillas. No se
garantiza mayor velocidad lineal. La fase se integra sin reiniciarse al
cambiar el periodo. TURN_LEFT, CLIMB, marcha con palanca recogida y
aproximación lenta conservan sus periodos originales. No se modifican
URDF, ganancia de posición, amplitudes, rumbo ni transmisión.

Solo para simulación: el límite por defecto de 30 grados/s de salida sigue siendo el
de la versión funcional (`joint_speed_deg_s` en `config/params.yaml`), aunque no corresponde al requisito de 13 grados/s del
hardware. Las pruebas físicas de los periodos nuevos siguen pendientes.

## Longitud del paso de WALK (experimental)

Se pueden ajustar las amplitudes de cadera y rodilla independientemente
sin reiniciar la fase. Los valores de referencia de 7.2 y 9.6 grados
permiten recuperar las amplitudes de la marcha anterior. La cadera oscila alrededor de su offset original (-10 grados
sin corrección de rumbo) y la rodilla conserva su perfil de recuperación.
La amplitud de cadera es un semirrecorrido nominal y el PD de rumbo sigue
modulando ambos lados. Los nuevos ajustes solo afectan WALK en suelo llano
con palanca extendida, no TURN_LEFT, CLIMB ni aproximación lenta.

```bash
# Primero aumentar el recorrido, sin acelerar el ciclo.
ros2 param set /eltronico walk_period_s 3.0
ros2 param set /eltronico walk_hip_amp_deg 8.5
ros2 param set /eltronico walk_knee_amp_deg 10.5
# Si funciona, probar un paso mayor.
ros2 param set /eltronico walk_hip_amp_deg 9.5
# Luego probar un periodo menor (puede actuar el limitador de velocidad).
ros2 param set /eltronico walk_period_s 2.7
# Restaurar la configuración funcional.
ros2 param set /eltronico walk_period_s 3.0
ros2 param set /eltronico walk_hip_amp_deg 7.2
ros2 param set /eltronico walk_knee_amp_deg 9.6
```

Rangos de ensayo: cadera 5–12 grados y rodilla 6–15 grados. Los cambios
se interpolan a 3 grados de amplitud por segundo y se conserva el límite
de consigna articular de 30 grados/s. Con amplitudes grandes o periodos
cortos dicho límite puede recortar la trayectoria. Mayor amplitud no
implica necesariamente más desplazamiento ni seguridad mecánica y probar
progresivamente en Gazebo. No se altera la protección por inclinación.
No se han validado físicamente los nuevos perfiles.


## Refactorización según ASR_2025

Consultar [CAMBIOS_ASR.md](CAMBIOS_ASR.md) para el detalle de arquitectura,
pruebas, decisiones y limitaciones. El ejecutable se llama ahora
`eltronico_node` y los comandos `ros2 launch` anteriores siguen siendo válidos.

```bash
# Desde el workspace, después de compilar:
colcon test --packages-select eltronico
colcon test-result --verbose
```

Para ejecutar las nueve pruebas del núcleo sin ROS, desde la raíz del paquete:

```bash
bash tests/run_tests.sh
```

Los linters de ament están disponibles como opción (no validados):

```bash
colcon build --packages-select eltronico --symlink-install --cmake-args -DELTRONICO_ENABLE_LINT=ON
colcon test --packages-select eltronico
colcon test-result --verbose
```

### Rearme y CLIMB

Ante pérdida de feedback durante el movimiento, salto del reloj, bloqueo de
una articulación detectado por el monitor o pérdida de apoyos durante las
fases críticas de CLIMB, el núcleo retiene un fallo y deja de generar la marcha.
El mantenimiento de posición utiliza datos finitos disponibles, aunque no es una
parada de emergencia física ni garantiza ausencia de movimiento.

Después de comprobar la causa del fallo, solicitar `behavior idle`, esperar
el mensaje de rearme/IDLE y solo después solicitar el nuevo comportamiento.
No se reanuda automáticamente cuando vuelve el sensor.

El nodo de Gazebo no dispone de un sensor de proximidad real. CLIMB se detiene
antes de avanzar si no dispone de la distancia válida al escalón. Para un
ensayo exclusivamente de simulación, habilitar explícitamente la aproximación
geométrica antes de seleccionar CLIMB:

```bash
ros2 param set /eltronico climb_allow_geometric_clearance true
ros2 param set /eltronico behavior climb
```

Esto no valida las colisiones ni el apoyo mecánico de la subida. Las fases de
repliegue, avance y plegado exigen ambos apoyos confirmados y verificar esta
hipótesis con el equipo mecánico. No usar en hardware real.

`frequency`, `step_number` y `joint_speed_deg_s` son parámetros de arranque
modificar el YAML y relanzar el nodo. Los ajustes de WALK siguen siendo dinámicos.
