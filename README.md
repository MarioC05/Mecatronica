# Robot Sube-Escaleras: Eltronico

Proyecto de la asignatura **Mecatrónica** del **Grado en Ingeniería de Robótica Software** de la **Universidad Rey Juan Carlos (URJC)**.

![Eltronico](media/robot_real/robot_nov.jpeg)
*El robot a 19 de noviembre de 2026. Modelo CAD vigente: [`docs/figuras/eltronico-general.png`](docs/figuras/eltronico-general.png).*

> **Estado:** prototipo. Anda, recoge el apoyo delantero y esquiva el obstáculo en simulación. En el robot real se han ejecutado aproximación, retracción y avance. **La subida completa del escalón no está validada en el robot real**: el servo de la cadera derecha (PCA0) está dañado y el feedback de la rodilla PCA2 se corta. Ver [Pruebas](#pruebas-y-estado).

## Documentación

Los PDF y las fuentes finales se incorporarán en `docs/`. Se conservan las imágenes, los esquemas, las dependencias y las pruebas como recursos de documentación. Los PDF que ya existen son versiones anteriores pendientes de sustituir.

| Documento | Archivo actual |
|---|---|
| Informe técnico | [`docs/informe.pdf`](docs/informe.pdf) |
| Manual de usuario | [`docs/manual_usuario.pdf`](docs/manual_usuario.pdf) |
| Manual de mantenimiento | [`docs/manual_mantenimiento.pdf`](docs/manual_mantenimiento.pdf) |
| Dossier 2D opcional de piezas | [`docs/planos_piezas.pdf`](docs/planos_piezas.pdf) |
| Cálculos de motores y baterías | [`docs/calculos/`](docs/calculos/) |
| Diseño conceptual, QFD, Gantt y PERT | [`docs/referencia/`](docs/referencia/) |

## Equipo: grupo F

| Integrante | GitHub | Reparto principal |
|---|---|---|
| Adrián Manzanares Romera | [Amanza17](https://github.com/Amanza17) | CAD, sistema principal, TUI y migración a ROS 2, impresión y montaje |
| Claudia Élez Mencía | [celezm](https://github.com/celezm) | Circuito y baterías, mando IR (botón físico), integración, gemelo digital y simulación en Gazebo |
| Mario Casero Sández | [MarioC05](https://github.com/MarioC05) | Selección de motores y cálculos, rediseño de piezas, controladores |
| Rebeca Castilla Puerta | [rumbahuh](https://github.com/rumbahuh) | Controladores de locomoción, evasión y subida en simulación, y su migración |

## Objetivo y requisitos

Diseñar, fabricar y programar un robot terrestre capaz de **subir al menos un peldaño** de las escaleras del laboratorio III de la URJC (contrahuella de 179 mm y huella de 299 mm). Debe mantener la estabilidad y evitar obstáculos durante la aproximación.

| Requisito del enunciado | Cómo lo resuelve Eltronico | Estado |
|---|---|---|
| Subir un peldaño en **menos de 1 min** | Modo `climb_n`: aproximación, retracción del apoyo, avance y subida grabada | No validado en el robot real |
| Evitar obstáculos desde **20 cm** de la contrahuella | Ultrasonidos frontal: rodea un obstáculo a menos de 16 cm y para a 8 cm del escalón | Implementado |
| Máximo **25 × 25 × 25 cm** | 230 × 249 × 243,8 mm en reposo | Cumple en reposo y en marcha y la subida grabada sale del cubo |
| **Baterías recargables** | LiPo 2S de 7,4 V y 1100 mAh | Cumple |
| **Estructura propia** | Chasis y patas impresos en ABS/PETG | Cumple |
| Interfaz para **iniciar y detener** | Mando IR (0 + PLAY arranca, PLAY para) y TUI | Implementado |
| **Sin ruedas** activas | Patas articuladas y la rueda loca es pasiva | Cumple |

## Diseño seleccionado

En el diseño conceptual se estudiaron cuatro alternativas:

1. cuadrúpedo tipo perro (calificación 4,08)
2. **bípedo con cuerpo horizontal y rueda loca delantera retráctil (4,11)**
3. serpiente modular (3,33)
4. mecanismo lineal tipo impresora 3D (3,48).

Se eligió el **bípedo**: dos patas de dos articulaciones (cadera y rodilla) y un apoyo delantero con rueda loca que se repliega hacia atrás. Detalle en el informe, sección 3, y en [`docs/referencia/matriz_seleccion.pdf`](docs/referencia/matriz_seleccion.pdf).

## Características

| | |
|---|---|
| Dimensiones en reposo | 230 × 249 × 243,8 mm |
| Articulaciones | 4 Parallax Feedback 360 (#3432), servos continuos con feedback Hall. Reducción 3:1 (12/36 dientes), casi 360° |
| Apoyo delantero | Servo MG90S (PCA4) y bola loca Pololu 951 |
| Control | Raspberry Pi 4B con ROS 2 Jazzy en Docker y PCA9685 (I²C 0x40) |
| Sensores | IMU MPU6050, ultrasonidos HC-SR04, encoders Hall, receptor IR NEC (BCM18) |
| Indicador | Anillo NeoPixel de 12 LED (BCM10) |
| Alimentación | LiPo 2S 1100 mAh y PCB propia con salidas de 6 V para servos, 5 V para Pi y periféricos y adaptación ECHO integrada, sin divisor externo. Archivos en [`docs/esquemas_electricos/pcb_alimentacion/`](docs/esquemas_electricos/pcb_alimentacion/) |
| Fabricación | Bambu Lab H2D. ABS: engranaje grande de la cadera, ejes y casquillos. PETG: piñones, engranajes de rodilla y del apoyo y el resto de piezas. Funda del caster en TPU |

## Estructura de carpetas

```text
entrega/
├── README.md
├── real_ws/                    # ROS 2 del robot real (se ejecuta en la Raspberry Pi)
│   ├── src/eltronico_common/   #   servidor de hardware, TUI, LIFECYCLE, ANDAR, nodo posicion
│   ├── src/eltronico_ir/       #   lector del mando IR (botón físico)
│   ├── src/gpio_topics/        #   GPIO como topics
│   └── config_raspberry/       #   copia de servos.ini de la Pi (neutros y ceros calibrados)
├── sim_ws/                     # ROS 2 + Gazebo Harmonic (PC)
│   └── src/{eltronico, eltronico_sim, eltronico_twin, eltronico_gemelo}
├── cad/
│   ├── ensamble/eltronico_patas.FCStd
│   └── stl/                    # piezas imprimibles (patas, chasis, repuestos de diciembre)
├── docs/                       # informe, manuales, cálculos, esquemas, pruebas, figuras
├── media/                      # fotos y vídeos del robot real y de la simulación
└── historico/                  # código anterior (PyBullet, TUI sin ROS, prototipos IR)
```

## Requisitos de software

- **PC:** Ubuntu 24.04, ROS 2 Jazzy y Gazebo Harmonic.
  ```bash
  sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-controllers python3-colcon-common-extensions \
    python3-numpy python3-matplotlib python3-yaml python3-tk python3-pil.imagetk
  ```
- **Raspberry Pi 4B:** Debian 13 con Docker y imagen `ros2_jazzy`, contenedor `ros2_jazzy_container` y workspace `~/ros2_ws`. Necesita I²C, SPI y `dtoverlay=gpio-ir,gpio_pin=18` en `/boot/firmware/config.txt`, además de `python3-evdev` para el mando.
  - Dentro del contenedor, desde apt: `python3-lgpio`, `python3-libgpiod` (1.x), `python3-evdev` y `python3-yaml`.
  - Desde pip: las librerías de Adafruit de [`real_ws/requirements-pi.txt`](real_ws/requirements-pi.txt).
  - El contenedor necesita acceso a `/dev/i2c-1`, `/dev/spidev0.0`, `/dev/gpiochip0`, `/dev/gpiomem` y `/dev/input`.
  - Detalle completo en [`docs/DEPENDENCIAS_RASPBERRY.md`](docs/DEPENDENCIAS_RASPBERRY.md).

## Instalación y compilación

```bash
source /opt/ros/jazzy/setup.bash

# 1. Robot real (en la Pi solo hace falta este)
cd real_ws
colcon build --symlink-install
source install/setup.bash
cd ..

# 2. Simulación (necesita real_ws cargado antes: usa eltronico_common)
cd sim_ws
colcon build --symlink-install
source install/setup.bash
cd ..

```

La simulación activa está reunida en `sim_ws`. La guía de lanzamiento actual está en
[`sim_ws/README.md`](sim_ws/README.md).
El controlador C++ anterior está en `historico/simulacion_20dic/sim_pie_ws` y se compila por separado.

Tests: `cd real_ws && colcon test && colcon test-result --verbose`.

## Lanzar el robot real

Conéctate a la Pi con `ssh eltronico@raspberrypi.local`. Cada sesión interactiva entra en el contenedor`quitros` sale a la Pi y `ros` vuelve a entrar. En **cada** terminal:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=67 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

```bash
# Terminal 1: servidor de hardware con LIFECYCLE, IR, ANDAR y ultrasonidos
ros2 run eltronico_common servidor --distance-backend gpio --walk-real-config src/eltronico_common/config/posicion.yaml
# Terminal 2: TUI
ros2 run eltronico_common tui --walk-real
# Terminal 3: mando IR
ros2 run eltronico_ir logger_ir
```

Otras opciones:
- `servidor --auto-neutral` recalibra los neutros al arrancar.
- `servidor --ir-zero` permite calibrar el cero con el mando.
- `ros2 launch eltronico_common servidor.launch.py simular:=true` ejecuta el servidor sin hardware.

## Lanzar la simulación

Desde `entrega/`, prepara ambas terminales con el mismo dominio y partición.

```bash
export ROS_DOMAIN_ID=93
export GZ_PARTITION=eltronico_93
export ROS_LOG_DIR="$PWD/sim_ws/log/ros"
```

```bash
source /opt/ros/jazzy/setup.bash
source real_ws/install/setup.bash
source sim_ws/install/setup.bash
ros2 launch eltronico_sim simulacion.launch.py      # Robot, tubo y escalón. Añade headless:=true para ejecutar sin ventana.
ros2 run eltronico_sim panel_andar                   # en otra terminal: hace de mando
```

Otras simulaciones:

```bash
ros2 launch eltronico_sim escaleras_obstaculos.launch.py marcha:=andar modo_andar:=esquivar
ros2 launch eltronico_gemelo gemelo_gazebo.launch.py   # gemelo que refleja el robot real
```

La marcha de pie actual se selecciona con el botón 2 del panel, arrancando con
`de_pie:=true robot_x:=0.01`. El 3 camina por arrastre, el 9 esquiva, el 7 ejecuta
el escalón original y el 5 prueba la aproximación sin subir. El levantamiento y
la subida completa siguen pendientes. Los pasos de instalación del controlador
C++ anterior se conservan dentro de `historico/simulacion_20dic/sim_pie_ws`.

## Uso: TUI y mando

**TUI.** TAB cambia de pestaña, Z va a CERO, V va a LIFECYCLE y Q sale. **ESPACIO o Esc paran en cualquier pestaña.**

| Pestaña | Uso |
|---|---|
| SERVOS | Mover motores a mano. 1-4 eligen motor y A habilita y W/S velocidad y J/L neutro sin A y S guarda |
| CERO | Postura de referencia. R recupera y flechas ajustan y G guarda y 0 vuelve al cero |
| LIFECYCLE | 1 `walk`, 2 `paired`, 3 `retract`, 4 `extend`, 5 `climb`, 6 `stair`, 7 `climb_n`. W/Intro inicia, N pasa a la subida, C continúa tras un fallo |
| GRABAR / REPETIR | Grabar movimientos por puntos en `~/.config/eltronico/movimientos/` y reproducirlos |
| ANDAR | 1-3 rueda (adelante, atrás, caderas a 180°), 4-5 paso a paso con IMU, 6 esquivar obstáculo hasta el escalón |
| IR | I activa el mando |

**Mando IR (botón físico).** En la pestaña IR pulsa **I**. Después, en el mando, **0** y luego **PLAY/PAUSE**: arranca el modo 7. **PLAY/PAUSE** para el robot.

**En simulación** (`panel_andar` o el mando):

| Botón | Acción |
|---|---|
| 1 | TELEOP (2/8/4/6 o flechas) |
| 3 | ANDAR |
| 9 | ESQUIVAR |
| 0 y luego PLAY | Subir |
| PLAY o 5 | Parar |

Instrucciones completas en el [manual de usuario](docs/manual_usuario.pdf).

## Arquitectura ROS 2

```mermaid
flowchart LR
  subgraph real_ws["real_ws: Raspberry Pi 4B (Docker)"]
    HW[[PCA9685, feedback Hall,<br/>IMU, HC-SR04, NeoPixel]]
    DEV["/eltronico_devices<br/>(servidor)"]
    TUI["/eltronico_tui"]
    POS["/eltronico_posicion"]
    IR["/logger_ir · /mando_ir"]
    RX[[Receptor IR BCM18]]
    HW <--> DEV
    TUI -- "/robot/set · /robot/heartbeat/set" --> DEV
    DEV -- "/robot/state (JSON, 20 Hz)" --> TUI
    POS -- "/servos/servoN/set" --> DEV
    DEV -- "/robot/state" --> POS
    RX --> IR
    IR -- "/ir/evento" --> DEV
  end
  subgraph sim_ws["sim_ws: PC"]
    GZ[[Gazebo Harmonic<br/>gz_ros2_control]]
    MOD["/eltronico_modos<br/>/eltronico_andar<br/>/eltronico_esquivar"]
    PAN["/eltronico_panel_andar"]
    CUB["/eltronico_cubo"]
    CPP["/eltronico (C++ lifecycle)"]
    MOD -- "/forward_position_controller/commands" --> GZ
    GZ -- "/joint_states · /eltronico/imu · /eltronico/ultrasonido" --> MOD
    PAN -- "/ir/evento" --> MOD
    GZ -- "/joint_states" --> CUB
    CPP -- "/forward_position_controller/commands" --> GZ
    GZ -- "/eltronico/odom · contactos" --> CPP
  end
```

Servicios: el nodo `/eltronico_posicion` ofrece `~/arm`, `~/stop`, `~/set_zero` y `~/calibrate` (std_srvs/Trigger). El controlador C++ usa las transiciones lifecycle (`configure`, `activate`). Seguridad: si el servidor pasa más de 0,5 s sin heartbeat, desactiva el microservo y para.

## Parámetros principales

| Fichero | Contenido |
|---|---|
| [`real_ws/src/eltronico_common/config/posicion.yaml`](real_ws/src/eltronico_common/config/posicion.yaml) | Mapa `servos: [2, 4, 1, 3]`, `gear_ratio: -3`, límites (cadera −3…3°, rodilla −38…0°), `kp: 0.5`, `max_speed: 0.1` y ángulos del apoyo delantero (sin calibrar) |
| [`real_ws/config_raspberry/servos.ini`](real_ws/config_raspberry/servos.ini) | Neutros (PCA0-3: 1720/1720/1730/1720 µs), cero de cada pata, orientaciones. En la Pi está en `~/.config/eltronico/servos.ini` |
| `real_ws/src/eltronico_common/eltronico_common/data/*.json` | Trayectorias: `walk_cycle`, `walk_paired`, `walk_advance` y `subida_escalon` |
| `walk_cycle.py` / `rueda.py` | Mando 0,12–0,40, tolerancia 2,5° / obstáculo a 16 cm, parada a 8 cm |
| [`real_ws/src/eltronico_ir/config/mapeo_mando.txt`](real_ws/src/eltronico_ir/config/mapeo_mando.txt) | Códigos NEC de los 21 botones |
| [`sim_ws/src/eltronico/config/params.yaml`](sim_ws/src/eltronico/config/params.yaml) | `frequency: 50.0`, `behavior: idle`, `step_number: 1` |
| [`sim_ws/src/eltronico_sim/config/esquivar.yaml`](sim_ws/src/eltronico_sim/config/esquivar.yaml) | `near_m: 0.20`, `clear_m: 0.40`, `hip_deg: 120` |
| Argumentos de `simulacion.launch.py` | `distancia_obstaculo` 25, `retroceder_hasta` 20, `velocidad_subida` 40, `lado` izquierda/derecha/auto, `tubo_x` 0.6 |

## Pruebas y estado

- **Simulación:**
  - En PyBullet, la marcha lenta y la aproximación funcionan con el par calculado (144,97 mm en 25,64 s).
  - El gemelo completa los modos LIFECYCLE dentro del cubo durante la marcha.
  - En Gazebo hay grabaciones de marcha y evasión. Con el robot de pie, la subida acaba en caída ([`media/simulacion/`](media/simulacion/)).
- **Robot real:**
  - Se ejecutan la aproximación, la retracción y 5 ciclos de avance. Se para al plegar: «PCA0 sin avance».
  - PCA0 gira igual con mando positivo y negativo.
  - PCA2 pierde el feedback.
  - La Pi registró bajadas de tensión. Detalle en [`docs/pruebas/RECAP_16-18_12.md`](docs/pruebas/RECAP_16-18_12.md).
- **Tests automáticos:**
  - `real_ws`: 125/125.
  - Controlador C++ archivado (`historico/simulacion_20dic/sim_pie_ws`): 20/20, resultado anterior.
  - `eltronico_sim`: 56/56 en la revisión actual antes de reorganizar.
  - `eltronico_gemelo`: 25/25.
  - `eltronico_twin`: 11/12.
  - C++ de `sim_ws`: 6/7. Los dos fallos ya estaban en el código original.

Tabla completa prueba/esperado/obtenido en el informe, sección 8.

## Media

- [`media/robot_real/`](media/robot_real/): fotos del montaje y vídeos de prueba de la cadera y de una pata montada.
- [`media/simulacion/`](media/simulacion/): marcha (`walk`), evasión (`avoid`), subida (`climb-general`, `eltronico-climb-only-legs`) y fallos (`eltronico-fail`).

## Histórico

[`historico/`](historico/) guarda el código anterior sin limpiar, como registro. Su [`README`](historico/README.md) explica cada carpeta y por qué se dejó:

| Carpeta | Contenido |
|---|---|
| `pybullet/` | Primer simulador (oct.–nov.), ramas de control y simulación de arrastre del 17/12 |
| `tui_sin_ros/` | TUI 2.8.1 en Python + curses con MQTT, anterior a ROS 2 |
| `ros2_inicial_pi/` | Primeros paquetes ROS 2 de la Pi |
| `ros2_controlador_cpp_9dic/` | Controlador C++ de Gazebo a 9/12 |
| `ir_prototipos/` | Sketches de Arduino y lector Python del receptor IR |
