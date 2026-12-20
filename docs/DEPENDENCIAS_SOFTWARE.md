# Dependencias de software de Eltronico

Estimación estática del sistema entregado, obtenida de `package.xml`, `setup.py`, las importaciones Python y los LEEME de los tres workspaces. No es una comprobación de la Raspberry en funcionamiento ni incluye el cierre transitivo de paquetes del sistema.

**Estimación global:** 34 nombres de dependencias externas al proyecto declaradas directamente en los manifiestos, incluyendo compilación; se añaden las bibliotecas hardware y las importaciones específicas no declaradas. No equivale al número total de paquetes que se instalarán.

## Entornos

| Entorno | Base documentada | Función |
|---|---|---|
| Raspberry Pi 4B | Debian 13 como anfitrión; Docker con imagen local `ros2_jazzy`, contenedor `ros2_jazzy_container`; ROS 2 Jazzy y Python 3 dentro del contenedor | Servidor de hardware, TUI y mando IR de `real_ws` |
| PC | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic | `sim_ws` o, en otra terminal independiente, `sim_pie_ws` |
| Desarrollo | colcon, ament_python/ament_cmake, setuptools, compilador C++ y CMake según paquete | Compilación de los workspaces |

## Dependencias declaradas directamente

Las cifras cuentan nombres únicos externos a cada workspace, incluidos paquetes de compilación. No cuentan paquetes del sistema arrastrados por otras dependencias; los nombres propios de otro workspace sí aparecen como dependencia externa de ese workspace. No deben sumarse como si fueran instalaciones independientes.

### real_ws
Paquetes propios: 3; dependencias directas externas: 16.

Paquetes: `eltronico_common`, `eltronico_ir`, `gpio_topics`.

`ament_cmake`, `ament_cmake_python`, `ament_index_python`, `ament_python`, `launch`, `launch_ros`, `lifecycle_msgs`, `python3-evdev`, `python3-libgpiod`, `python3-yaml`, `rcl_interfaces`, `rclpy`, `rosidl_runtime_py`, `sensor_msgs`, `std_msgs`, `std_srvs`.

### sim_ws
Paquetes propios: 4; dependencias directas externas: 27.

Paquetes: `eltronico`, `eltronico_gemelo`, `eltronico_sim`, `eltronico_twin`.

`ament_cmake`, `ament_index_python`, `ament_python`, `controller_manager`, `eltronico_common`, `forward_command_controller`, `geometry_msgs`, `gz_ros2_control`, `joint_state_broadcaster`, `launch`, `launch_ros`, `nav_msgs`, `python3-matplotlib`, `python3-numpy`, `python3-pil.imagetk`, `python3-tk`, `python3-yaml`, `rclcpp`, `rclcpp_lifecycle`, `rclpy`, `robot_state_publisher`, `ros_gz_bridge`, `ros_gz_interfaces`, `ros_gz_sim`, `sensor_msgs`, `std_msgs`, `visualization_msgs`.

### sim_pie_ws
Paquetes propios: 2; dependencias directas externas: 19.

Paquetes: `eltronico`, `eltronico_climb`.

`ament_cmake`, `ament_index_python`, `controller_manager`, `forward_command_controller`, `gz_ros2_control`, `joint_state_broadcaster`, `launch`, `launch_ros`, `nav_msgs`, `rcl_interfaces`, `rclcpp`, `rclcpp_lifecycle`, `robot_state_publisher`, `ros_gz_bridge`, `ros_gz_interfaces`, `ros_gz_sim`, `rosgraph_msgs`, `sensor_msgs`, `std_msgs`.

## Bibliotecas para el hardware de la Raspberry

| Módulos importados | Biblioteca o grupo | Necesidad |
|---|---|---|
| `board`, `busio` | Adafruit Blinka | Acceso I²C/SPI |
| `adafruit_pca9685` | Adafruit CircuitPython PCA9685 | Control PWM |
| `adafruit_motor` | Adafruit CircuitPython Motor | Servo delantero |
| `adafruit_mpu6050` | Adafruit CircuitPython MPU6050 | IMU activada |
| `neopixel_spi` | Adafruit CircuitPython NeoPixel SPI | Anillo activado |
| `lgpio` | Biblioteca lgpio | GPIO/feedback y backend de ultrasonidos del servidor |
| `evdev` | python3-evdev | Receptor IR real |
| `gpiod` | python3-libgpiod | Paquete auxiliar gpio_topics |
| `yaml` | PyYAML / python3-yaml | Configuración y trayectorias |

Las bibliotecas de hardware no quedan todas resueltas por rosdep ni por `setup.py`; el LEEME de `eltronico_common` indica su instalación separada. Algunas se importan solo cuando se activa el backend correspondiente. Con `--simulate` no se abren los dispositivos físicos. `lgpio` y `gpiod` no son el mismo módulo ni se deben sustituir uno por otro.

## PC de simulación y herramientas opcionales

- Gazebo Harmonic y su integración ROS: `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_interfaces`, `gz_ros2_control`, `controller_manager`, `robot_state_publisher`, `forward_command_controller` y `joint_state_broadcaster`.
- NumPy y PyYAML para cálculos/configuración; Matplotlib para análisis y visualización del gemelo; Tkinter y Pillow/ImageTk para el panel gráfico.
- `rosbag2_py` para herramientas que extraen movimientos de rosbag; bindings Python de Gazebo (`gz`) suministrados con el entorno compatible de Harmonic. Son imports detectados, aunque no figuran todos expresamente en package.xml.
- pytest para pruebas Python; los tests C++ declaran ament_cmake_test y ament_lint.
- FreeCAD y KiCad son herramientas de diseño; no son necesarios para ejecutar el servidor del robot.
- latexmk y pdfLaTeX/TeX Live, con paquetes usados por el preámbulo, son herramientas de documentación. Las fuentes finales se incorporarán posteriormente.
- MQTT/paho aparece en el script heredado, pero los ejecutables ROS actuales rechazan --mqtt-host. No se cuenta como requisito del modo ROS. PyBullet corresponde al histórico y no al entorno de simulación actual descrito aquí.

## Condiciones para que funcione el conjunto

- Habilitar I²C y SPI en la Pi y el overlay `gpio-ir,gpio_pin=18` para el receptor. El contenedor debe tener acceso a los dispositivos usados y a los permisos correspondientes: GPIO, I²C, SPI y entrada de eventos según los backends activados.
- Cargar ROS 2 Jazzy y después el workspace compilado. Para `sim_ws`, cargar antes `real_ws`, porque los gemelos importan `eltronico_common`.
- `sim_ws` y `sim_pie_ws` contienen paquetes `eltronico` distintos: no cargar ambos overlays en la misma terminal.
- Mantener la configuración ROS de red documentada: `ROS_DOMAIN_ID=67` y descubrimiento de subred.
- Conservar la imagen de Docker y la combinación de bibliotecas que haya funcionado. Los manifiestos no son un bloqueo completo de versiones; no se ha probado reinstalar todo desde cero en esta revisión.

## Registrar las versiones antes de actualizar

Ejecutar en el entorno que realmente ejecuta el robot o la simulación y guardar los resultados:

```bash
python3 -m pip freeze > dependencias_python.txt
dpkg-query -W > paquetes_sistema.txt
ros2 pkg list > paquetes_ros.txt
```

En el anfitrión de la Pi, anotar también el identificador de la imagen `ros2_jazzy` (`docker image inspect ros2_jazzy`). Conservar los archivos de calibración y configuración antes de actualizar paquetes. El número total instalado, las versiones exactas, el tamaño en disco y las dependencias transitivas requieren ese inventario real; no se estiman a partir del tamaño del código.

Datos legibles por herramientas: `dependencias_software.json`.
