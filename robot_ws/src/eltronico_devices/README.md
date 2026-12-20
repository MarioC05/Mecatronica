# Interfaz ROS 2 de Eltronico

En el contenedor, cargar `source ~/ros2_ws/install/setup.bash`.

Servidor de prueba: `ros2 run eltronico_devices servos_ros2 server --simulate`.
Servidor hardware: `ros2 run eltronico_devices servos_ros2 server`.
TUI en otra terminal: `ros2 run eltronico_devices servos_ros2 tui`.
En este PC: `source /opt/ros/jazzy/setup.bash` y `python3 servos_ros2.py tui`.
Usar los mismos `--channels` y `--pins` en cliente y servidor. El servidor carga los neutros del INI de su usuario. S guarda en el servidor.

Los estados son std_msgs/String con JSON y se publican a 20 Hz. Todos los get usan std_msgs/Empty y solicitan un estado inmediato.

| Dispositivo | get y state | set |
|---|---|---|
| Robot | /robot/get, /robot/state | /robot/set, String JSON |
| Servo 1..4 | /servos/servo1/get, /servos/servo1/state | /servos/servo1/set, Float64 velocidad normalizada -1..1 limitada por --limit |
| Luces | /leds/get, /leds/state | /leds/set, String JSON con field, delta, absolute, toggle, off |
| IMU | /imu/get, /imu/state | Lectura |
| Distancia | /distance/get, /distance/state | Lectura, requiere --distance-backend gpio en servidor |

`/robot/armed/set` usa Bool. `/robot/stop/set` y `/robot/heartbeat/set` usan Empty. El cliente debe emitir heartbeat a 10 Hz mientras su interfaz responde. Si desaparece durante 0,5 s se desarma y solicita neutros. También siguen activos el deadman y la protección por pérdida de feedback.

Ejemplos JSON de /robot/set:

- {"op":"arm"}
- {"op":"stop"}
- {"op":"jog","selected":[0],"delta":0.05,"mirror":false}
- {"op":"trim","selected":[0],"delta":5}
- {"op":"save"}

selected usa índices desde cero. Los estados de servos indican ángulo en grados, RPM, edad de feedback en segundos y PWM calculado en microsegundos. La IMU publica aceleración en m/s² y giro en grados/s. El estado mantiene los campos de la TUI original.

Los pines de feedback y ultrasonidos son propiedad del servidor de dispositivos. Si también se ejecuta gpio_topics, excluirlos de su parámetro pins para evitar conflictos y que se configuren como salidas. Los buses I²C/SPI deben permanecer activos.

Comprobado en simulación: estados de cuatro servos, trim, armado, jog y parada por pérdida de heartbeat. La prueba física requiere PCA9685, sensores y configuración de neutros disponibles en la Raspberry.
