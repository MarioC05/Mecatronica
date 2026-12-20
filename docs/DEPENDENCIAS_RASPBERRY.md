# Dependencias de la Raspberry Pi (real_ws en ROS 2 Jazzy con Docker)

Este documento recoge lo que necesita **la Pi** para ejecutar `real_ws`. Los datos salen de:
- el código entregado: imports, opciones de línea de comandos y rutas de `/dev`;
- los `package.xml`;
- lo registrado sobre el despliegue en `MEMORIA_PROYECTO.md` (24/11 y 10/12).

Cada dato indica su origen:
- **[código]** se lee en el código;
- **[registrado]** está anotado en la memoria del proyecto;
- **[deducido]** se infiere y no se ha comprobado en la Pi.

Para la Pi y el PC en conjunto, ver [`DEPENDENCIAS_SOFTWARE.md`](DEPENDENCIAS_SOFTWARE.md).

## 1. Cómo está montada la Pi

| Capa | Qué hay | Origen |
|---|---|---|
| Anfitrión | Raspberry Pi 4B, Debian 13, Docker habilitado al arranque | [registrado] |
| Imagen | `ros2_jazzy` (local; no hay Dockerfile en el repositorio) | [registrado] |
| Contenedor | `ros2_jazzy_container`, política `unless-stopped`, red `host`, `ROS_DOMAIN_ID=67` | [registrado] |
| Usuario | Las terminales de `eltronico` entran como usuario `ros` con `~/ros2_docker/terminal_ros.bash`. `quitros` sale y `ros` entra | [registrado] |
| Workspace | Anfitrión: `~/ros2_docker/ros2_ws` (fuentes en `src/`). Contenedor: `/home/ros/ros2_ws` (`~/ros2_ws`) | [registrado] |
| Calibración | `~/.config/eltronico` montado en `/home/ros/.config/eltronico` (`servos.ini`, movimientos, `fallos.jsonl`) | [registrado] |
| Fuera de la Pi | Gazebo, RViz y ros2_control no están en el contenedor; corren en el PC | [registrado] |

La base de la imagen no está registrada. Si es la oficial `ros:jazzy`, es **Ubuntu 24.04 (noble)** y las versiones de apt de la sección 4 son las de noble [deducido].

## 2. Qué se ejecuta en la Pi y qué carga

| Ejecutable | Paquete | Librerías externas que importa | Si faltan |
|---|---|---|---|
| `servidor` | `eltronico_common` | `board`, `busio`, `adafruit_pca9685`, `lgpio` (PCA9685 + feedback Hall) | **No arranca**: son obligatorias sin `--simulate` [código] |
| | | `adafruit_motor` (microservo PCA4, se crea al arrancar) | **No arranca** [código] |
| | | `adafruit_mpu6050` (IMU, `--imu-backend i2c`, por defecto) | La IMU muestra «ERROR IMU»; el resto sigue [código] |
| | | `lgpio` (HC-SR04, solo con `--distance-backend gpio`) | Muestra «ERROR sensor» [código] |
| | | `board`, `neopixel_spi` (NeoPixel, `--led-backend spi`, por defecto; se carga al encender el anillo) | Error en la pestaña NEOPIXEL [código] |
| | | `yaml` (`--walk-real-config`, trayectorias) | No carga LIFECYCLE [código] |
| | | `paho.mqtt` (solo `--mqtt-host`) | Opcional; los ejecutables ROS no lo usan [código] |
| `tui` | `eltronico_common` | Solo ROS y `curses` (biblioteca estándar). No toca hardware | Necesita una terminal interactiva (`docker exec -it` / SSH) [código] |
| `posicion` | `eltronico_common` | ROS, `yaml` | — [código] |
| `logger_ir`, `mando_ir` | `eltronico_ir` | `evdev` (`/dev/input/eventN` de `gpio_ir_recv`), `yaml` | Sin receptor: `dispositivo:=ninguno` y `ir/simular` [código] |
| `gpio_topics` | `gpio_topics` | `gpiod` con **API v1** (`Chip.get_line`, `LINE_REQ_DIR_*`); lee `/dev/gpiomem` | No se usa para mover el robot [código] |

Con `servidor --simulate` (o `servidor.launch.py simular:=true`) no se importa ninguna librería de hardware [código].

Paquetes ROS que declaran los `package.xml` de `real_ws`:
- **Ejecución:** `rclpy`, `launch`, `launch_ros`, `ament_index_python`, `std_msgs`, `std_srvs`, `sensor_msgs`, `lifecycle_msgs`, `rcl_interfaces`, `rosidl_runtime_py`.
- **Compilación:** `ament_python`, `ament_cmake`, `ament_cmake_python`.
- **Pruebas:** `python3-pytest`.

Todos están en la base de ROS 2 Jazzy (`ros-jazzy-ros-base`) [código].

## 3. Dispositivos que el contenedor tiene que ver

| Dispositivo | Para qué | Configuración en el anfitrión |
|---|---|---|
| `/dev/i2c-1` | PCA9685 (0x40) e IMU (0x68/0x69): `busio.I2C(board.SCL, board.SDA)` | `dtparam=i2c_arm=on` |
| `/dev/spidev0.0` | NeoPixel por SPI0 MOSI (BCM10): `board.SPI()` | `dtparam=spi=on` |
| `/dev/gpiochip0` | Feedback BCM27/17/5/6 y HC-SR04 con `lgpio` (`--gpiochip 0` por defecto) | — |
| `/dev/gpiomem` | Lectura de GPIO de `gpio_topics` | — |
| `/dev/input/eventN` + `/sys/class/input` | Receptor IR (`gpio_ir_recv`) | `dtoverlay=gpio-ir,gpio_pin=18` |

Todo lo anterior sale del [código]. Los `dtparam`/`dtoverlay` van en `/boot/firmware/config.txt` del **anfitrión** y requieren reiniciar. La línea del IR está [registrada] como instalada; las de I²C y SPI son [deducido], porque el código usa esos buses.

El usuario `ros` necesita permiso de lectura y escritura en esos dispositivos. Está [registrado] que tiene el grupo de lectura del receptor IR; los grupos de `i2c`, `spi` y `gpio` no están registrados [deducido].

Si hay que recrear el contenedor, este es un ejemplo con estos accesos [deducido]. No es el comando original, que no está guardado:

```bash
docker run -d --name ros2_jazzy_container --restart unless-stopped --network host \
  --device /dev/i2c-1 --device /dev/spidev0.0 --device /dev/gpiochip0 --device /dev/gpiomem \
  -v /dev/input:/dev/input --device-cgroup-rule='c 13:* rmw' \
  -v ~/ros2_docker/ros2_ws:/home/ros/ros2_ws -v ~/.config/eltronico:/home/ros/.config/eltronico \
  -e ROS_DOMAIN_ID=67 -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  ros2_jazzy sleep infinity
```

## 4. Qué instalar en cada sitio

### Anfitrión (Debian 13)
- Docker [registrado].
- `python3-evdev` [registrado como instalado también en el anfitrión]. Solo hace falta para probar el IR fuera del contenedor.
- **Opcionales para diagnóstico:**
  - `ir-keytable`: `ir-keytable -t -s rc0` debe dar `scancode = 0x43` con PLAY [código, LEEME de eltronico_ir].
  - `i2c-tools`: `i2cdetect -y 1`.
  - `vcgencmd get_throttled`, para detectar subtensión.

### Contenedor (ROS 2 Jazzy)

Desde apt. Las versiones son las candidatas en Ubuntu 24.04 noble [deducido]:

```bash
sudo apt install ros-jazzy-ros-base python3-colcon-common-extensions \
  python3-yaml python3-evdev python3-lgpio python3-libgpiod python3-pytest python3-pip
```

| Paquete apt | Versión noble | Módulo |
|---|---|---|
| `python3-lgpio` (+ `liblgpio1`) | 0.2.0.0 | `lgpio` |
| `python3-libgpiod` | 1.6.3 (**API v1**, la que usa `gpio_topics`) | `gpiod` |
| `python3-evdev` | 1.7.0 | `evdev` [registrado como instalado en el contenedor] |
| `python3-yaml` | 6.0.1 | `yaml` |

**No uses libgpiod 2.x** (Debian 13 o `pip install gpiod>=2`): cambia la API y `gpio_topics` deja de funcionar [código].

Desde pip. Las librerías de Adafruit no están en apt ni en rosdep (lo dice el LEEME de `eltronico_common`). Lista en [`real_ws/requirements-pi.txt`](../real_ws/requirements-pi.txt):

| Paquete PyPI | Módulo | Versión conocida |
|---|---|---|
| `Adafruit-Blinka` | `board`, `busio` | 10.1.0 [registrado] |
| `adafruit-circuitpython-pca9685` | `adafruit_pca9685` | sin registrar |
| `adafruit-circuitpython-motor` | `adafruit_motor` | sin registrar |
| `adafruit-circuitpython-mpu6050` | `adafruit_mpu6050` | `>=1,<2` [registrado, requirements-imu.txt] |
| `adafruit-circuitpython-neopixel-spi` | `neopixel_spi` | 1.0.16 [registrado] |

```bash
python3 -m pip install --break-system-packages -r ~/ros2_ws/requirements-pi.txt
```

Ubuntu 24.04 exige `--break-system-packages`, o bien un venv creado con `--system-site-packages` para que siga viendo `rclpy` [deducido].

## 5. Problemas conocidos al montarlo en Docker

- **Blinka al arrancar el servidor.** Está [registrado] que hubo «problemas de arranque del servidor por dependencias de Blinka». Blinka detecta la placa leyendo `/proc/device-tree`, y Docker oculta `/sys/firmware` por defecto. Si `import board` falla dentro del contenedor, se puede forzar la placa:
  ```bash
  export BLINKA_FORCEBOARD=RASPBERRY_PI_4B BLINKA_FORCECHIP=BCM2XXX
  ```
  Esta es una solución [deducido], no probada en esta Pi.
- **`lgpio` al pedir eventos.** Está [registrado] un error de `lgpio` al solicitar eventos (`gpio_claim_alert`/`callback`). `lgpio` crea sus ficheros de notificación en el directorio de trabajo (variable `LG_WD`). Arranca el servidor desde `~/ros2_ws` o con `LG_WD` apuntando a un directorio escribible [deducido].
- **Sin TTY no hay TUI.** `tui` usa `curses`: ábrela por SSH con la terminal interactiva o con `docker exec -it`. Las sesiones SSH no interactivas y SCP no entran en el contenedor [registrado].
- **Copias a la Pi.** Tras copiar fuentes, haz `sync` y comprueba el md5. Una vez la Pi se reinició y dejó ficheros a 0 bytes [registrado].

## 6. Comprobar lo que hay instalado ahora

Ejecutar dentro del contenedor y guardar la salida, porque nada de esto está registrado:

```bash
python3 -c "import board, busio, lgpio, gpiod, evdev, yaml, adafruit_pca9685, adafruit_motor, adafruit_mpu6050, neopixel_spi; print('OK')"
python3 -m pip freeze | grep -iE "adafruit|blinka|lgpio|gpiod|evdev|paho"
dpkg-query -W 'python3-*' 'ros-jazzy-*' > ~/ros2_ws/paquetes_contenedor.txt
ls -l /dev/i2c-1 /dev/spidev0.0 /dev/gpiochip0 /dev/gpiomem /dev/input/event*
```

En el anfitrión:

```bash
docker image inspect ros2_jazzy --format '{{.Id}} {{.Created}} {{.Config.Image}}'
docker inspect ros2_jazzy_container --format '{{json .HostConfig.Devices}} {{json .HostConfig.Binds}} {{.HostConfig.Privileged}}'
```

Con la salida del segundo comando se puede sustituir el ejemplo de `docker run` de la sección 3 por la configuración real.
