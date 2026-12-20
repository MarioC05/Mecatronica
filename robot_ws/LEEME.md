# robot_ws — workspace ROS 2 del robot (copia de la Pi, 21/12/2026)

Copia de `~/ros2_docker/ros2_ws` de la Raspberry Pi (montado en el contenedor `ros2_jazzy_container`
como `/home/ros/ros2_ws`), sin `build/`, `install/`, `log/`, volcados `core`, registros ni copias `*_pre_*`.

- `src/`: paquetes tal como están en la Pi (`eltronico_common` = servidor, TUI, subida, pulsos, rueda, examen;
  `eltronico_ir` = mando IR; `eltronico`, `eltronico_devices`, `gpio_topics`, `robot_common`).
- `puente_telemetria.py` (tablet, :8766) y `puente_mando_wifi.py` (:8765): los lanza `examen.launch.py`.
- `neutros_barrido.py`, `grabar_estado.py`, `estado.py`, `diag_registrar_estado.py`: herramientas de prueba.
- `config_robot/servos.ini`: neutros (1703/1703/1720/1710), cero y orientaciones del robot
  (en la Pi: `/home/ros/.config/eltronico/servos.ini` dentro del contenedor).
- `config_robot/eltronico-examen.service`: servicio systemd del modo examen (en la Pi: `/etc/systemd/system/`).

Compilar (ROS 2 Jazzy):
    cd robot_ws && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
