# historico/ — código anterior

Código copiado tal cual, sin limpiar. Se conserva como registro, aunque no forma parte de `sim_ws`, `sim_pie_ws` ni `real_ws`.

| Carpeta | Qué es | Por qué se abandonó |
|---|---|---|
| `pybullet/principal/` | Primer simulador en PyBullet (oct.–nov. 2026): URDF, escaleras del laboratorio (`escaleras.csv`), teleoperación y ensayo de subida (`ensayar_subida_v4.py`, `control_viabilidad.py`). | Usa límites de patas antiguos y restrictivos (`limites_patas.py`: caderas ±3°, rodillas −38…0°). No llegó a subir el escalón: al levantar las patas el centro de masa salía del polígono de apoyo. |
| `pybullet/control_work/` | Ramas de control en PyBullet: `oct-4nov/linear` (aproximación y retracción de la palanca con sliders), `9nov`, `10nov` y `18nov` (URDF regenerado desde el CAD de patas r2). | Se migró a ROS 2 + Gazebo (`sim_ws`). |
| `pybullet/sim_arrastre/` | PyBullet del 17/12/2026: marcha arrastrando con la retráctil recogida, modo rueda y rumbo con IMU. Ver su `LEEME.md`. | Sirvió para diseñar la pestaña ANDAR del robot real y la simulación de `sim_ws`, donde ahora vive esa lógica. |
| `tui_sin_ros/` | TUI 2.8.1 de hardware en Python + curses, con telemetría MQTT opcional, que se ejecutaba directamente en la Raspberry. | Sustituida por `eltronico_common` (servidor + TUI por topics ROS 2). |
| `ros2_inicial_pi/` | Primeros paquetes ROS 2 que había en la Pi: `eltronico_devices`, `robot_common` y una versión de `gpio_topics`. | Reemplazados por `eltronico_common` y por el `gpio_topics` revisado de `real_ws`. |
| `ros2_controlador_cpp_9dic/` | Controlador C++ lifecycle en Gazebo a fecha 9/12/2026 (`eltronico`, `eltronico_climb`). | Versión anterior a la de `sim_ws` (16/12) y a la de `sim_pie_ws` (18/12). |
| `ir_prototipos/` | Pruebas iniciales del receptor IR: sketches Arduino (`buscar_pin_ir`, `test_pin_ir`, `mapear_mando`, `ir_receptor`), lector en Python (`ir_receptor_python`) y `mapeo_mando.txt`. | El receptor se pasó a la Raspberry con `gpio-ir` + evdev (`eltronico_ir`). El mapeo de 21 botones NEC se mantiene. |

La reorganización del 20/12 está en [`simulacion_20dic/README.md`](simulacion_20dic/README.md). La simulación activa se reúne en `../sim_ws`.
