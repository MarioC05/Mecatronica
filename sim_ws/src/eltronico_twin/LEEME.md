# Gemelo digital de Eltronico

El gemelo usa el URDF y las mallas del CAD actual. Lee `/robot/state` y publica sus propios temas bajo `/digital_twin`. La TUI y el servidor de motores se ejecutan por separado.

## Compilación

Desde `control/eltronico_ws` en el PC o desde `~/ros2_ws` en la Pi, compila el paquete. El gemelo requiere ROS 2 Jazzy y NumPy. RViz se puede ejecutar en un PC con entorno gráfico.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select eltronico_twin
source install/setup.bash
```

Para llevarlo a la Pi, copia `src/eltronico_twin` al directorio `src/` de su `ros2_ws`. Conserva también allí el paquete `eltronico` con su URDF y mallas. En los comandos de este documento, el URDF se busca en el workspace. Para usar otro, indica `--urdf` en el gemelo y `urdf:=...` en el visualizador.

## Exportación 3D con cuatro ángulos

```bash
ros2 run eltronico_twin gemelo --motor-angles 0 0 30 -30 --front-servo 90 --output /tmp/postura-eltronico
```

Los valores son desplazamientos en grados de los ejes de motor en orden PCA0–3. Para las patas se aplica la relación 3:1 del URDF. El ángulo opcional de PCA4 es una consigna del microservo.

## Telemetría en vivo y RViz

1. Coloca el robot en una postura conocida. El archivo [config/referencia.json](config/referencia.json) supone la postura cero del CAD. Verifica qué lado corresponde a cada canal y el signo de cada articulación antes de usarlo para mediciones. Pasa una copia calibrada con `--calibracion <archivo.json>`. Si la postura inicial es distinta del cero CAD, indica sus ángulos en `referencia_deg`.
2. Con el servidor de hardware ya en marcha y el robot desarmado en esa postura, ejecuta:

   ```bash
   ros2 run eltronico_twin gemelo --live --seconds 0 --output /tmp/sesion-eltronico
   ```

3. En otra terminal con el workspace cargado, abre RViz:

   ```bash
   ros2 launch eltronico_twin ver_gemelo.launch.py
   ```

   La caja azul marca la postura actual y la naranja cubre las posturas observadas. Si ejecutas RViz en otro equipo, ese equipo necesita el URDF y las mallas y debe compartir dominio y descubrimiento ROS con el gemelo.
4. Cierra la captura con Ctrl+C para guardar los archivos. Con `--seconds 15` la captura termina tras 15 segundos.

Si faltan datos fiables de algún canal antes de iniciar, el gemelo espera. Si, una vez referenciado, se interrumpe el seguimiento, detiene la actualización de la postura y pide empezar de nuevo desde una referencia conocida. Los encoders entregan el ángulo del eje módulo 360°. La transmisión 3:1 hace que una lectura aislada sea insuficiente para reconstruir la posición de la articulación después de perder la cuenta de vueltas. El apoyo de PCA4 se estima con su último ángulo ordenado y su calibración de extremos. Antes de recibir una orden se dibuja extendido.

## Archivos y temas

- `robot.stl` contiene las mallas en la última postura calculada.
- `envolvente.stl` contiene la caja alineada a los ejes de la base para esa postura.
- `envolvente_observada.stl` contiene la unión de las cajas evaluadas durante la captura, a hasta 10 Hz. Describe los puntos observados. Entre muestras puede haber posiciones adicionales.
- `estado.json` incluye el diagnóstico, ángulos, dimensiones y número de posturas. Los STL usan milímetros y el JSON usa metros. La base queda fija durante el cálculo.
- `/digital_twin/joint_states`, `/digital_twin/markers` y `/digital_twin/envelope` permiten seguir la sesión sin esperar a la exportación.

El cálculo usa la geometría visual del CAD. Para validar una holgura física, comprueba los ceros, sentidos y recorrido del montaje.

## Gemelo de la subida y verificación del cubo de 250 mm

- `ros2 run eltronico_twin simular_subida --modo climb --salida DIR [--velocidad 0.6] [--picos] [--fallo-pca0]`
  - Ejecuta el controlador real de LIFECYCLE (`eltronico_common`) contra motores simulados y escribe `DIR/registro.jsonl`, `resultado.json` y `vistas.png`.
  - Modos: `climb` (6), `lift_clean` (7), `lift` (5), `paired`, `walk`.
  - En `climb`, pulsa N tras `--ciclos-avance` ciclos.
- `ros2 run eltronico_twin verificar_cubo DIR/registro.jsonl [--stl-peor OUT]`
  - Recalcula las cajas desde las posturas, comprueba las huellas SHA-256 del URDF y de las mallas, y exige ≤ 250 mm en X, Y y Z.
  - Con `--stl-peor`, exporta la peor postura con el cubo.
- `cubo.Registro` sirve para cualquier otra fuente de posturas, por ejemplo una captura en vivo: `postura(t, pose_deg, **extra)` y `cerrar()`.

El gemelo dibuja la pata real izquierda (PCA1/PCA3) en `*_right` del URDF, porque en el URDF `*_left` está en −Y.

## Cubo de 250 mm en RViz, en tiempo real

RViz muestra:
- el robot
- la caja actual en azul
- todo lo recorrido en naranja
- el **cubo de 250 mm** centrado sobre el robot, **verde si cabe y rojo si no**
- encima, el texto con las medidas actuales, el máximo recorrido y el margen.

Ejecuta todo desde `control/eltronico_ws`, con el entorno cargado:

```bash
cd ~/Desktop/Mecatronica/control/eltronico_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=67 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 launch eltronico_twin ver_gemelo.launch.py           # terminal 1: RViz
```

- **Robot real** (servidor en marcha en la Pi), en la terminal 2:
  ```bash
  ros2 run eltronico_twin gemelo --live --seconds 0 --output ~/capturas/cubo_$(date +%H%M) --registro ~/capturas/registro_$(date +%H%M).jsonl
  ```
  Si `/robot/state` trae `angle_relative_deg`, es decir, con el cero activo en la pestaña CERO, usa esos ángulos del servidor y no pierde la referencia con los picos del encoder. Si no los trae, sigue los encoders desde la postura de `referencia.json`.
- **Sin robot**: el gemelo de la subida a tiempo real (`--ritmo 2` va al doble):
  ```bash
  ros2 run eltronico_twin simular_subida --modo climb --velocidad 0.4 --salida /tmp/subida_rviz --rviz
  ```

Los dos dejan un registro que se verifica después con `ros2 run eltronico_twin verificar_cubo <registro.jsonl>`.
