# eltronico_common — servidor de dispositivos y TUI de Eltronico (ROS 2 Jazzy)

Adaptación ROS 2 de la TUI 2.8.1 (24/11/2026). `servos_tui.py` conserva las
clases de hardware y la interfaz curses; `servos_ros2.py` conecta servidor y
TUI por topics. Esta adaptación incorpora el microservo PCA4 y ya no es una
copia idéntica del script histórico: no sobrescribirla al actualizar aquel.

| Ejecutable | Nodo | Qué hace |
|---|---|---|
| `servidor` | `/eltronico_devices` | Hardware real (o `--simulate`): servos PCA0-3, microservo PCA4, LEDs, IMU, ultrasonidos. Publica estados y escucha órdenes. |
| `tui` | `/eltronico_tui` | Interfaz curses remota; manda órdenes al servidor por topics y heartbeat a 10 Hz. |

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run eltronico_common servidor --simulate      # o: ros2 launch eltronico_common servidor.launch.py simular:=true
ros2 run eltronico_common tui                      # en otra terminal, mismos --channels/--pins
```

Topics (std_msgs): estados `String` JSON a 20 Hz en `/robot/state`, `/servos/servoN/state`, `/leds/state`,
`/imu/state`, `/distance/state`; órdenes en `/robot/set` (String JSON), `/servos/servoN/set` (Float64 velocidad
normalizada -1..1), `/leds/set`, `/robot/armed/set` (Bool), `/robot/stop/set` y `/robot/heartbeat/set` (Empty).
Detalle en `actualizado_reunion/control_hardware/ROS2.md`.

Notas:
- Los servos son continuos: las órdenes son VELOCIDAD, no posición articular.
- Los neutros se leen del INI del usuario que ejecuta el servidor (`~/.config/eltronico/servos.ini`).
- Las bibliotecas de la Raspberry (Adafruit, lgpio, NeoPixel SPI, MPU6050) se instalan aparte; no son dependencias rosdep.
- Admite `--ros-args` para remapeos y nombres de nodo; las opciones hardware siguen siendo argumentos CLI.
- La pestaña MICROSERVO manda objetivos absolutos en grados por `/microservo/set`
  (Float64); `/microservo/stop/set` (Empty) desactiva la salida. Su estado se
  publica en `/microservo/state` y en `/robot/state`: es objetivo, no feedback.
- PCA4 permanece desactivado hasta recibir orden; pérdida de heartbeat durante
  más de 0,5 s, parada global o cierre desactivan su salida.
- La comunicación de estos ejecutables usa ROS 2; `--mqtt-host` se rechaza.
  El código MQTT del archivo histórico no se ejecuta desde estos puntos de entrada.
- No iniciar el servidor real junto a otra TUI/controlador que abra la misma PCA.
## Cero de las cuatro articulaciones desde la TUI

Arranca el servidor con PCA0–3 y abre la TUI en otra terminal. Pulsa **Z**
para entrar en **CERO**. Usa **1–4** para seleccionar el motor, las flechas
izquierda y derecha para moverlo en toques cortos y **−/+** para ajustar
la orden de movimiento del 2 % al 100 %, dentro de `--limit` si el
servidor se arrancó con un valor inferior. Con las patas extendidas y quietas,
pulsa **G**. Pulsa **0** para volver al cero, un motor cada vez al 5 %.
**Espacio** cancela el movimiento. El retorno se cancela si se pierde la
conexión con la TUI.

Para calibrar la orientación, elige el motor y pulsa **O**. Dale toques con
la misma flecha hasta que aparezca **A/B listo** y espera a que se pare. Pulsa **A** si el movimiento real fue
hacia delante o **B** si fue hacia atrás. Después, la flecha derecha significa
adelante y la izquierda atrás. La orientación se guarda en el INI.
En **CERO**, con la orientación calibrada, ambos sentidos reciben la misma
consigna de RPM en valor absoluto y el servidor corrige el PWM según el
feedback. La pestaña muestra RPM medidas y objetivo durante el ajuste.

Después de guardar con **G**, el ángulo de la TUI se mide desde esa postura.
Se aplica la relación 3:1 entre eje y articulación y el signo de la orientación,
si está calibrada. Los temas ROS conservan `angle_deg` como ángulo bruto del
eje y añaden `angle_relative_deg` como ángulo articular relativo al cero.

El cero de **G** se conserva en `servos.ini`. Tras arrancar el servidor,
la TUI muestra el desplazamiento provisional cuando recibe cuatro lecturas
fiables con las patas quietas. Si algún ángulo no concuerda con la postura
física, usa **1–4** para seleccionar la pata y **[ / ]** para cambiar su
sector de 120°. Pulsa **R** cuando los cuatro ángulos correspondan con la
postura real. Así habilitas el retorno con **0** sin volver a tomar el cero.

Cerrar la TUI o perder el Wi‑Fi detiene el movimiento en curso. El servidor
conserva la referencia mientras siga recibiendo el feedback de los encoders.

## Cero de las cuatro articulaciones con el mando IR

Arranca el servidor con `--ir-zero` y los cuatro canales PCA0–3. Añade
`--distance-backend gpio` si usas el ultrasonidos. En otra terminal, ejecuta
`ros2 run eltronico_ir logger_ir` para leer el mando sin ejecutar el perfil
de acciones provisional. La TUI es opcional, pero muestra avisos del servidor.

| Botón | Función |
|---|---|
| CH | Entrar o salir del modo de calibración |
| 1–4 | Seleccionar una articulación, de PCA0 a PCA3 |
| << o >> | Un toque mueve brevemente la articulación seleccionada. Mantén pulsado para continuar. Muévela lo suficiente para que el servidor aprenda qué sentido de mando aumenta el ángulo leído |
| EQ | Guardar la referencia de las cuatro articulaciones en reposo y salir de calibración |
| Mantener 0 | Volver al cero en el orden de los canales, uno cada vez |
| 5 o PLAY/PAUSE | Parar |

Para calibrar, levanta el robot y coloca las piernas extendidas sin forzar
los topes. Suelta el botón de movimiento, espera a que se paren y pulsa EQ.
Si el servo 3 muestra RPM sin confirmar, corrige el feedback antes de usar
el retorno. El mando IR detiene el movimiento al perder las repeticiones.

Este cero es una referencia de **posición**, separada de los neutros PWM.
Se guarda también al pulsar **EQ**. Tras un reinicio, usa **R** en la pestaña
**CERO** para recuperar la referencia guardada.

## Ajuste automático del neutro al arrancar

Con el robot levantado y las patas libres, arranca el servidor con
`--auto-neutral`. El ajuste usa el INI como punto de partida y termina
antes de habilitar los mandos. Comprueba un canal cada vez, en pasos de
5 µs hasta ±25 µs, y guarda únicamente los cambios que confirmen el
reposo en dos ventanas de medida. Ctrl+C cancela la búsqueda.

Si un canal carece de neutro inicial, tiene feedback irregular o no
alcanza el reposo dentro del margen, conserva el pulso anterior. El
servidor indica el resultado de cada canal al arrancar.

```bash
ros2 run eltronico_common servidor --auto-neutral --ir-zero --distance-backend gpio
```

## Probar las consignas de WALK en Gazebo desde la TUI

Abre dos terminales en el PC que ejecuta Gazebo. En ambas, entra en
`Mecatronica/control/eltronico_ws` y ejecuta `source install/setup.bash`.
Si el workspace aún no está compilado, ejecuta primero
`source /opt/ros/jazzy/setup.bash` y
`colcon build --packages-select eltronico eltronico_common`.
Usa el mismo dominio local dedicado en ambas terminales:

```bash
ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 launch eltronico eltronico_launch.py
```

```bash
ROS_DOMAIN_ID=92 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 run eltronico_common tui --walk-preview
```

**C** configura `/eltronico`, **A** lo activa, **W** selecciona `WALK`
y **I** vuelve a `IDLE`. **F** congela la última consigna visible, en grados,
para comparar posturas. Gazebo sigue ejecutándose mientras la lectura está
congelada. **D** desactiva el nodo.

## WALK en el robot real sobre soporte

Detén el nodo `posicion` y el servidor anterior. En la Pi, dentro de
`ros2_ws`, arranca el servidor con el YAML de recorridos del robot:

```bash
ros2 run eltronico_common servidor --distance-backend gpio --walk-real-config src/eltronico_common/config/posicion.yaml
```

En otra terminal ejecuta `ros2 run eltronico_common tui --walk-real`.
Recupera el cero con **Z → R**, vuelve a la postura extendida y espera a
que se paren las patas. **V** abre el panel, **W** inicia y **Espacio** para.
El ciclo recto se exporta de ControlCore y se ejecuta en seis segundos.
Las amplitudes se ajustan a los límites del YAML. Se mueve un motor por
vez y se para si se pierde feedback o la conexión con este panel.

Para regenerar el ciclo desde `control/eltronico_ws`:

```bash
c++ -std=c++17 -I src/eltronico/include src/eltronico/tools/export_walk.cpp -o /tmp/eltronico-export-walk
/tmp/eltronico-export-walk > src/eltronico_common/eltronico_common/data/walk_cycle.json
```

## Pestañas GRABAR y REPETIR (16/12/2026, con `tui --walk-real`)

- GRABAR: 1–4 un motor, 5 = motores 1+2, 6 = motores 3+4 (mismo sentido articular, lazo abierto),
  flechas izq./der. mover, −/+ velocidad, INTRO confirmar checkpoint (postura de las 4 articulaciones
  respecto al cero), RETROCESO borrar el último, S guardar, N lista nueva. Requiere cero ACTIVO.
- Guardado en `~/.config/eltronico/movimientos/mov_AAAAMMDD_HHMMSS.json` (junto a servos.ini).
- REPETIR: lista actual o guardados; W/INTRO repite (modo `replay` de WalkCycle: hasta el checkpoint 1 por
  el camino corto, después el sentido grabado; 5°, tolerancia 2,5°, mando máx. 0,40), ESPACIO para.
- Código: `movimientos.py`, `leg_zero.jog_group`, `walk_cycle.replay_waypoints`, op ROS `mov`.

## LIFECYCLE y tolerancia a fallos (16/12/2026)

- LIFECYCLE: 1 walk, 2 paired, 3 retract, 4 extend, 5 climb, 6 stair, 7 climb_n (aproximación, retráctil, N, subida). Quitados de la lista: lift, lift_clean,
  lift_clean_knee_rev, imitation, imitation2 (siguen en MODES para gemelo y pruebas).
- `stair` = movimiento grabado mov_20261216_174356 (`data/subida_escalon.json`, absoluto respecto al cero).
  `climb` = APPROACH_STEP (2 ciclos andando) + STAIR. Ya no retrae la retráctil ni espera N.
- Fallo en un movimiento (sin avance, oscila, gira al revés, feedback no fiable): parada, línea JSON en
  `~/.config/eltronico/fallos.jsonl` (modo, fase, waypoint, objetivo, ángulos), NeoPixel rojo parpadeando,
  y reintento automático desde el mismo waypoint a los 2 s (máx. 3 en el mismo sitio). Sin TUI o sin cero no
  reintenta solo. C (LIFECYCLE o REPETIR) continúa a mano desde el fallo; Espacio cancela el reintento.

## Pestaña IR y avance del modo 7

Arranca el servidor con `--walk-real-config` y la TUI con `--walk-real`.
El receptor debe publicar en `/ir/evento` dentro del mismo dominio ROS 2.
Si hace falta arrancar el lector en la Pi, `ros2 run eltronico_ir logger_ir`
publica las pulsaciones del receptor sin ejecutar las acciones del YAML.

- En la pestaña **IR**, pulsa **I** para activar el modo. Necesitas el cero
  activo y feedback fiable, igual que al arrancar desde LIFECYCLE.
- Pulsa **0 en el mando**. Después confirma con **PLAY/PAUSE** del mando
  o **Intro** en la pestaña. La lista muestra los últimos botones y su resultado.
- **PLAY/PAUSE** durante la marcha y **Espacio/Esc** paran y borran la
  autorización del 0. Al salir de la pestaña o perder conexión, IR se desactiva.
- **N** pasa de ADVANCE a la subida grabada. **C** continúa tras un fallo.

En el modo 7, ADVANCE usa `data/walk_advance.json`, con empuje bilateral
de +9° a −18° en cadera y recuperación con hasta 36° de flexión de rodilla.
El ciclo dura 10 s con la escala actual de LIFECYCLE. El modo 2 conserva
su ciclo emparejado original.

## Modo examen y arranque automático (19/12/2026, NO activado)

`ros2 launch eltronico_common examen.launch.py` lanza: servidor (`--distance-backend gpio`, walk-real-config),
nodo del mando IR (`eltronico_ir`), lector `examen` (sin TUI: latidos, activa el IR, recupera el cero
guardado, log en `~/.config/eltronico/examen.log`) y `launch/bridges.launch.py` (vacío: añadir ahí los
bridges en la lista `BRIDGES`; `bridges:=false` lo salta).

Mando (botón + PLAY; PLAY en marcha para): 0 subir (LIFECYCLE 7), 1 esquivar (ANDAR 8), 2 andar (ANDAR 4).

Arranque al encender (en el HOST de la Pi, fuera del contenedor):
    sudo cp ~/ros2_docker/ros2_ws/install/eltronico_common/share/eltronico_common/arranque/eltronico-examen.service /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl start eltronico-examen      # probar ahora (stop para pararlo); registro: journalctl -u eltronico-examen -f
    sudo systemctl enable eltronico-examen     # SOLO cuando se decida activarlo al encender
