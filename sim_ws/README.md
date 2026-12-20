# Simulación actual de Eltronico

Este workspace reúne el modelo `eltronico`, la simulación actual `eltronico_sim` y los gemelos `eltronico_twin` y `eltronico_gemelo`. Requiere ROS 2 Jazzy y Gazebo. `real_ws`, situado junto a este workspace, aporta `eltronico_common` para los gemelos.

Los comandos siguientes parten de la carpeta `entrega/`, que contiene `sim_ws/` y `real_ws/`. Si estás dentro de `sim_ws/`, ejecuta primero `cd ..`.

## Compilar la primera vez o después de cambiar código

Con ROS 2 Jazzy y las dependencias del proyecto instaladas, ejecuta lo siguiente desde `entrega/`.

```bash
source /opt/ros/jazzy/setup.bash
(cd real_ws && colcon build --symlink-install)
source real_ws/install/setup.bash
(cd sim_ws && colcon build --symlink-install)
```

Compilar `real_ws` no arranca el servidor ni conecta con la Raspberry Pi.

## Preparar dos terminales

En ambas terminales, sitúate en `entrega/` y ejecuta este bloque.

```bash
source /opt/ros/jazzy/setup.bash
source real_ws/install/setup.bash
source sim_ws/install/setup.bash

export ROS_DOMAIN_ID=93
export GZ_PARTITION=eltronico_93
export ROS_LOG_DIR="$PWD/sim_ws/log/ros"
```

Cierra cualquier otro Gazebo que use el mismo dominio y partición antes de iniciar una prueba.

## Terminal 1 — lanzar Gazebo

Elige uno de estos lanzamientos. Reinicia Gazebo para cambiar de postura inicial.

### Caminar de pie

```bash
ros2 launch eltronico_sim simulacion.launch.py de_pie:=true robot_x:=0.01
```

Pulsa **2** en el panel. Inicia de pie, al principio del recorrido. La marcha WALK adaptada del controlador anterior es lenta. El ensayo registrado avanzó 2,5 cm en 33,8 segundos simulados sin caída.

Se usa x=0,01 porque el lanzamiento de pie interpreta x=0 como la posición por defecto frente al escalón, x=1,43 m.

### Caminar por arrastre o esquivar el tubo

```bash
ros2 launch eltronico_sim simulacion.launch.py de_pie:=false robot_x:=0.0 angulo_giro:=75.0 vueltas_rodeo:=60 lado:=izquierda rodillas_atras:='[2,3]'
```

Pulsa **3** para caminar por arrastre o **9** para esquivar. El robot aparece tumbado antes del tubo situado en x=0,6 m. La evasión por la izquierda puede tardar unos 9–11 minutos.

### Escalón original

```bash
ros2 launch eltronico_sim simulacion.launch.py de_pie:=true robot_x:=1.43
```

Pulsa **7**. Inicia de pie, con la retráctil extendida, aproximadamente a 8 cm del primer escalón. Ejecuta acercamiento, colocación y secuencia de subida.

**La subida completa sigue sin estar resuelta.** Este modo conserva el retorno histórico a 100°/s. El umbral del ultrasonido de 27,5 cm corresponde a este mundo, donde ve el segundo escalón.

### Levantamiento y aproximación experimental

```bash
ros2 launch eltronico_sim simulacion.launch.py de_pie:=false robot_x:=1.40
```

Pulsa **5**. Inicia tumbado delante del escalón e intenta levantarse, caminar y colocarse sobre el borde. Termina en `LISTO` sin iniciar subida.

**Todavía puede bloquearse la retráctil o caer durante la transición.** Esta maniobra continúa pendiente de resolver. El parámetro histórico `solo_aproximacion` ya no decide la separación entre los modos 5 y 7.

## Terminal 2 — abrir el panel

Después de cargar el entorno anterior, ejecuta lo siguiente.

```bash
ros2 run eltronico_sim panel_andar
```

Espera a que aparezca el estado y pulsa la tecla del modo elegido.

| Tecla | Acción |
|---|---|
| 1 | TELEOP |
| 2 | WALK de pie, fuera de TELEOP |
| 3 | Marcha por arrastre |
| 5 | Levantamiento y aproximación experimental, sin subida |
| 7 | Escalón original |
| 9 | Evasión del tubo |
| Espacio o P | Detener las consignas |

Dentro de TELEOP, las flechas o 2/8/4/6 indican adelante/atrás/izquierda/derecha. El 5 no sirve para parar.

Para cambiar de prueba, detén el modo, cierra Gazebo con `Ctrl+C` y vuelve a lanzarlo con la postura deseada. Detener consignas no recupera necesariamente el equilibrio de un robot que ya está cayendo.

## Tests y alcance de la comprobación

Desde `entrega/`, con el entorno ROS cargado, ejecuta lo siguiente.

```bash
(cd sim_ws/src/eltronico_sim && PYTHONPATH=.:$PYTHONPATH python3 -m pytest -q test)
```

Tras reorganizar la entrega pasaron 56 tests y se compiló `eltronico_sim` usando el modelo base ya instalado en el equipo. La compilación completa de ambos workspaces y la ejecución de Gazebo desde esta estructura de entrega todavía no se han repetido.

La versión de desarrollo fuera de `entrega/` conserva sus workspaces originales. Esta guía corresponde a la copia distribuida en `entrega/sim_ws`.

Los fuentes de los modos están en `src/eltronico_sim/eltronico_sim/nodo_modos.py`, el panel en `panel_andar.py`, WALK en `marcha_pie.py` y el escalón en `escalon.py`. Los lanzamientos están en `src/eltronico_sim/launch/`. Las variantes anteriores están en `../historico/simulacion_20dic/`.
