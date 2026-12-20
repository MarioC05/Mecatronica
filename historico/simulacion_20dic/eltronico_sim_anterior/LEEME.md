# eltronico_sim — sólo simulación

Mundo Gazebo con escalón y tubo (11 × 25 cm), la marcha de la pestaña ANDAR
del robot real (`rueda.py`, copia de perro_in) adaptada a Gazebo, las marchas
de arrastre/esquivar y el panel `panel_andar`. Nada de esto se ejecuta en la Pi.

| Archivo | Qué es |
|---|---|
| `launch/escaleras_obstaculos.launch.py` | Mundo + robot + nodo de marcha |
| `eltronico_sim/nodo_andar.py` | `andar_sim`: rueda.py sobre Gazebo (+ retroceso y detección al acercarse) |
| `eltronico_sim/rueda.py` | Copia literal de perro_in, aunque no editar aquí, recopiar |
| `eltronico_sim/esquivar_arrastre.py`, `nodo_esquivar.py` | `esquivar`: marchas arrastre/rueda/pie/modo7 |
| `launch/simulacion.launch.py` | Simulación inicial: robot + tubo + escalón y modos cambiables con el mando/panel |
| `eltronico_sim/nodo_modos.py` | `modos_sim`: QUIETO, TELEOP, ANDAR, ESQUIVAR y SUBIDA por `/ir/evento` |
| `eltronico_sim/data/subida_escalon.json` | Copia de la grabación de subida de la Pi (perro_in) |
| `eltronico_sim/nodo_cubo.py` | `cubo_sim`: cubo de 250 mm en directo (caja del CAD con /joint_states)`verificar_cubo` re-verifica su registro |
| `eltronico_sim/cubo.py`, `geometry.py` | Copia literal de perro_in/eltronico_twin, aunque no editar aquí, recopiar |
| `eltronico_sim/panel_andar.py` | Panel de terminal (h ayuda, q salir) y con modos_sim, también mando |
| `config/esquivar*.yaml`, `worlds/` | Parámetros y mundo |
