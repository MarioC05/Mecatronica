# Subida en el gemelo y prueba de que cabe en un cubo de 250 mm (13/12/2026)

Cada carpeta es una ejecución del **gemelo cinemático**:
- Usa el código real del servidor: `LegZero` y `WalkCycle` de `eltronico_common`, ejecutados cada 20 ms.
- Los cuatro motores son simulados: 120 rpm a mando 1, retraso de 60 ms y el sentido medido en el robot (orden + hace bajar el encoder).
- El microservo tiene una rampa de 20°/s.
- Toma la orientación de `servos.ini` y el mapa de `posicion.yaml` del robot.
- Mueve el URDF con las mallas CAD.

| Carpeta | Qué es | Resultado |
|---|---|---|
| `subida_v06_picos/` | LIFECYCLE 6 a 0,6, con picos del encoder cerca de 0/360° | completa y limpia: APPROACH → RETRACT → ADVANCE → N → LIFT y cabe siempre |
| `plegado7_v04_picos/` | LIFECYCLE 7 a 0,4, con picos | recoge la retráctil y pliega y cabe siempre |
| `fallo_pca0/` | PCA0 gira igual con + y con − (como el robot el 13/12) | para a 2,3 s con «PCA0: gira al revés» y aun así cabe (248,7 mm) |

Cada carpeta contiene:
- `registro.jsonl`: una línea por postura, cada 50 ms. Lleva el tiempo, la fase, los ángulos articulares (convenio URDF, grados), los ángulos de motor, los mandos, el microservo y la caja en mm. La cabecera incluye el SHA-256 del URDF y de las 50 mallas.
- `verificacion_cubo.json`: recálculo **independiente** de todas las cajas a partir de las posturas.
- `peor/`: STL del robot y del cubo en la postura más grande, para abrir en FreeCAD.
- `vistas.png`: vistas lateral y frontal de 8 instantes.
- `resultado.json`: fases, inversiones de sentido, asimetría, mando máximo y error de seguimiento.

Tamaño máximo en todas: **234,6 × 249,0 × 243,8 mm**. El ancho (Y = 249 mm, margen de 1 mm) es el del robot en reposo y no cambia con el movimiento.

## Reproducir y verificar

```bash
cd ~/Desktop/Mecatronica/control/eltronico_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select eltronico_common eltronico_twin && source install/setup.bash
ros2 run eltronico_twin simular_subida --modo climb --velocidad 0.6 --picos --semilla 4 --salida /tmp/subida
ros2 run eltronico_twin verificar_cubo /tmp/subida/registro.jsonl --stl-peor /tmp/subida/peor
```

`verificar_cubo`:
- recalcula cada caja desde los ángulos con el URDF
- comprueba que coincide con la escrita (`reproduce_registro`) y que el modelo no ha cambiado (`modelo_igual`, por SHA-256)
- comprueba que X, Y y Z ≤ 250 mm (`cabe_siempre`).

Sale con código 0 solo si se cumplen las tres. Si alguien edita una caja del registro, `reproduce_registro` pasa a `false`.

## Límites

**Qué no incluye el gemelo:**
- La base está fija: no hay suelo, escalón, peso, par ni contactos.
- No demuestra que el robot suba físicamente.
- No incluye la holgura del montaje real.

**Qué cubre el criterio del cubo:**
- Es la caja alineada con la base de la geometría visual del CAD. Es conservador frente a un cubo girado.
- Solo las posturas registradas, cada 50 ms: entre muestras el movimiento es continuo y lento (menos de 7° de articulación por muestra a mando 0,6).
