# Modo 9 "Imitar demostración" (16/12/2026)

Fuente: bags/imitacion_20261216_135939 (76 s, jogs manuales en la pestaña CERO).
Limpieza: `ros2 run eltronico_twin imitar_bag <bag> --salida <eltronico_common>/eltronico_common/data/imitacion.json`
(se queda el punto final asentado de cada tramo de motor; descarta pulsaciones en contra,
excursiones/excesos corregidos, tramos sin movimiento y picos del encoder).

Pasos (ángulo de articulación respecto al cero, PCA): 1: 31->-15 | 3: 6->97 | 0: -25->-101 | 2: 41->119 |
1: -15->-181 | 0: -101->-245 | 2: 119->161 | 3: 97->164.

Gemelo (base fija, sin suelo ni par): completa en ~57 s, 0 inversiones, seguimiento <=0,8° (6,6° con picos).
NO cabe en el cubo durante el recorrido: máx. 334 mm en X (342 desde el cero). La demostración real
tampoco (341 mm, 347/763 muestras). Postura final sí: 235x249x153 mm.
Carpetas: imitacion9_desde_inicio_demo (con vistas.png), imitacion9_picos, imitacion9_desde_cero, imitacion9_v06.
Sin prueba física.

# Modo 10 "Imitar demostración 2" (16/12/2026, tecla 0)

Fuente: bags/imitacion_20261216_141643 (48 s). Cortada en t=45 s: se pulsó G (guardar cero) con las patas
plegadas; desde ahí el cero del robot es esa postura. El extractor corta ahora en G/R/0/[ ].
Pasos (desplazamientos desde la postura de arranque): 0: 0->-58 | 2: 0->99 | 1: 0->-56 | 3: 0->99 |
0: -58->-220 | 1: -56->-231. Modo RELATIVO (no depende del cero).
Gemelo: completa en ~53 s, 0 inversiones, seguimiento 0,8° (6,3° con picos). Fuera del cubo en el recorrido
(321 X / 311 Z); la demostración real también (330 mm, 244/450 muestras). Final 235x249x185 mm.
Carpetas: imitacion10_base (vistas.png), imitacion10_picos. Pi: backup ~/backup_eltronico_common_20261216_141954, 20 tests. Sin prueba física.
