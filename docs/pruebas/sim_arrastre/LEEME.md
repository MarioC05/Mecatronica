# Marcha arrastrando con la retráctil recogida (PyBullet, 17/12/2026)

Simulación con física (PyBullet, sin pantalla) del URDF vigente, solo colisiones primitivas.
Supuestos NO medidos: rozamiento pies 0,6, chasis 0,4, bolas locas 0,02 y par 0,8 N·m y 4 rad/s por
articulación y masa del URDF (~1,25 kg) y ciclo de 3 s (en el robot, con TIME_SCALE, 6 s). Sin prueba física.

- Con la retráctil recogida cae de morro (~56°) y apoya el BORDE DE LA PLACA DELANTERA, no las bolas:
  en el URDF las bolas (z 193 mm, x 112 mm) solo tocan con el cuerpo casi horizontal.
- barrido.py (288 marchas): hacia delante máx. ~2,6-2,8 cm/ciclo y se ladea 30-40° y hacia atrás
  (patas a la vez, centro -20°, amplitud 40°, rodilla 40°) ~7,7 cm/ciclo recto. -> barrido.json
- giros.py: hacia atrás gira hasta 10,6°/ciclo (patas opuestas) con 44° de alabeo y hacia delante los
  giros no son consistentes. -> giros.json
- esquivar.py: caja de 30x30x15 cm a 55 cm y ultrasonido frontal (±15°), girar si <20 cm. Resultado: la
  toca (90 pasos de contacto), el sensor no la ve hasta tarde porque el robot va ladeado y en 60 ciclos
  no la pasa. -> esquivar.json

Ejecutar: `cd pruebas_12-12/sim_arrastre && python3 barrido.py` (o giros.py / esquivar.py).

## Modo rueda: caderas fijas y rodillas girando sin parar (17/12/2026, idea del usuario)

ruedas.py (ruedas.json, ruedas_giros.json), velocidad de rodilla hasta 4,2 rad/s (máx. real):
- Caderas 180° y rodillas en fase: en la simulación VUELCA siempre (alabeo 180°). Desfasadas media
  vuelta: estable pero ~1 cm/s.
- Mejor hacia atrás: caderas 240°, rodillas en fase a +2 rad/s -> 9,7 cm/s, recto, alabeo <1°.
- Mejor hacia delante: caderas 120°, rodillas desfasadas 180° a -2 rad/s -> 4,4 cm/s (alabeo 26°).
- Giro sobre sí mismo (rodillas opuestas): 13°/s (caderas 240°) y 18°/s (caderas 120°).
esquivar_ruedas.py: hacia delante el rumbo se desvía mucho (hasta ±60°). Con la caja en su trayectoria:
2 de 3 la pasan sin llegar a verla (se desvía antes) y 1 de 3 la toca y vuelca. No esquiva de forma fiable
sin control de rumbo (IMU y en la última grabación la IMU daba "SIN DATOS").

## Ir recto con la IMU (17/12/2026)

IMU simulada: giróscopo vertical a 20 Hz, sesgo 0,5°/s, ruido 0,3°/s, calibrado 1 s en reposo y rumbo integrado.
Rodillas sincronizadas por posición (w0·t + desfase) y NO dirigir cambiando la velocidad de cada rodilla
(se desfasan y el robot se balancea).
- Hacia delante (caderas 120°, rodillas desfasadas 180°, -2 rad/s): dirigir con las CADERAS (120°±δ,
  ~0,45°/s por grado). PI kp 2, ki 0,4, |δ|≤15°: desvío lateral 2,4-2,8 cm en ~70 cm (sin control 12 cm
  en 1,1 m) y velocidad 2,3 cm/s (sin control 3,7). rumbo_lazo.py / rumbo_lazo.json
- Hacia atrás (caderas 240°, rodillas en fase, +2 rad/s): dirigir con la FASE entre rodillas (~0,08°/s
  por grado). PI kp 4-8: desvío 12-38 cm en 30 s (sin control 1 m) y 3,9-4,7 cm/s.
El "error de rumbo" sale alto (14-19°) porque el cuerpo se balancea ±26° y la trayectoria sí es recta.
