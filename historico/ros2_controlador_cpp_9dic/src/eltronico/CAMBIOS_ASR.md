# Refactorización de Eltronico — ASR_2025

## Objetivo y alcance

Conservar la marcha funcional y la relación de transmisión 3:1 mientras se
ordena el código siguiendo las convenciones del ejemplo `fsm_bumpgo` de ASR.
Referencias: https://github.com/Docencia-fmrico/ASR_2025 y
https://intelligentroboticslab.gsyc.urjc.es/web_libro_arquitecturas_software_robots/.

## Arquitectura

| Componente | Responsabilidad |
| --- | --- |
| `Types.hpp` | Tipos, estados, datos de feedback y consignas en SI. |
| `ControlCore.hpp/.cpp` | FSM, generador de consignas y supervisión, sin ROS. |
| `Eltronico.hpp/.cpp` | Nodo Lifecycle, comunicaciones, parámetros, ciclo periódico y validez temporal. |
| `GazeboFeedback.hpp/.cpp` | Interpretación específica de Gazebo: contactos, orientación y geometría de escalones. |
| `GearTransmission.hpp` | Adaptación de las cinco consignas articulares a nueve ejes de simulación. |
| `eltronico_main.cpp` | Inicialización ROS, spin y shutdown. |

Las cabeceras están en `include/eltronico/`; la lógica extensa está en `.cpp`.
El núcleo se compila como biblioteca estática y no depende de ROS.
Los callbacks sensoriales almacenan información; `control_cycle()` coordina
la actualización de parámetros, validación de datos, cambio de comportamiento
 y publicación. Se conserva el executor monohilo.

## Cambios realizados

- Publisher de tipo `LifecyclePublisher`, activado y desactivado explícitamente;
  timer detenido antes de la última consigna y liberación de recursos en cleanup/error/shutdown.
- QoS de consignas fiable; sensores conservan SensorDataQoS. Verificar los endpoints reales.
- Lectura de parámetros dinámicos solo tras cambios aceptados. Se rechazan
  comportamientos no implementados y amplitudes/periodos no finitos. Los rangos
  se declaran mediante descriptores. Los tres parámetros de arranque son de solo lectura.
- Eliminada geometría sin uso del núcleo; aisladas las dependencias de Gazebo.
- Validación de recepción y sello de medida en JointState/Odometry (sello cero:
  se usa recepción); normalización de cuaterniones y detección de saltos de reloj.
- Un fallo de feedback durante la marcha queda retenido. El rearme explícito
  mediante IDLE reinicializa la trayectoria a partir del feedback actual.
  Las consignas no finitas se rechazan; si no existe postura finita conocida,
  el núcleo no genera una consigna válida.
- Vigilancia individual de las cuatro articulaciones de las patas en ventanas
  consecutivas de 6 s: si la excursión comandada supera 3 grados y la medida
  no llega a 1 grado, se declara fallo. No supervisa todos los tipos de bloqueo
  ni sustituye un monitor de actuación de bajo nivel.
- CLIMB exige proximidad válida en ADVANCE y ambos apoyos en RETRACT_FRONT,
  ADVANCE y LIFT_LEGS. Es una hipótesis conservadora pendiente de validar.
- `joint_speed_deg_s` configurable al arranque; 30 por defecto para no cambiar
  la simulación. El plegado conserva su velocidad de 4 grados/s o el límite
  configurado si este es menor. Limita la variación de consignas, no la velocidad física.
- Siete pruebas registradas en CMake y opción de linters de ament.
  `test_walk_symmetry` se renombra `test_turn_left_symmetry` porque realmente
  prueba ese comportamiento. Se actualiza el test de CLIMB para proporcionar
  proximidad antes de entrar en ADVANCE.

## Verificación realizada

Las seis pruebas originales (con el ajuste explícito de precondición de CLIMB)
y `test_safety` se compilaron con GCC, C++17, `-Wall -Wextra -Wpedantic -Werror`
y se ejecutaron correctamente. El nuevo test cubre NaN sin/con postura previa,
pérdida de orientación y rearme, interrupción del reloj, bloqueo de una rodilla,
pérdida de apoyos, proximidad ausente, comportamiento reservado y límite de 13 grados/s.

Comparación independiente del original con el núcleo nuevo: 27 000 vectores
idénticos de cinco consignas (135 000 valores), con feedback sintético de
seguimiento ideal. Se probaron WALK, TURN_LEFT y aproximación de CLIMB, tres
ángulos iniciales de palanca, dos periodos y variaciones de amplitud, periodo,
yaw, velocidad angular y proximidad. La igualdad no garantiza una trayectoria
física idéntica en Gazebo ni evita las nuevas paradas de protección.

Los launch se validaron sintácticamente con Python y los YAML y package.xml
se analizaron. No se dispone de ROS2 Jazzy ni Gazebo en el entorno de revisión;
por tanto no se ha compilado el nodo ROS completo, ejecutado colcon/linters
ni hecho una prueba dinámica del modelo. Las mallas, URDF, mundos y YAML de
controladores se mantienen intactos.

## Decisiones pendientes antes de hardware

- Confirmar si 13 grados/s se refiere al eje del motor o al eje de salida.
  La relación 3:1 multiplica las consignas del piñón; no es una restricción
  de velocidad medida. Si los 13 grados/s corresponden al motor, el límite
  nominal de salida sería 13/3 grados/s, sin considerar otros límites.
- El adaptador de hardware, la proximidad real, las referencias de frames,
  la parada de emergencia y el monitor de bajo nivel no están implementados.
  No usar este paquete de simulación como controlador físico sin integración.
- Mantener la interfaz `behavior` como parámetro durante la defensa. Un servicio
  o acción es una evolución posible, no parte de esta refactorización.
- No se cambia el timer de pared ni los spawners por eventos; conservar el
  procedimiento de arranque original. Tampoco se cambian topics, URDF, fricción,
  ganancia PD, generación de marcha, relación de transmisión ni se incorpora
  seguimiento lateral o un nuevo controlador de giro. TURN_LEFT sigue experimental.
- Se mantiene `imu_valid` como nombre de la interfaz anterior para compatibilidad
  con los tests e integración; en Gazebo significa orientación de odometría.
- Los linters están desactivados por defecto hasta revisar los avisos del legado.
  No se han certificado límites mecánicos, contactos o seguridad física.
