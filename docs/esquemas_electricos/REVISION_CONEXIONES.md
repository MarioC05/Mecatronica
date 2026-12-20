# Conexiones de la instalación con PCB — 20/12/2026

El usuario confirma el uso de la PCB y de sus salidas de señal adaptadas; no se usan divisores externos. Se actualiza la documentación, sin modificar hardware ni software.

Referencia del pinout de placa: redes de pads de `pcb_alimentacion/alimentacion_2s_2capas_revision_potencia.kicad_pcb`, cotejadas con las anotaciones del esquema KiCad.

| Puerto | Pines |
|---|---|
| J1 | 1 BAT+ (/VBAT_RAW), 2 GND |
| J2, J4–J7 | 1 +5 V (/OUT_1), 2 GND; comparten salida |
| J3 | 1 +6 V (/OUT_2), 2 GND |
| J8: HC-SR04 | 1 +5 V, 2 TRIG, 3 ECHO_5V, 4 GND |
| J9: Raspberry | 1 TRIG, 2 ECHO_GPIO adaptado por la placa, 3 GND |

En el diseño, R203/R204 pertenecen a la PCB; no se añaden resistencias al cableado externo. La PCB no es un cargador ni un balanceador de la LiPo.

Se conservan los canales del software: PCA0 cadera derecha/FB BCM27, PCA1 cadera izquierda/FB BCM17, PCA2 rodilla derecha/FB BCM5, PCA3 rodilla izquierda/FB BCM6 y PCA4 apoyo delantero. TRIG/ECHO siguen BCM13/14 por defecto; comprobar que los cables de J9 coinciden con la configuración del servidor. NeoPixel BCM10, IR BCM18 e I²C BCM2/3 permanecen.

Actualizados los diagramas de potencia, GPIO y HC-SR04 de `figuras/esquema_*.pdf` y sus fuentes vectoriales. La vista de la PCB es un render CAD y se identifica así; las fotos del interior y la fuente corresponden a montajes anteriores y no se usan como prueba del cableado actual. El Fritzing original se conserva como histórico.

El manual de mantenimiento elimina el catálogo de 110 imágenes y las guías largas de software de su contenido activo. La edición extensa queda en `manual_mantenimiento/historico/manual_extenso_19dic.zip`.
