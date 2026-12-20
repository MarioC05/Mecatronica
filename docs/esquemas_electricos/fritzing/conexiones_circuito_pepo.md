> **Documento histórico del Fritzing, no pinout actual.** Su tabla PWM y varios GPIO difieren del software de `real_ws`. Consultar `../REVISION_CONEXIONES.md` y los esquemas actuales del manual de mantenimiento. Se conserva este texto porque describe el archivo `.fzz` original.

# Conexiones del circuito Pepo

Este documento describe las conexiones guardadas en `circuito_pepo_conexiones.fzz`.

**Convención de cables:** rojo = alimentación positiva; negro = masa; amarillo = SDA; blanco = SCL y feedback de los cuatro servos; azul = otras señales de control/datos.

**R1 y R2 son resistencias independientes en Fritzing, no una fuente de alimentación:** solo adaptan la señal ECHO del HC-SR04 de 5 V a unos 3,3 V para el GPIO25 de la Raspberry Pi.

**Símbolo de los módulos XL4015:** sus bornes genéricos Pin 1/2 se usan como entrada +/− y Pin 3/4 como salida +/−. Estos números no son los pines del circuito integrado XL4015.

## Tensiones de alimentación del circuito

| Tensión | Elementos conectados | Motivo |
|---|---|---|
| 3,3 V de la Raspberry Pi, pin físico 1 | IMU GY-521 (VCC) y lógica del PCA9685 (VCC) | Comparten el bus I²C de 3,3 V; no hace falta un conversor adicional para estos módulos. |
| 5 V del XL4015 | Raspberry Pi, HC-SR04, NeoPixel y servo pequeño | El HC-SR04 dibujado es el modelo de 5 V; los demás elementos usan esta rama de alimentación. |
| 6 V del XL4015 | Cuatro servos Feedback 360 | Alimentación de los motores, separada de la lógica. |

El NeoPixel recibe la señal de datos **directamente desde GPIO10**, sin adaptador de nivel. Las resistencias **R1 y R2 adaptan solo ECHO** del HC-SR04 al GPIO de 3,3 V. El esquema ya alimenta a 3,3 V los módulos previstos para esa tensión. Mantén el HC-SR04 a 5 V salvo que sustituyas físicamente el sensor por una versión especificada para 3,3 V.

Fuentes: [MPU-6050](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet.pdf), [PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf), [HC-SR04](https://elecfreaks.com/download/EF03085-HC-SR04_Ultrasonic_Module_User_Guide.pdf).

## Alimentación principal

| Origen | Destino |
|---|---|
| Batería LiPo 2S, BAT+ | Interruptor S1, COM |
| Batería LiPo 2S, BAT− | Regulador de 6 V, entrada − |
| Batería LiPo 2S, BAT− | Regulador de 5 V, entrada − |
| Batería LiPo 2S, BAT− | Barra GND común |
| Interruptor S1, L1 | Regulador de 6 V, entrada + |
| Interruptor S1, L1 | Regulador de 5 V, entrada + |

## Barras comunes de alimentación

El Fritzing contiene una placa de distribución con cuatro filas **separadas eléctricamente**. Cada fila tiene 14 contactos unidos internamente, como una línea de protoboard. Los cables de alimentación llegan a estas barras y salen desde ellas hacia cada elemento.

| Barra | Fuente | Destinos |
|---|---|---|
| 3V3 LÓGICA | Raspberry Pi, 3V3 (pin 1) | GY-521 VCC; PCA9685 VCC |
| 5V GENERAL | Regulador XL4015 de 5 V, salida + | Raspberry Pi 5 V; NeoPixel VDD; servo pequeño VCC; HC-SR04 VCC |
| 6V MOTORES | Regulador XL4015 de 6 V, salida + | Alimentación positiva de los cuatro servos Feedback 360 |
| GND COMÚN | Batería BAT− y salidas − de ambos XL4015 | Raspberry Pi, GY-521, PCA9685, NeoPixel, HC-SR04, cinco servos y R2 |

Las etiquetas y notas de voltaje aparecen junto a cada fila del dibujo. **Para el montaje físico**, usa una distribución de potencia capaz de soportar la corriente de los motores; la barra de 6 V del dibujo es una representación eléctrica, no una recomendación de pasar los cuatro servos por una protoboard sin soldadura.

## Raspberry Pi 4B

| Pin de la Raspberry Pi | Destino |
|---|---|
| 5 V, pin físico 2 | Barra 5V GENERAL |
| GND, pin físico 6 | Barra GND COMÚN |
| 3V3, pin físico 1 | Barra 3V3 LÓGICA |
| GPIO2 / SDA, pin físico 3 | PCA9685, SDA |
| GPIO2 / SDA, pin físico 3 | GY-521, SDA |
| GPIO3 / SCL, pin físico 5 | PCA9685, SCL |
| GPIO3 / SCL, pin físico 5 | GY-521, SCL |
| GPIO5, pin físico 29 | Cadera izquierda, Feedback |
| GPIO6, pin físico 31 | Rodilla izquierda, Feedback |
| GPIO13, pin físico 33 | Cadera derecha, Feedback |
| GPIO19, pin físico 35 | Rodilla derecha, Feedback |
| GPIO10, pin físico 19 | NeoPixel Ring, DIN/IN |
| GPIO24, pin físico 18 | HC-SR04, TRIG |
| GPIO25, pin físico 22 | Unión entre R1 (1 kΩ, Pin 1) y R2 (2 kΩ, Pin 0) |

## Bus I²C y PCA9685

El PCA9685 recibe 3,3 V para su lógica desde la barra 3V3, alimentada por la Raspberry Pi, y comparte la barra GND.

| Pin del PCA9685 | Destino |
|---|---|
| VCC | Barra 3V3 LÓGICA |
| GND | Barra GND COMÚN |
| SDA | Raspberry Pi, GPIO2 / SDA |
| SCL | Raspberry Pi, GPIO3 / SCL |
| PWM0 | Cadera izquierda, Signal |
| PWM1 | Rodilla izquierda, Signal |
| PWM2 | Cadera derecha, Signal |
| PWM3 | Rodilla derecha, Signal |
| PWM4 | Servo pequeño, Pulse |

## IMU GY-521 ITG/MPU (MPU6050)

El módulo GY-521 comparte el bus I²C de la Raspberry Pi con el PCA9685. Se alimenta desde la barra **3V3** de la Pi y usa la barra GND común. El módulo integra giroscopio y acelerómetro; **no hay un ADXL345 independiente** en el circuito.

| Pin del GY-521 | Conexión |
|---|---|
| VCC | Barra 3V3 LÓGICA, alimentada desde el pin físico 1 de la Pi |
| GND | Barra GND COMÚN |
| SCL | Raspberry Pi, GPIO3 / SCL, pin físico 5 |
| SDA | Raspberry Pi, GPIO2 / SDA, pin físico 3 |
| XDA | Sin conectar |
| XCL | Sin conectar |
| AD0 | Sin conectar |
| INT | Sin conectar; lectura por I²C |

El componente dibujado es el GY-521 de ocho pines de la biblioteca de Fritzing. Antes de conectar el módulo físico, verifica la serigrafía de sus pines.

## Servos

| Elemento | Alimentación positiva | Masa | Señal | Feedback |
|---|---|---|---|---|
| Cadera izquierda | Barra 6V MOTORES | Barra GND COMÚN | PCA9685, PWM0 | Raspberry Pi, GPIO5 |
| Rodilla izquierda | Barra 6V MOTORES | Barra GND COMÚN | PCA9685, PWM1 | Raspberry Pi, GPIO6 |
| Cadera derecha | Barra 6V MOTORES | Barra GND COMÚN | PCA9685, PWM2 | Raspberry Pi, GPIO13 |
| Rodilla derecha | Barra 6V MOTORES | Barra GND COMÚN | PCA9685, PWM3 | Raspberry Pi, GPIO19 |
| Servo pequeño | Barra 5V GENERAL | Barra GND COMÚN | PCA9685, PWM4 | — |

## NeoPixel Ring: datos directos desde la Raspberry Pi

**Ruta de control en Fritzing:** Raspberry Pi GPIO10 (pin físico 19, señal de 3,3 V) → NeoPixel DIN/IN. El anillo recibe **5 V en VDD** y **GND común** por separado. Se ha retirado el 74AHCT125 y todos sus cables.

| Origen | Destino |
|---|---|
| Raspberry Pi, GPIO10, pin físico 19 | NeoPixel Ring, DIN/IN |
| Barra 5V GENERAL | NeoPixel Ring, VDD |
| Barra GND COMÚN | NeoPixel Ring, GND |

**Límite de esta conexión directa:** con el anillo alimentado a 5 V, la señal de datos de 3,3 V de la Pi puede funcionar, pero no tiene el mismo margen que una señal adaptada a 5 V. Si observas fallos intermitentes, colores incorrectos o parpadeos, revisa esta conexión. [Guía de NeoPixel de Adafruit](https://learn.adafruit.com/adafruit-neopixel-uberguide/logic-level).

## Ultrasonidos HC-SR04 y divisor ECHO

| Origen | Destino |
|---|---|
| Barra 5V GENERAL | HC-SR04, VCC |
| Barra GND COMÚN | HC-SR04, GND |
| Raspberry Pi, GPIO24 | HC-SR04, TRIG |
| HC-SR04, ECHO | R1 de 1 kΩ, Pin 0 |
| R1 de 1 kΩ, Pin 1 | R2 de 2 kΩ, Pin 0: punto común |
| Punto común R1/R2 | Raspberry Pi, GPIO25 |
| R2 de 2 kΩ, Pin 1 | Barra GND COMÚN |

## Montaje físico del divisor ECHO

```text
HC-SR04 ECHO (5 V) ── R1 1 kΩ ──●── GPIO25 Raspberry Pi (≈3,3 V)
                                  │
                                R2 2 kΩ
                                  │
                                 GND
```

Conecta R1 entre ECHO y el punto común. Conecta R2 entre ese punto común y GND. Conecta GPIO25 al mismo punto común. El sensor se alimenta a 5 V y comparte GND con la Raspberry Pi. La reducción es 5 V × 2 kΩ / (1 kΩ + 2 kΩ) ≈ 3,33 V.
