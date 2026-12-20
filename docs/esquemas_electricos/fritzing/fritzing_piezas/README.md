# Piezas personalizadas para Fritzing

Importa cada archivo `.fzpz` con **File → Open** en Fritzing. Se incluyen tres piezas propias con vistas de protoboard, esquema y PCB:

* `NeoPixel_Ring_12.fzpz`: anillo direccionable de 12 LED, cuatro pads: 5V, GND, DIN y DOUT.
* `PCA9685_16CH.fzpz`: placa genérica PCA9685, con pines de control I²C/alimentación y grupos de 16 salidas PWM (señal, V+, GND).
* `Servo_feedback_generico.fzpz`: servo de 4 hilos, GND, alimentación, PWM y `FB` (salida analógica de posición).

Son símbolos y huellas genéricos para documentación del circuito y comprueba el pinout y tensión de tu placa/servo concretos antes de cablear. El PCA9685 no mide por sí solo el feedback de posición: lleva `FB` del servo a una entrada analógica del microcontrolador. Alimenta los servos desde una fuente adecuada y une sus tierras con la del controlador.

La pieza del PCA9685 usa grupos de pines representativos para evitar una placa enorme en esquema/PCB y la salida física del módulo tiene 16 grupos idénticos. Las ubicaciones de pads son esquemáticas, no un footprint mecánico de fabricante.
