"""
Receptor de mando infrarrojo para ESP32 con MicroPython (protocolo NEC).
No necesita librerías externas.

Conexión del sensor IR (VS1838B / KY-022 / TSOP38238):
  VCC (o +) -> 3V3
  GND (o -) -> GND
  OUT (o S) -> GPIO 15  (cámbialo en IR_PIN)

Guárdalo en el ESP32 como main.py y se ejecutará solo cada vez que arranque.
"""

from machine import Pin
import time

IR_PIN = 15
FIN_TRAMA_US = 15000  # si pasan 15 ms sin cambios, la trama ha terminado

flancos = []


def al_cambiar(pin):
    # Se llama en cada cambio de la señal: guardamos el instante en microsegundos
    flancos.append(time.ticks_us())


def cerca(valor, objetivo, margen=0.35):
    return abs(valor - objetivo) <= objetivo * margen


def decodificar_nec(t):
    """Devuelve (direccion, comando), 'REPETIR' o None si no es NEC válido."""
    d = [time.ticks_diff(t[i + 1], t[i]) for i in range(len(t) - 1)]
    if len(d) < 2 or not cerca(d[0], 9000):
        return None
    if cerca(d[1], 2250):            # botón mantenido
        return "REPETIR"
    if not cerca(d[1], 4500) or len(d) < 66:
        return None

    datos = 0
    for i in range(32):
        espacio = d[3 + 2 * i]
        if espacio > 1120:           # 1690 us = 1, 560 us = 0
            datos |= 1 << i          # NEC envía primero el bit menos significativo

    dir_lo = datos & 0xFF
    dir_hi = (datos >> 8) & 0xFF
    cmd = (datos >> 16) & 0xFF
    cmd_inv = (datos >> 24) & 0xFF
    if cmd ^ cmd_inv != 0xFF:
        return None                  # error de lectura
    direccion = dir_lo if dir_lo ^ dir_hi == 0xFF else (dir_hi << 8) | dir_lo
    return direccion, cmd


def procesar_boton(comando):
    """
    Ejecuta el programa, apunta el comando de cada botón y cámbialo aquí.
    (Estos son los del mando pequeño NEC de los kits Arduino.)
    """
    acciones = {
        0x18: "ARRIBA",
        0x52: "ABAJO",
        0x08: "IZQUIERDA",
        0x5A: "DERECHA",
        0x1C: "OK",
    }
    accion = acciones.get(comando)
    if accion:
        print("->", accion)
        # Aquí pondrías lo que haga el robot, p. ej. mover motores


sensor = Pin(IR_PIN, Pin.IN, Pin.PULL_UP)
sensor.irq(trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING, handler=al_cambiar)

print("=== Receptor IR listo en GPIO", IR_PIN, "===")
print("Pulsa botones del mando...")

while True:
    if flancos and time.ticks_diff(time.ticks_us(), flancos[-1]) > FIN_TRAMA_US:
        trama = flancos[:]
        flancos.clear()
        resultado = decodificar_nec(trama)

        if resultado == "REPETIR":
            print("(mantenido)")
        elif resultado:
            direccion, comando = resultado
            print("Direccion: 0x{:02X}  Comando: 0x{:02X}".format(direccion, comando))
            procesar_boton(comando)
        elif len(trama) > 4:
            print("Señal no reconocida ({} flancos), ¿mando no NEC?".format(len(trama)))
    time.sleep_ms(5)
