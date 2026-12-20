/*
 * Receptor de mando infrarrojo para ESP32 DevKit
 *
 * Librería necesaria: "IRremote" de shirriff / ArminJo (versión 4.x)
 *   Arduino IDE -> Herramientas -> Administrar bibliotecas -> buscar "IRremote" -> Instalar
 *
 * Conexión del sensor IR (VS1838B / KY-022 / TSOP38238):
 *   VCC (o +)  -> 3V3 del ESP32
 *   GND (o -)  -> GND
 *   OUT (o S)  -> IO35  (puedes cambiarlo en IR_RECEIVE_PIN)
 *
 * Abre el Monitor Serie a 115200 baudios y pulsa botones del mando:
 * verás el protocolo, la dirección y el código de cada botón.
 */

#include <Arduino.h>
#include <IRremote.hpp>

const uint8_t IR_RECEIVE_PIN = 35;  // IO35 (solo entrada, válido para el sensor IR)

void setup() {
  Serial.begin(115200);
  delay(500);

  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);

  Serial.println();
  Serial.println("=== Receptor IR listo ===");
  Serial.print("Leyendo en GPIO ");
  Serial.println(IR_RECEIVE_PIN);
  Serial.println("Pulsa botones del mando...");
}

void loop() {
  if (IrReceiver.decode()) {
    IRData &d = IrReceiver.decodedIRData;
    bool esRepeticion = d.flags & IRDATA_FLAGS_IS_REPEAT;

    if (d.protocol == UNKNOWN) {
      Serial.print("Señal desconocida (ruido o protocolo no soportado), pulsos: ");
      Serial.println(IrReceiver.irparams.rawlen);
      if (IrReceiver.irparams.rawlen > 10) {
        // Señal larga: probablemente es el mando, mostramos los tiempos en bruto
        IrReceiver.printIRResultRawFormatted(&Serial, true);
      }
    } else {
      Serial.print("Protocolo: ");
      Serial.print(getProtocolString(d.protocol));
      Serial.print("  Direccion: 0x");
      Serial.print(d.address, HEX);
      Serial.print("  Comando: 0x");
      Serial.print(d.command, HEX);
      Serial.print("  Raw: 0x");
      Serial.print((uint32_t)d.decodedRawData, HEX);
      if (esRepeticion) Serial.print("  (mantenido)");
      Serial.println();

      // Ignora las repeticiones al mantener pulsado (quita esto si quieres que repita)
      if (!esRepeticion) {
        procesarBoton(d.command);
      }
    }

    IrReceiver.resume();  // listo para recibir la siguiente señal
  }
}

/*
 * Aquí asignas una acción a cada botón.
 * Primero ejecuta el programa, apunta el "Comando" que sale para cada botón
 * y sustituye los valores de los case por los de tu mando.
 * (Los de abajo son los típicos del mando pequeño NEC de los kits Arduino.)
 */
void procesarBoton(uint16_t comando) {
  switch (comando) {
    case 0x18: Serial.println("-> ARRIBA");    break;
    case 0x52: Serial.println("-> ABAJO");     break;
    case 0x08: Serial.println("-> IZQUIERDA"); break;
    case 0x5A: Serial.println("-> DERECHA");   break;
    case 0x1C: Serial.println("-> OK");        break;
    default:   break;
  }
}
