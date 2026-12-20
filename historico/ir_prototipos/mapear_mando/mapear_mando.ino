/*
 * MAPEO DEL MANDO IR para ESP32
 *
 * 1. La primera vez te pide pulsar cada botón del mando, uno a uno.
 * 2. Guarda el mapeado en la memoria del ESP32 (se conserva al apagarlo).
 * 3. Te imprime el código (#define) para pegarlo en el programa del robot.
 * 4. Después queda en "modo prueba": cada botón que pulses muestra su nombre.
 *
 * Órdenes por el Monitor Serie (escribe la letra y pulsa Enter):
 *   m = volver a mapear     l = listar el mapeado y el código
 *   b = borrar el mapeado guardado
 *   Durante el mapeo:  s = saltar este botón    a = volver al anterior
 *
 * Librería: IRremote (shirriff, z3t0, ArminJo) 4.x
 * Conexión: S -> IO35, centro -> 3V3, '-' -> GND
 */

#include <Arduino.h>
#include <IRremote.hpp>
#include <Preferences.h>

const uint8_t IR_RECEIVE_PIN = 35;
const uint16_t SIN_ASIGNAR = 0xFFFF;

struct Boton {
  const char *nombre;  // lo que pone en el mando
  const char *id;      // nombre para usar en el código
};

// En el orden en que suelen estar en el mando (de arriba a abajo)
const Boton BOTONES[] = {
  {"CH-", "BTN_CH_MENOS"}, {"CH", "BTN_CH"},            {"CH+", "BTN_CH_MAS"},
  {"<<", "BTN_ANTERIOR"},  {">>", "BTN_SIGUIENTE"},     {"PLAY/PAUSE", "BTN_PLAY"},
  {"-", "BTN_MENOS"},      {"+", "BTN_MAS"},            {"EQ", "BTN_EQ"},
  {"0", "BTN_0"},          {"100+", "BTN_100"},         {"200+", "BTN_200"},
  {"1", "BTN_1"},          {"2", "BTN_2"},              {"3", "BTN_3"},
  {"4", "BTN_4"},          {"5", "BTN_5"},              {"6", "BTN_6"},
  {"7", "BTN_7"},          {"8", "BTN_8"},              {"9", "BTN_9"},
};
const int NUM_BOTONES = sizeof(BOTONES) / sizeof(BOTONES[0]);

uint16_t codigos[NUM_BOTONES];
uint16_t direccionMando = SIN_ASIGNAR;
Preferences prefs;

// ---------------------------------------------------------------- memoria

void guardar() {
  prefs.begin("mando", false);
  prefs.putBytes("codigos", codigos, sizeof(codigos));
  prefs.putUShort("dir", direccionMando);
  prefs.end();
}

bool cargar() {
  if (!prefs.begin("mando", true)) return false;  // aún no hay nada guardado
  bool ok = prefs.getBytesLength("codigos") == sizeof(codigos);
  if (ok) {
    prefs.getBytes("codigos", codigos, sizeof(codigos));
    direccionMando = prefs.getUShort("dir", SIN_ASIGNAR);
  }
  prefs.end();
  return ok;
}

void borrar() {
  prefs.begin("mando", false);
  prefs.clear();
  prefs.end();
  for (int i = 0; i < NUM_BOTONES; i++) codigos[i] = SIN_ASIGNAR;
  direccionMando = SIN_ASIGNAR;
}

// ---------------------------------------------------------------- utilidades

int buscar(uint16_t cmd) {
  for (int i = 0; i < NUM_BOTONES; i++)
    if (codigos[i] == cmd) return i;
  return -1;
}

char leerOrden() {
  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c != '\n' && c != '\r' && c != ' ') return c;
  }
  return 0;
}

// Descarta las repeticiones mientras se mantiene el botón pulsado
void vaciarRepeticiones() {
  unsigned long ultimo = millis();
  while (millis() - ultimo < 300) {
    if (IrReceiver.decode()) {
      IrReceiver.resume();
      ultimo = millis();
    }
    delay(1);
  }
}

// Espera una pulsación. Devuelve 'k' (botón leído), 's' (saltar) o 'a' (atrás)
char esperarPulsacion(uint16_t &cmd, uint16_t &dir) {
  int desconocidas = 0;
  while (true) {
    char c = leerOrden();
    if (c == 's' || c == 'a') return c;

    if (IrReceiver.decode()) {
      IRData &d = IrReceiver.decodedIRData;
      bool valida = d.protocol != UNKNOWN && !(d.flags & IRDATA_FLAGS_IS_REPEAT);
      if (valida) {
        cmd = d.command;
        dir = d.address;
      } else if (d.protocol == UNKNOWN && ++desconocidas % 10 == 0) {
        Serial.print("(recibo ruido, ¿sensor bien conectado?) ");
      }
      IrReceiver.resume();
      if (valida) {
        vaciarRepeticiones();
        return 'k';
      }
    }
    delay(1);
  }
}

// ---------------------------------------------------------------- pantallas

void imprimirCodigo() {
  Serial.println();
  Serial.println("// ----- Mapeado del mando: copia esto en el programa del robot -----");
  Serial.printf("#define MANDO_DIRECCION 0x%02X\n", direccionMando);
  for (int i = 0; i < NUM_BOTONES; i++) {
    if (codigos[i] == SIN_ASIGNAR)
      Serial.printf("// %-14s sin asignar   (%s)\n", BOTONES[i].id, BOTONES[i].nombre);
    else
      Serial.printf("#define %-14s 0x%02X   // %s\n", BOTONES[i].id, codigos[i], BOTONES[i].nombre);
  }
  Serial.println("// -------------------------------------------------------------------");
  Serial.println();
}

void imprimirMenu() {
  Serial.println("MODO PRUEBA: pulsa botones del mando y verás su nombre.");
  Serial.println("Órdenes: m = volver a mapear | l = listar mapeado | b = borrar");
  Serial.println();
}

void mapear() {
  for (int i = 0; i < NUM_BOTONES; i++) codigos[i] = SIN_ASIGNAR;

  Serial.println();
  Serial.println("========== MAPEO DEL MANDO ==========");
  Serial.println("Pulsa en el mando el botón que se te pida.");
  Serial.println("(Envía 's' para saltar un botón, 'a' para repetir el anterior)");
  Serial.println();

  int i = 0;
  while (i < NUM_BOTONES) {
    Serial.printf("[%2d/%d]  Pulsa  %-10s ... ", i + 1, NUM_BOTONES, BOTONES[i].nombre);

    uint16_t cmd = 0, dir = 0;
    char r = esperarPulsacion(cmd, dir);

    if (r == 's') {
      codigos[i] = SIN_ASIGNAR;
      Serial.println("saltado");
      i++;
      continue;
    }
    if (r == 'a') {
      Serial.println("volvemos atrás");
      if (i > 0) i--;
      codigos[i] = SIN_ASIGNAR;
      continue;
    }

    int repetido = buscar(cmd);
    if (repetido >= 0 && repetido != i) {
      Serial.printf("ese botón ya es '%s'. Inténtalo otra vez.\n", BOTONES[repetido].nombre);
      continue;
    }

    codigos[i] = cmd;
    direccionMando = dir;
    Serial.printf("OK  (0x%02X)\n", cmd);
    i++;
  }

  guardar();
  Serial.println();
  Serial.println("¡Mapeo completado y guardado en la memoria del ESP32!");
  imprimirCodigo();
  imprimirMenu();
}

// ---------------------------------------------------------------- programa

void setup() {
  Serial.begin(115200);
  delay(1000);
  IrReceiver.begin(IR_RECEIVE_PIN, DISABLE_LED_FEEDBACK);

  Serial.println();
  Serial.printf("=== Mando IR en GPIO %d ===\n", IR_RECEIVE_PIN);

  if (cargar()) {
    Serial.println("Mapeado guardado encontrado:");
    imprimirCodigo();
    imprimirMenu();
  } else {
    Serial.println("No hay mapeado guardado. Empezamos.");
    mapear();
  }
}

void loop() {
  char c = leerOrden();
  if (c == 'm') mapear();
  else if (c == 'l') imprimirCodigo();
  else if (c == 'b') {
    borrar();
    Serial.println("Mapeado borrado. Envía 'm' para mapear de nuevo.");
  }

  if (IrReceiver.decode()) {
    IRData &d = IrReceiver.decodedIRData;
    if (d.protocol != UNKNOWN) {
      bool mantenido = d.flags & IRDATA_FLAGS_IS_REPEAT;
      int i = buscar(d.command);
      if (i >= 0 && d.address == direccionMando) {
        Serial.printf("Botón: %-10s (0x%02X)%s\n", BOTONES[i].nombre, d.command,
                      mantenido ? "  [mantenido]" : "");
      } else if (!mantenido) {
        Serial.printf("Código no mapeado: dirección 0x%02X, comando 0x%02X\n",
                      d.address, d.command);
      }
    }
    IrReceiver.resume();
  }
  delay(1);
}
