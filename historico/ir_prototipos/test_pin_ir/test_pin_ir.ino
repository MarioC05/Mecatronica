/*
 * PRUEBA DEL SENSOR IR: comprueba si el sensor está bien conectado.
 * No necesita librerías.
 *
 * Cada medio segundo muestra:
 *   - el nivel del pin (1 = reposo, 0 = recibiendo luz IR)
 *   - cuántos cambios ha habido en ese medio segundo
 *
 * Resultado esperado si todo está bien:
 *   - SIN pulsar el mando:   nivel 1, cambios 0   (siempre)
 *   - PULSANDO el mando:     cambios > 20
 */

const int PIN_IR = 35;
volatile unsigned long cambios = 0;

void IRAM_ATTR alCambiar() {
  cambios++;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(PIN_IR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_IR), alCambiar, CHANGE);
  Serial.println("=== Prueba del pin IR ===");
}

void loop() {
  delay(500);
  noInterrupts();
  unsigned long c = cambios;
  cambios = 0;
  interrupts();

  Serial.print("Nivel: ");
  Serial.print(digitalRead(PIN_IR));
  Serial.print("   Cambios: ");
  Serial.print(c);
  if (c > 20)      Serial.println("   <- señal recibida (¿estás pulsando el mando?)");
  else if (c > 0)  Serial.println("   <- pocos cambios: posible ruido / mal contacto");
  else             Serial.println();
}
