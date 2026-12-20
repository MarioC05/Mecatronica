/*
 * BUSCAR EL PIN DEL SENSOR IR
 * Vigila todos los pines y dice en cuál aparece la señal del mando.
 * No necesita librerías.
 *
 * Uso: sube el sketch, abre el Monitor Serie a 115200 y
 * MANTÉN PULSADO un botón del mando apuntando al sensor.
 */

const int pines[] = {4, 5, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23,
                     25, 26, 27, 32, 33, 34, 35, 36, 39};
const int N = sizeof(pines) / sizeof(pines[0]);
int cambios[N];
int anterior[N];

void setup() {
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < N; i++) {
    // 34, 35, 36 y 39 no tienen resistencia interna
    pinMode(pines[i], pines[i] >= 34 ? INPUT : INPUT_PULLUP);
  }
  Serial.println("=== Buscando el pin del sensor IR ===");
  Serial.println("Mantén pulsado un botón del mando apuntando al sensor...");
}

void loop() {
  for (int i = 0; i < N; i++) { cambios[i] = 0; anterior[i] = digitalRead(pines[i]); }

  unsigned long inicio = millis();
  while (millis() - inicio < 500) {          // escucha medio segundo
    for (int i = 0; i < N; i++) {
      int v = digitalRead(pines[i]);
      if (v != anterior[i]) { cambios[i]++; anterior[i] = v; }
    }
  }

  bool algo = false;
  for (int i = 0; i < N; i++) {
    if (cambios[i] > 20) {
      Serial.print(">>> Señal en GPIO ");
      Serial.print(pines[i]);
      Serial.print("  (");
      Serial.print(cambios[i]);
      Serial.println(" cambios)");
      algo = true;
    }
  }
  if (!algo) Serial.println("... nada");
}
