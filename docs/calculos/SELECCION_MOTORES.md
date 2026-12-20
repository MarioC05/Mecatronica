# Selección y comprobación de motores

**Proyecto:** robot escalador de escaleras, CAD V50  
**Fecha:** 18 de octubre de 2026  
**Objeto:** documentar por qué se incorporaron los motores disponibles y comprobar, con un cálculo preliminar, en qué condiciones pueden mover el mecanismo.

> **Conclusión de ingeniería:** los cuatro Parallax Feedback 360 son compatibles con el concepto de articulaciones continuas y, con la reducción 3:1 del CAD, ofrecen velocidad suficiente para movimientos lentos. El cálculo de par muestra que el margen es pequeño: no queda demostrado que puedan soportar una maniobra exigente de subida. Se conservaron porque ya estaban disponibles; este documento valida su encaje y delimita su uso, no afirma que fueran el resultado de una optimización completa.

## 1. Método de selección

Se sigue el procedimiento de clase: definir la maniobra y su perfil de velocidad, obtener los pares requeridos en la simulación, identificar par pico y nominal, aplicar un factor de seguridad y comparar con las curvas/datos del actuador. El ejemplo de clase aplica el mismo razonamiento a un robot diferencial: estima fuerza de tracción, par en rueda y relación de reducción, y después comprueba velocidad.

En esta revisión se hace una **comprobación estática preliminar**. No se dispone de una curva de par nominal/temperatura del servo ni de una co-simulación calibrada con masas reales y corriente medida. Por eso, los resultados sirven para encontrar límites de diseño, pero no sustituyen el ensayo con el robot montado.

## 2. Actuadores incorporados

| Articulación | Motor | Cantidad | Dato de fabricante usado |
|---|---|---:|---|
| Caderas y rodillas | Parallax Feedback 360° (#3432) | 4 | A 6 V: 140 rpm en vacío, 35 oz·in de par de bloqueo, 41 g |
| Pata frontal retráctil | TowerPro MG90S | 1 | 1,8 kgf·cm a 4,8 V; 2,2 kgf·cm a 6,6 V; 13,4 g |

Los Feedback 360 son servos de rotación continua con lectura angular Hall. Se pueden usar para regular velocidad o cerrar externamente un lazo de posición; el pulso por sí solo no representa una posición absoluta como en un servo convencional. El MG90S, en cambio, es un servo posicional y encaja con el movimiento de guardar/desplegar la pata frontal.

## 3. Reducción de las articulaciones grandes

El CAD V50 y el modelo de PyBullet describen una etapa de engranajes **3:1**. Para la estimación se toma una eficiencia mecánica de **80 %**. Es un supuesto de cálculo: no se ha medido la eficiencia real de los engranajes impresos.

### Par de bloqueo del Feedback 360

Conversión del dato del fabricante:

\[
T_{motor,bloqueo}=35\;\text{oz·in}\times0{,}0070616
 =0{,}2472\;\text{N·m}
\]

Par de bloqueo aproximado a la salida de la reducción:

\[
T_{salida,bloqueo}=T_{motor,bloqueo}\,i\,\eta
 =0{,}2472\times3\times0{,}80
 =0{,}593\;\text{N·m}
\]

Este es un **límite de bloqueo**, no un par continuo utilizable. Como referencia de diseño preliminar se limita el trabajo sostenido al 30 % del par de bloqueo del motor, recomendación orientativa publicada por el soporte técnico de Pololu; no es una especificación garantizada del fabricante del servo:

\[
T_{sostenido,ref}=0{,}30\times0{,}2472\times3\times0{,}80
 =0{,}178\;\text{N·m por articulación}
\]

La velocidad máxima ideal en vacío después de la reducción es:

\[
n_{salida,0}=\frac{140}{3}=46{,}7\;\text{rpm}
\qquad
\omega_{salida,0}=46{,}7\frac{2\pi}{60}=4{,}89\;\text{rad/s}
\]

La velocidad real caerá al aplicar carga. Aun así, la velocidad en vacío permite limitar el movimiento por control para las maniobras lentas previstas. El punto crítico de la selección es el par, no la velocidad.

## 4. Comprobación de carga del robot

### Masa de referencia

La suma de masas del URDF V50 es **1,241 kg**, pero da solo 3 g a cada enlace que representa el eje de un servo grande; no permite confirmar si el bloque de masa del torso ya incluye el peso completo de los motores. Si no estuviera incluido, sustituir esos cuatro valores por los 41 g de ficha daría:

\[
m_{ref}=1{,}241+4(0{,}041-0{,}003)=1{,}393\;\text{kg}\approx1{,}39\;\text{kg}
\]

Por tanto, se usa **1,39 kg solo como escenario ilustrativo de cálculo**, no como masa medida ni como masa confirmada del ensamblaje. La masa real debe comprobarse con una báscula; el URDF no basta para cerrar este dato. Tampoco incorpora incertidumbre de cableado, tornillería, batería definitiva o material de impresión.

Peso estimado:

\[
W=m_{ref}g=1{,}393\times9{,}81=13{,}66\;\text{N}
\]

### Caso de apoyo en dos patas

Como escenario estático sencillo, se reparte el peso entre dos patas traseras:

\[
F_{pata}=\frac{W}{2}=6{,}83\;\text{N}
\]

El par gravitatorio depende del brazo horizontal entre la articulación y la línea de acción de la fuerza:

\[
T_{req}=F_{pata}d
\]

| Brazo horizontal supuesto | Par requerido por articulación | Comparación |
|---:|---:|---|
| 25 mm | 0,171 N·m | Aproximadamente el límite sostenido de referencia (0,178 N·m); margen muy pequeño |
| 50 mm | 0,342 N·m | Menor que el bloqueo estimado (0,593 N·m), pero casi el doble de la referencia sostenida |

Con un factor de seguridad de 2, el caso de 50 mm exigiría:

\[
T_{diseño}=2\times0{,}342=0{,}684\;\text{N·m}
 >T_{salida,bloqueo}=0{,}593\;\text{N·m}
\]

Por tanto, **ese caso no cumple** ni siquiera frente al par de bloqueo estimado. Para no superar la referencia de trabajo sostenido, el brazo efectivo tendría que mantenerse aproximadamente por debajo de:

\[
d_{max}=\frac{0{,}178}{6{,}83}=0{,}0261\;\text{m}\approx26\;\text{mm}
\]

La geometría de la pierna y los apoyos deben mantener una distribución de carga favorable y brazos pequeños durante las fases sostenidas. Si una pata soporta temporalmente casi todo el robot, el par se duplica para el mismo brazo; esa condición tampoco queda cubierta por estos servos con margen suficiente.

Este cálculo simplifica la dinámica: no suma aceleraciones, impactos al contactar con el peldaño, fricción de articulaciones, flexión de piezas ni pérdidas variables de engranajes. En una subida real esos efectos aumentan el par requerido.

## 5. Pata frontal retráctil: MG90S

Conversión del par de bloqueo del MG90S:

\[
1{,}8\;\text{kgf·cm}\times0{,}0980665=0{,}176\;\text{N·m}\quad(4{,}8\;\text{V})
\]

Para una comprobación básica de su propio peso, el URDF asigna 95 g a la pata frontal y aproxima su centro de masa a 95 mm del eje. En la orientación más desfavorable, horizontal:

\[
T_{pata}=0{,}095\times9{,}81\times0{,}095=0{,}0885\;\text{N·m}
\]

Eso equivale a aproximadamente el **50 % del par de bloqueo a 4,8 V**, antes de sumar la rueda loca, tolerancias, aceleración o fuerzas de contacto. En la simulación de plegado tras la aproximación, el MG90S no llegó a 0° con el límite de 0,1765 N·m (dato de bloqueo a 4,8 V): terminó en 54,6° y el par estuvo sobre el 90 % de ese límite durante el 72,8 % del movimiento. Con un límite de 0,203 N·m, estimado por interpolación para 6 V y no publicado como dato nominal, sí llegó a 0°; solo el 1,6 % de las muestras alcanzó el 90 % de ese límite. Por ello, el MG90S queda **respaldado para plegar en la simulación si la unidad admite 6 V y su par real se acerca a esa estimación**, pero no se considera validado para levantar o empujar el torso. Hay que comprobar la tensión admisible del servo concreto: la página de TowerPro lista 4,8 V como tensión de operación, aunque también publica velocidad a 6 V y par a 6,6 V.

## 6. Pruebas dinámicas V50 en PyBullet

Se ejecutó `validar_motores_v50.py` en PyBullet 3.2.7 con gravedad, contactos, autocolisiones, escalera CSV y engranajes 3:1. El modelo base suma 1,241 kg según su URDF; además se repitió la subida con todas las masas e inercias aumentadas un 12,2 %, hasta 1,393 kg. El script mide el par aplicado en las cuatro articulaciones y guarda los datos completos en `pybullet_v50_motor_validation.json`.

| Prueba | Límite de par a la salida | Resultado |
|---|---:|---|
| Marcha lenta en suelo plano, dos repeticiones | 0,178 N·m en cada articulación (referencia del 30 %) | En ambas: 21,08 mm en 18 s, 1,17 mm/s, sin caída; inclinación pico 3,74° y error de rumbo pico 1,81°. El par RMS equivalente en el eje del motor fue 0,040–0,052 N·m, entre 16 % y 21 % del par de bloqueo. |
| Aproximación al primer peldaño | 0,40 N·m cadera / 0,30 N·m rodilla | 144,97 mm en 25,64 s; contacto de la bola loca delantera con la huella; inclinación pico 2,64°. Los pares RMS equivalentes en el eje del motor fueron 0,052–0,070 N·m (21–29 % del par de bloqueo). Los picos equivalentes fueron 0,125–0,167 N·m (51–68 % del par de bloqueo). |
| Plegado de la extensible después de llegar a la huella | MG90S limitado a 0,203 N·m (estimación para 6 V) | Plegó de ~89° a 0° en 8 s. La cota de 0,1765 N·m (bloqueo publicado a 4,8 V) solo llegó a 54,6°. |
| Inicio de subida izquierda después de plegar, a 8°/s | Hasta 0,593 N·m disponibles en la salida | Llegó a cadera −59,6° / rodilla +91,5°. El pico medido fue 0,404 N·m en la rodilla izquierda (68 % del par de bloqueo estimado); RMS equivalente 0,035 N·m en el motor (14 % del par de bloqueo). Se detuvo al alcanzar 9,95° de inclinación. |
| Sensibilidad con eficiencia de engranajes del 60 % | 0,445 N·m a la salida | Mismo waypoint y parada por inclinación; la rodilla pidió 0,404 N·m y no alcanzó el límite de salida. El par equivalente del motor llegó a 0,224 N·m (91 % del bloqueo) durante el pico: queda poco margen si la eficiencia real está cerca del 60 %. |
| Sensibilidad con masa 1,393 kg (+12,2 %) | 0,593 N·m a la salida | Conservó la aproximación y el plegado; la rodilla izquierda llegó al par de bloqueo calculado (0,593 N·m) durante el 0,1 % de las muestras de subida. Se detuvo con 10,22° de inclinación, en cadera −58,1° / rodilla +92,1°. |

Las dos repeticiones de marcha lenta y la aproximación muestran que, dentro de este modelo, los motores grandes pueden mover la V50 a baja velocidad y apoyar la bola delantera en el primer peldaño sin sobrepasar el par de bloqueo estimado. En la secuencia real de plegado y comienzo de subida, alcanzan el waypoint aproximado sin llegar al límite de par con la masa base y la hipótesis de eficiencia del 80 %; el robot se detiene por inclinación. Con una masa de 1,393 kg la rodilla llega brevemente al bloqueo; con eficiencia del 60 % el pico equivale al 91 % del par de bloqueo. **Las pruebas respaldan marcha lenta y aproximación, y apoyan solo el primer tramo de elevación bajo la masa base. No demuestran una subida completa ni ofrecen margen de diseño suficiente para eliminar las incertidumbres de masa y eficiencia.** El límite de 0,593 N·m durante el tramo de subida representa par de bloqueo calculado y solo se considera como techo para picos breves.

Para reproducir la prueba:

```bash
python3 -m venv /tmp/v50bullet
/tmp/v50bullet/bin/pip install pybullet
/tmp/v50bullet/bin/python beta_3d/validar_motores_v50.py
```

## 7. Qué demuestra y qué no demuestra la simulación

El URDF asigna límites de esfuerzo de 2,0 N·m a las caderas y 1,5 N·m a las rodillas, valores superiores al bloqueo estimado de 0,593 N·m a la salida. Esos límites son parámetros de simulación, **no una caracterización del Feedback 360**. Las pruebas nuevas sustituyen esos límites por pares derivados del motor y la reducción.

En el tramo de subida ensayado, la articulación más exigida llegó a 0,461 N·m, por debajo del máximo estimado de 0,593 N·m, pero la V50 se inclinó hasta el límite de seguridad y no alcanzó el waypoint final. Esto indica que **el par del motor no fue el limitante observado en esa parte de la maniobra**; no demuestra que el conjunto pueda completar la escalera. La eficiencia de la reducción impresa también se ha supuesto, no medido.

## 8. Decisión documentada

- **Por qué se incorporaron:** estaban disponibles y el tamaño/forma de los Feedback 360 permitía integrarlos en las caderas y rodillas; la rotación continua y la realimentación Hall son útiles para el control de articulaciones sin tope angular.
- **Qué apoya el cálculo y las pruebas:** la reducción 3:1 eleva el par de bloqueo estimado a 0,593 N·m y reduce la velocidad en vacío a 46,7 rpm. En PyBullet, la V50 camina despacio y se aproxima a la escalera con RMS de par de motor por debajo de la referencia orientativa del 30 % del par de bloqueo.
- **Qué limita la decisión:** el caso estático de 50 mm de brazo requiere 0,342 N·m por articulación sostenidamente, superior a la referencia de 0,178 N·m. La sensibilidad de masa alcanza el par de bloqueo en la rodilla. El MG90S solo completa el plegado con el límite de par estimado para 6 V, no con su dato de bloqueo a 4,8 V.
- **Conclusión:** los cuatro motores grandes son suficientes para marcha lenta y aproximación en la V50 simulada. Hay evidencia de que pueden mover la pierna durante el primer tramo de subida, pero no queda probado que tengan margen para toda la escalera. El MG90S requiere confirmar que la unidad real admite el rail de 6 V y entrega el par necesario. Para cerrar la selección, pesar el robot, medir la eficiencia de los engranajes y verificar corriente/temperatura en los servos durante una prueba real de plegado y subida.

## Referencias

1. URJC, *Ej. 3 Selección de Motores*, archivo de clase: `~/Downloads/ej3_Seleccion.pdf`.
2. URJC, *Diseño Detallado*, sección «Selección de Motores» y ejemplo de dimensionado: `~/Downloads/2_diseno_detallado.pdf`.
3. Pololu, [Parallax Feedback 360° High-Speed Servo (#3432), especificaciones](https://www.pololu.com/product/3432/specs).
4. TowerPro, [MG90S, especificaciones del fabricante](https://towerpro.com.tw/product/mg90s-3/).
5. Pololu, [recomendación orientativa de mantener la carga cerca del 30 % del par de bloqueo](https://forum.pololu.com/t/how-can-i-check-the-torque-power-of-a-servo-motor/20832). Es una recomendación de soporte, no una especificación garantizada del producto.
6. Proyecto, `beta_3d/pybullet_v50.urdf`, `beta_3d/CAD_V50_VALIDACION.md` y geometría CAD V50.
