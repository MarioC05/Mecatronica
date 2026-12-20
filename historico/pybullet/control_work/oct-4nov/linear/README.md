# Control del robot

Os explico un poco lo que he estado haciendo con el controlador y las pruebas que he ido realizando.

(Todos los archivos se pueden ejecutar con nombre_archivo.py --auto cuando esten en la carpeta de bullet)

## `linear/`

Contiene las versiones del controlador basadas en el avance lineal del robot y su aproximación al escalón.

- **`control_eltronico_sliders.py`**: versión inicial con sliders para ajustar los parámetros de movimiento (velocidad, amplitud, periodo de marcha, etc.). Conseguía aproximarse al escalón, retraer la palanca delantera hasta los 90° y reanudar el movimiento. Hasta aquí era lo que ya hacía el archivo original, pero añadiendo sliders y prints de velocidad para facilitar las pruebas.

  He añadido un cambio de velocidad: el robot comienza con un periodo de marcha de **3 segundos y pasa a 6 segundos** durante el acercamiento al escalón. En las pruebas he observado que, cuanto mayor es el periodo, más difícil resulta controlar el robot al llegar al escalón, ya que no está bien equilibrado. La inclinación de las patas influye bastante en cómo se distribuye el peso sobre las bolas de apoyo del torso.

- **`eltronico_sliders_diagnostico_casters.py`**: versión para diagnosticar los contactos de las bolas de apoyo del torso (*casters*) con el escalón, comprobando las fuerzas y las condiciones necesarias para considerarlos apoyos válidos. Estos apoyos son los que están dando problemas a la hora de intentar levantar las patas traseras.

- **`eltronico_sliders_front_leg.py`**: **última versión funcional**. Pasé a este archivo porque, aunque la retracción de la palanca funcionaba, aparecían paradas por contactos no permitidos de `front_leg`. La idea era revisar esa detección sin perder el comportamiento que ya funcionaba.

## `linear/con_errores/`

Era lo que quería dejar hecho hoy, pero por ahora no lo he conseguido.

Mi intención es que, una vez retraída la palanca delantera y apoyadas las bolas del torso sobre el escalón, el robot pueda avanzar con las patas traseras y empezar a subirlo cuando esté bien equilibrado.

**El problema es que la lógica de acercamiento al escalón utilizando las bolas del torso, sin apoyarse en la palanca delantera, es bastante compleja.**

Por cómo está diseñado el robot, no se pueden retraer las patas traseras sin que el torso se haya desplazado lo suficiente hacia el escalón, porque existe el riesgo de que el cuerpo rectangular pierda el equilibrio y caiga hacia atrás.

Con la posición actual de la palanca, parece necesario realizar un movimiento adicional de acercamiento para que, al retraer las patas traseras, el torso tenga suficiente apoyo y no se caiga hacia atrás.

No sé si acercar la palanca delantera al centro del robot modificando el modelo 3D ayudaría a resolver este problema, ya que podría cambiar cómo queda distribuido el apoyo del torso sobre el escalón. Pero desconozco si, cuando diseñasteis Eltronico, ya habíais considerado esta posibilidad y la descartasteis por algún motivo.

Por eso he intentado implementar dos alternativas:

- **`eltronico_sliders_micropasos.py`**: si no se puede modificar la posición de la palanca, pensé en intentar que el robot **reptase hacia delante** una vez retraída. La idea es que, en lugar de levantar las patas traseras para caminar, realice pequeños movimientos con ellas que vayan empujando el torso hacia el escalón, casi arrastrándose. Sería una forma de imitar el avance que conseguía cuando tenía la palanca delantera como apoyo, pero sin utilizarla. Así podría acercar más el torso al escalón y desplazar el peso sobre las bolas antes de intentar levantar las patas.

- **`eltronico_sliders_pasos_reales.py`**: intento de implementar directamente pasos reales con las patas traseras, levantándolas y desplazándolas de forma alterna. El problema es que, si el torso todavía no está suficientemente apoyado sobre el escalón, al levantar una pata el robot puede perder el equilibrio. En las pruebas no he conseguido que los pies lleguen a despegarse del suelo.

**Ninguno de estos dos intentos es funcional por ahora.**

## `discarded_control/`

Versiones anteriores que he descartado durante las pruebas.

## Errores y mensajes de diagnóstico

Al ejecutar `eltronico_sliders_front_leg.py` aparecen los mensajes que estoy intentando controlar ahora mismo.

### `subida bilateral cancelada` / `bilateral not possible`

Indica que el controlador no considera válido el apoyo simultáneo de las dos bolas del torso sobre el escalón, por lo que cancela la subida bilateral.

Para considerar válido cada apoyo se comprueba:

- Que exista contacto con el escalón.
- Que la normal del contacto sea prácticamente vertical (`normal_z > 0.98`).
- Que el contacto esté cerca de la superficie superior del escalón (tolerancia de 2 mm).
- Que la fuerza normal sea superior a `0.05 N`.

En las pruebas se ha observado que una de las bolas puede estar en contacto con el escalón, pero sin ejercer suficiente fuerza para que el controlador la considere un apoyo válido.

Por ejemplo, se han obtenido valores de `0.000 N` para el apoyo izquierdo y `3.633 N` para el derecho, algo que todavía no consigo explicarme.

### `Parada solicitada (contacto no permitido: front_leg)`

Indica que se ha detectado un contacto de la pata o palanca delantera que el controlador no permite durante esa fase del movimiento, por lo que detiene la ejecución.

---

**Si alguien quiere echarle un vistazo o seguir trabajando sobre el controlador, lo suyo sería utilizar `linear/eltronico_sliders_front_leg.py`, que es la última versión funcional.**
