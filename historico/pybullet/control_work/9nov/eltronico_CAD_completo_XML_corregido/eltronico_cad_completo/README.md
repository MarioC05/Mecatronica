# Actualización del URDF — 09/11/2026

Se ha actualizado el modelo URDF de Eltronico utilizando el CAD más reciente, correspondiente a `patas_servo_atras_rectas/eltronico_patas.FCStd`.

El objetivo era sustituir las geometrías del modelo anterior por las del nuevo diseño, manteniendo la estructura de articulaciones y preparando los archivos de simulación para continuar trabajando con el controlador en PyBullet.

## 1. Cambios realizados

Se ha generado un nuevo URDF a partir del ensamblaje completo de FreeCAD, exportando las **101 geometrías visuales** del CAD.

Durante la actualización se han corregido varias diferencias respecto al modelo anterior:

- Incorporación de las patas con el servo de rodilla desplazado hacia atrás.
- Actualización de los engranajes, piñones y acoplamientos de cadera.
- Incorporación de los nuevos soportes y piezas que faltaban en el modelo anterior.
- Actualización de las geometrías de la batería LiPo, Raspberry Pi y sus soportes.

Se han conservado los **13 links y las 12 articulaciones**, así como sus límites y las propiedades físicas utilizadas anteriormente.

También se han preparado los archivos Python para trabajar con el nuevo modelo, manteniendo el controlador anterior como base para continuar las pruebas.

## 2. Archivos y ejecución

Los principales archivos son:

- `eltronico.urdf`: modelo actualizado del robot.
- `pybullet_meshes/cad_actual/`: mallas 3D exportadas desde FreeCAD.
- `control_work_urdf_not_act_with_new_cad.py`: controlador utilizado para ejecutar la simulación.
- `comprobar_urdf.py`: script de comprobación del URDF.
- `manifiesto_cad_completo.json`: correspondencia entre las piezas del CAD y las mallas del URDF.

Para comprobar el modelo, desde esta carpeta y con el entorno `bullet_env` activado:

```bash
python3 comprobar_urdf.py
```

Para ejecutar la simulación:

```bash
python3 control_work_urdf_not_act_with_new_cad.py --auto
```

## 3. Comprobaciones y trabajo pendiente

Se ha comprobado que el nuevo URDF carga correctamente en PyBullet y permite visualizar el robot con las geometrías actualizadas.

Sin embargo, **las geometrías de colisión, masas e inercias se han conservado del modelo anterior**, por lo que todavía no se ha validado completamente su comportamiento físico con el nuevo diseño.

También se ha observado una **posible superposición de geometrías en la zona de la LiPo y la Raspberry Pi**, pendiente de revisar. **Observado en URDF antiguo también.**

La actualización visual del URDF queda terminada y se continuará trabajando en el controlador de subida de escaleras utilizando este nuevo modelo.
