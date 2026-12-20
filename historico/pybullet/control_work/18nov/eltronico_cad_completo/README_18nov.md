# Actualización del URDF — 18/11/2026

Caja de 25x25 añadida.

## 1. Cambios realizados

- Estimate-box añadida (No se tiene en cuenta en la subida para capar el código)

Se han conservado los **13 links y las 12 articulaciones**, así como sus límites y las propiedades físicas utilizadas anteriormente.

También se han preparado los archivos Python para trabajar con el nuevo modelo, manteniendo el controlador anterior como base para continuar las pruebas.

## 2. Archivos y ejecución

Los principales archivos son:

- `eltronico.urdf`: modelo actualizado del robot.
- `pybullet_meshes/cad_actual/`: mallas 3D exportadas desde FreeCAD.
- `control_eltronico_teleop_box25.py`: controlador utilizado para ejecutar la simulación.
- `comprobar_urdf.py`: script de comprobación del URDF.
- `manifiesto_cad_completo.json`: correspondencia entre las piezas del CAD y las mallas del URDF.

Para comprobar el modelo, desde esta carpeta y con el entorno `bullet_env` activado:

```bash
python3 comprobar_urdf.py
```

Para ejecutar la simulación:

```bash
python3 control_eltronico_teleop_box25.py --auto
```

## 3. Comprobaciones y trabajo pendiente

Se ha comprobado que el nuevo URDF carga correctamente en PyBullet y permite visualizar el robot con las geometrías actualizadas.
La caja presenta un error de una línea.

Sin embargo, **las geometrías de colisión, masas e inercias se han conservado del modelo anterior**, por lo que todavía no se ha validado completamente su comportamiento físico con el nuevo diseño.

También se ha observado una **posible superposición de geometrías en la zona de la LiPo y la Raspberry Pi**, pendiente de revisar. **Observado en URDF antiguo también.**

La actualización visual del URDF queda terminada y se continuará trabajando en el controlador de subida de escaleras utilizando este nuevo modelo.
