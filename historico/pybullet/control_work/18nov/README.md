# Actualización del URDF y controlador — 10/11/2026

Se ha actualizado el modelo URDF de Eltronico utilizando el CAD más reciente, correspondiente a `patas_impresion_r2/eltronico_patas.FCStd`.

El objetivo era sustituir las geometrías del modelo anterior por las del nuevo diseño, manteniendo la estructura de articulaciones y continuar trabajando con el controlador en PyBullet.

La actualización del URDF funciona correctamente.

## 1. Cambios realizados

Se ha generado un nuevo URDF a partir del ensamblaje de FreeCAD, exportando las **101 geometrías visuales** del CAD.

Se han incorporado los refuerzos de las patas y conservado los **13 links y las 12 articulaciones**, así como sus límites y propiedades físicas anteriores.

También se han adaptado los archivos Python para trabajar con el nuevo modelo.

## 2. Archivos y ejecución

Los principales archivos son:

- `eltronico.urdf`: modelo actualizado.
- `pybullet_meshes/cad_actual/`: geometrías exportadas desde FreeCAD.
- `control_work_urdf_not_act_with_new_cad.py`: controlador inicial.
- `control_eltronico_subida_secuencial.py`: subida de una pata y después la otra.
- `control_eltronico_subida_preapoyo.py`: giro previo para mejorar el apoyo.
- `control_eltronico_subida_bilateral_1s.py`: subida simultánea rápida con periodo de 1 segundo.
- `control_eltronico_subida_bilateral_signos_corregidos_1s.py`: última versión, con corrección del sentido de giro.

Para comprobar el URDF:

```bash
python3 comprobar_urdf.py
```

Para ejecutar la última simulación:

```bash
python3 control_eltronico_subida_bilateral_signos_corregidos_1s.py --auto
```

## 3. Comprobaciones y trabajo pendiente

Se ha comprobado que el URDF carga correctamente y permite visualizar las nuevas geometrías.

Sin embargo, **las geometrías de colisión, masas e inercias se han conservado del modelo anterior**.

También se ha observado una posible superposición de geometrías en la zona de la LiPo y la Raspberry Pi, presente también en el URDF antiguo.

Se ha conseguido que el robot llegue al peldaño, retraiga la palanca y avance con las ruedas del torso apoyadas sobre el escalón.

Se han probado distintas maniobras de subida, modificando los sentidos de rotación, los apoyos y la velocidad de las articulaciones.

**La última prueba ha fallado: el robot se inclina y termina cayéndose durante la subida.**

Es necesario **revisar el centro de masas y actualizar las propiedades físicas del URDF** para mejorar la estabilidad.

También queda pendiente sustituir la detección de proximidad al escalón por el sensor de ultrasonidos.

## 4. Maniobras controladas

- AVANCE
- RETRACCIÓN DE PATA PALANCA
- COLOCACIÓN
- WAYPOINT DE APOYO
- RETRACCIÓN DE PATAS (pendiente de estabilizar)
