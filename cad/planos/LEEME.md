# Planos de piezas de Eltronico

Láminas A4 horizontales generadas con FreeCAD 1.1.4 / TechDraw a partir de los sólidos nativos. Los originales se conservan.

- `freecad/`: un documento editable por lámina, con geometría independiente, cuatro vistas y cotas TechDraw. Abrir con doble clic la página cuyo nombre es el código ELT (objeto interno `Plano`).
- `pdf/` y `svg/`: láminas vectoriales para el manual y edición gráfica.
- `cobertura.json`: relación de los 103 objetos del ensamble y los 78 STL con sus láminas o familias y las muestras de encaje se identifican como muestras.
- `catalogo_fuentes.json`: ruta exacta y objeto de origen de cada plano.
- `correspondencia_stl.json` y `validacion_stl.json`: comparación por muestreo de los 50 STL individuales con las fuentes nativas, aunque no es una comparación exhaustiva de todas las caras.
- `verificacion.json`: medidas, cotas y superficies cilíndricas extraídas del CAD.
- `superficies_cilindricas.csv`: diámetro, centro y eje de cada superficie cilíndrica y unidades mm.
- `../../docs/planos_piezas.pdf`: todas las láminas en orden de identificación.

Para abrir el chasis desde la carpeta `robot_mecatronica`:

```bash
freecad Mecatronica_loca/entrega/cad/planos/freecad/010_chasis_imanes.FCStd
```

## Alcance

Son planos de referencia para identificación, montaje y reposición: incluyen tres vistas ortogonales, isométrica, cotas de envolvente y diámetros visibles. No constituyen una definición completa de fabricación por mecanizado: no se han inventado tolerancias, roscas, ajustes, materiales o mediciones físicas. Para imprimir se utiliza el STL de la revisión elegida.

Los FCStd contienen sólidos independientes, sin reconstrucción de croquis paramétricos. Las cotas de envolvente utilizan vértices cosméticos calculados de la silueta y si cambia la geometría, deben regenerarse las láminas.

Las cotas X/Y/Z son locales a cada lámina. La pieza se ha girado y centrado, sin alterar su geometría, para presentar su cara más extensa. La escala es la misma en las cuatro vistas. Las superficies cilíndricas incluyen también caras exteriores y rebajes: su presencia no implica que sean taladros ni roscas.

Se han conservado por separado las variantes de caderas y retenedores, porque el manual no identifica la montada en el robot real. Las piezas adicionales del ensamblaje se marcan como referencia del ensamblaje, y los componentes comerciales como referencias que no deben imprimirse. Las instancias repetidas de soportes pequeños comparten lámina y las piezas derecha e izquierda se mantienen separadas.

El CAD del ensamble no contiene todos los componentes eléctricos mencionados en el manual (por ejemplo, HC-SR04, receptor IR, XL4015 y PCB de alimentación), aunque no se inventan sus geometrías. Sus esquemas permanecen en `docs/esquemas_electricos/`.

En ELT-100 se representa solo la PCB del PCA9685. El FCStd conserva el objeto `ModeloCompleto` con conectores y pines, oculto por defecto. Para verlo, ocultar `Pieza` y mostrar `ModeloCompleto` con la barra espaciadora. Las cotas de esa lámina son las de la PCB, no las del módulo completo.

## Índice

| ID | Pieza | Material / estado | FreeCAD | PDF |
|---|---|---|---|---|
| ELT-001 | cadera_banda_mas050_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/001_cadera_banda_mas050_derecho.FCStd) | [lámina](pdf/001_cadera_banda_mas050_derecho.pdf) |
| ELT-002 | cadera_monopieza_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/002_cadera_monopieza_derecho.FCStd) | [lámina](pdf/002_cadera_monopieza_derecho.pdf) |
| ELT-003 | cadera_monopieza_izquierdo | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/003_cadera_monopieza_izquierdo.FCStd) | [lámina](pdf/003_cadera_monopieza_izquierdo.pdf) |
| ELT-004 | cadera_reborde_mas020_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/004_cadera_reborde_mas020_derecho.FCStd) | [lámina](pdf/004_cadera_reborde_mas020_derecho.pdf) |
| ELT-005 | cadera_reborde_mas020_izquierdo | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/005_cadera_reborde_mas020_izquierdo.FCStd) | [lámina](pdf/005_cadera_reborde_mas020_izquierdo.pdf) |
| ELT-006 | cadera_sin_ranura_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/006_cadera_sin_ranura_derecho.FCStd) | [lámina](pdf/006_cadera_sin_ranura_derecho.pdf) |
| ELT-007 | cadera_sin_ranura_izquierdo | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/007_cadera_sin_ranura_izquierdo.FCStd) | [lámina](pdf/007_cadera_sin_ranura_izquierdo.pdf) |
| ELT-008 | cadera_union_completa_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/008_cadera_union_completa_derecho.FCStd) | [lámina](pdf/008_cadera_union_completa_derecho.pdf) |
| ELT-009 | cadera_union_completa_izquierdo | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/009_cadera_union_completa_izquierdo.FCStd) | [lámina](pdf/009_cadera_union_completa_izquierdo.pdf) |
| ELT-010 | chasis_imanes | PETG y Repuesto catalogado | [abrir](freecad/010_chasis_imanes.FCStd) | [lámina](pdf/010_chasis_imanes.pdf) |
| ELT-011 | soporte_pi_bateria_validado | PETG y Repuesto catalogado | [abrir](freecad/011_soporte_pi_bateria_validado.FCStd) | [lámina](pdf/011_soporte_pi_bateria_validado.pdf) |
| ELT-012 | tapa_imanes | PETG y Repuesto catalogado | [abrir](freecad/012_tapa_imanes.FCStd) | [lámina](pdf/012_tapa_imanes.pdf) |
| ELT-013 | funda_caster_tpu | TPU y Repuesto catalogado | [abrir](freecad/013_funda_caster_tpu.FCStd) | [lámina](pdf/013_funda_caster_tpu.pdf) |
| ELT-014 | minipuente_eje | PETG y Revision anterior y r2 disponible | [abrir](freecad/014_minipuente_eje.FCStd) | [lámina](pdf/014_minipuente_eje.pdf) |
| ELT-015 | minipuente_eje_r2 | PETG y Repuesto catalogado | [abrir](freecad/015_minipuente_eje_r2.FCStd) | [lámina](pdf/015_minipuente_eje_r2.pdf) |
| ELT-016 | derecha_casquillo_exterior | ABS y Repuesto catalogado | [abrir](freecad/016_derecha_casquillo_exterior.FCStd) | [lámina](pdf/016_derecha_casquillo_exterior.pdf) |
| ELT-017 | derecha_casquillo_interior | ABS y Repuesto catalogado | [abrir](freecad/017_derecha_casquillo_interior.FCStd) | [lámina](pdf/017_derecha_casquillo_interior.pdf) |
| ELT-018 | derecha_eje | ABS y Repuesto catalogado | [abrir](freecad/018_derecha_eje.FCStd) | [lámina](pdf/018_derecha_eje.pdf) |
| ELT-019 | derecha_engranaje | PETG y Repuesto catalogado | [abrir](freecad/019_derecha_engranaje.FCStd) | [lámina](pdf/019_derecha_engranaje.pdf) |
| ELT-020 | derecha_pinon_motor | PETG y Repuesto catalogado | [abrir](freecad/020_derecha_pinon_motor.FCStd) | [lámina](pdf/020_derecha_pinon_motor.pdf) |
| ELT-021 | izquierda_casquillo_exterior | ABS y Repuesto catalogado | [abrir](freecad/021_izquierda_casquillo_exterior.FCStd) | [lámina](pdf/021_izquierda_casquillo_exterior.pdf) |
| ELT-022 | izquierda_casquillo_interior | ABS y Repuesto catalogado | [abrir](freecad/022_izquierda_casquillo_interior.FCStd) | [lámina](pdf/022_izquierda_casquillo_interior.pdf) |
| ELT-023 | izquierda_eje | ABS y Repuesto catalogado | [abrir](freecad/023_izquierda_eje.FCStd) | [lámina](pdf/023_izquierda_eje.pdf) |
| ELT-024 | izquierda_engranaje | PETG y Repuesto catalogado | [abrir](freecad/024_izquierda_engranaje.FCStd) | [lámina](pdf/024_izquierda_engranaje.pdf) |
| ELT-025 | izquierda_pinon_motor | PETG y Repuesto catalogado | [abrir](freecad/025_izquierda_pinon_motor.FCStd) | [lámina](pdf/025_izquierda_pinon_motor.pdf) |
| ELT-026 | derecha_arandela_engranaje | PETG y Repuesto catalogado | [abrir](freecad/026_derecha_arandela_engranaje.FCStd) | [lámina](pdf/026_derecha_arandela_engranaje.pdf) |
| ELT-027 | derecha_pie | PETG y Repuesto catalogado | [abrir](freecad/027_derecha_pie.FCStd) | [lámina](pdf/027_derecha_pie.pdf) |
| ELT-028 | derecha_pierna_inferior | PETG y Repuesto catalogado | [abrir](freecad/028_derecha_pierna_inferior.FCStd) | [lámina](pdf/028_derecha_pierna_inferior.pdf) |
| ELT-029 | derecha_pierna_superior | PETG y Repuesto catalogado | [abrir](freecad/029_derecha_pierna_superior.FCStd) | [lámina](pdf/029_derecha_pierna_superior.pdf) |
| ELT-030 | derecha_retencion_eje | PETG y Repuesto catalogado | [abrir](freecad/030_derecha_retencion_eje.FCStd) | [lámina](pdf/030_derecha_retencion_eje.pdf) |
| ELT-031 | derecha_suela | PETG y Repuesto catalogado | [abrir](freecad/031_derecha_suela.FCStd) | [lámina](pdf/031_derecha_suela.pdf) |
| ELT-032 | derecha_tapa_pinon | PETG y Repuesto catalogado | [abrir](freecad/032_derecha_tapa_pinon.FCStd) | [lámina](pdf/032_derecha_tapa_pinon.pdf) |
| ELT-033 | izquierda_arandela_engranaje | PETG y Repuesto catalogado | [abrir](freecad/033_izquierda_arandela_engranaje.FCStd) | [lámina](pdf/033_izquierda_arandela_engranaje.pdf) |
| ELT-034 | izquierda_pie | PETG y Repuesto catalogado | [abrir](freecad/034_izquierda_pie.FCStd) | [lámina](pdf/034_izquierda_pie.pdf) |
| ELT-035 | izquierda_pierna_inferior | PETG y Repuesto catalogado | [abrir](freecad/035_izquierda_pierna_inferior.FCStd) | [lámina](pdf/035_izquierda_pierna_inferior.pdf) |
| ELT-036 | izquierda_pierna_superior | PETG y Repuesto catalogado | [abrir](freecad/036_izquierda_pierna_superior.FCStd) | [lámina](pdf/036_izquierda_pierna_superior.pdf) |
| ELT-037 | izquierda_retencion_eje | PETG y Repuesto catalogado | [abrir](freecad/037_izquierda_retencion_eje.FCStd) | [lámina](pdf/037_izquierda_retencion_eje.pdf) |
| ELT-038 | izquierda_suela | PETG y Repuesto catalogado | [abrir](freecad/038_izquierda_suela.FCStd) | [lámina](pdf/038_izquierda_suela.pdf) |
| ELT-039 | izquierda_tapa_pinon | PETG y Repuesto catalogado | [abrir](freecad/039_izquierda_tapa_pinon.FCStd) | [lámina](pdf/039_izquierda_tapa_pinon.pdf) |
| ELT-040 | pinon_rodilla_petg | PETG y Variante PETG con engrane de rodilla corregido | [abrir](freecad/040_pinon_rodilla_petg.FCStd) | [lámina](pdf/040_pinon_rodilla_petg.pdf) |
| ELT-041 | cuna_cadera_lateral_derecha | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/041_cuna_cadera_lateral_derecha.FCStd) | [lámina](pdf/041_cuna_cadera_lateral_derecha.pdf) |
| ELT-042 | cuna_cadera_lateral_izquierda | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/042_cuna_cadera_lateral_izquierda.FCStd) | [lámina](pdf/042_cuna_cadera_lateral_izquierda.pdf) |
| ELT-043 | retenedor_ancho_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/043_retenedor_ancho_derecho.FCStd) | [lámina](pdf/043_retenedor_ancho_derecho.pdf) |
| ELT-044 | retenedor_ancho_izquierdo | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/044_retenedor_ancho_izquierdo.FCStd) | [lámina](pdf/044_retenedor_ancho_izquierdo.pdf) |
| ELT-045 | retenedor_d19_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/045_retenedor_d19_derecho.FCStd) | [lámina](pdf/045_retenedor_d19_derecho.pdf) |
| ELT-046 | retenedor_d19_g430_derecho | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/046_retenedor_d19_g430_derecho.FCStd) | [lámina](pdf/046_retenedor_d19_g430_derecho.pdf) |
| ELT-047 | separador_corona_izquierda | Por confirmar. Variante: montaje real por confirmar | [abrir](freecad/047_separador_corona_izquierda.FCStd) | [lámina](pdf/047_separador_corona_izquierda.pdf) |
| ELT-048 | rueda_rodilla_petg | PETG y Variante PETG con engrane de rodilla corregido | [abrir](freecad/048_rueda_rodilla_petg.FCStd) | [lámina](pdf/048_rueda_rodilla_petg.pdf) |
| ELT-049 | soporte_microservo_derecho_r2 | PETG y Repuesto catalogado | [abrir](freecad/049_soporte_microservo_derecho_r2.FCStd) | [lámina](pdf/049_soporte_microservo_derecho_r2.pdf) |
| ELT-050 | soporte_microservo_izquierdo_r2 | PETG y Repuesto catalogado | [abrir](freecad/050_soporte_microservo_izquierdo_r2.FCStd) | [lámina](pdf/050_soporte_microservo_izquierdo_r2.pdf) |
| ELT-051 | pinon_cadera_21mm_pinon_left | PETG y Variante / pieza de placa y confirmar montaje | [abrir](freecad/051_pinon_cadera_21mm_pinon_left.FCStd) | [lámina](pdf/051_pinon_cadera_21mm_pinon_left.pdf) |
| ELT-052 | pinon_cadera_21mm_pinon_right | PETG y Variante / pieza de placa y confirmar montaje | [abrir](freecad/052_pinon_cadera_21mm_pinon_right.FCStd) | [lámina](pdf/052_pinon_cadera_21mm_pinon_right.pdf) |
| ELT-053 | caderas_reforzadas_izquierdo_eje_abs | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/053_caderas_reforzadas_izquierdo_eje_abs.FCStd) | [lámina](pdf/053_caderas_reforzadas_izquierdo_eje_abs.pdf) |
| ELT-054 | caderas_reforzadas_izquierdo_corona | ABS y Variante / pieza de placa y confirmar montaje | [abrir](freecad/054_caderas_reforzadas_izquierdo_corona.FCStd) | [lámina](pdf/054_caderas_reforzadas_izquierdo_corona.pdf) |
| ELT-055 | caderas_reforzadas_izquierdo_adaptador_femur | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/055_caderas_reforzadas_izquierdo_adaptador_femur.FCStd) | [lámina](pdf/055_caderas_reforzadas_izquierdo_adaptador_femur.pdf) |
| ELT-056 | caderas_reforzadas_izquierdo_apoyo_1 | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/056_caderas_reforzadas_izquierdo_apoyo_1.FCStd) | [lámina](pdf/056_caderas_reforzadas_izquierdo_apoyo_1.pdf) |
| ELT-057 | caderas_reforzadas_izquierdo_apoyo_2 | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/057_caderas_reforzadas_izquierdo_apoyo_2.FCStd) | [lámina](pdf/057_caderas_reforzadas_izquierdo_apoyo_2.pdf) |
| ELT-058 | caderas_reforzadas_izquierdo_apoyo_3 | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/058_caderas_reforzadas_izquierdo_apoyo_3.FCStd) | [lámina](pdf/058_caderas_reforzadas_izquierdo_apoyo_3.pdf) |
| ELT-059 | caderas_reforzadas_izquierdo_esparrago_m3 | Comercial y Tornilleria de la variante de cadera, aunque no imprimir | [abrir](freecad/059_caderas_reforzadas_izquierdo_esparrago_m3.FCStd) | [lámina](pdf/059_caderas_reforzadas_izquierdo_esparrago_m3.pdf) |
| ELT-060 | caderas_reforzadas_izquierdo_arandela | Comercial y Tornilleria de la variante de cadera, aunque no imprimir | [abrir](freecad/060_caderas_reforzadas_izquierdo_arandela.FCStd) | [lámina](pdf/060_caderas_reforzadas_izquierdo_arandela.pdf) |
| ELT-061 | caderas_reforzadas_izquierdo_tuerca_m3 | Comercial y Tornilleria de la variante de cadera, aunque no imprimir | [abrir](freecad/061_caderas_reforzadas_izquierdo_tuerca_m3.FCStd) | [lámina](pdf/061_caderas_reforzadas_izquierdo_tuerca_m3.pdf) |
| ELT-062 | caderas_reforzadas_derecho_eje_abs | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/062_caderas_reforzadas_derecho_eje_abs.FCStd) | [lámina](pdf/062_caderas_reforzadas_derecho_eje_abs.pdf) |
| ELT-063 | caderas_reforzadas_derecho_corona | ABS y Variante / pieza de placa y confirmar montaje | [abrir](freecad/063_caderas_reforzadas_derecho_corona.FCStd) | [lámina](pdf/063_caderas_reforzadas_derecho_corona.pdf) |
| ELT-064 | caderas_reforzadas_derecho_adaptador_femur | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/064_caderas_reforzadas_derecho_adaptador_femur.FCStd) | [lámina](pdf/064_caderas_reforzadas_derecho_adaptador_femur.pdf) |
| ELT-065 | caderas_reforzadas_derecho_apoyo_1 | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/065_caderas_reforzadas_derecho_apoyo_1.FCStd) | [lámina](pdf/065_caderas_reforzadas_derecho_apoyo_1.pdf) |
| ELT-066 | caderas_reforzadas_derecho_apoyo_2 | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/066_caderas_reforzadas_derecho_apoyo_2.FCStd) | [lámina](pdf/066_caderas_reforzadas_derecho_apoyo_2.pdf) |
| ELT-067 | caderas_reforzadas_derecho_apoyo_3 | Por confirmar y Variante / pieza de placa y confirmar montaje | [abrir](freecad/067_caderas_reforzadas_derecho_apoyo_3.FCStd) | [lámina](pdf/067_caderas_reforzadas_derecho_apoyo_3.pdf) |
| ELT-068 | caderas_reforzadas_derecho_esparrago_m3 | Comercial y Tornilleria de la variante de cadera, aunque no imprimir | [abrir](freecad/068_caderas_reforzadas_derecho_esparrago_m3.FCStd) | [lámina](pdf/068_caderas_reforzadas_derecho_esparrago_m3.pdf) |
| ELT-069 | caderas_reforzadas_derecho_arandela | Comercial y Tornilleria de la variante de cadera, aunque no imprimir | [abrir](freecad/069_caderas_reforzadas_derecho_arandela.FCStd) | [lámina](pdf/069_caderas_reforzadas_derecho_arandela.pdf) |
| ELT-070 | caderas_reforzadas_derecho_tuerca_m3 | Comercial y Tornilleria de la variante de cadera, aunque no imprimir | [abrir](freecad/070_caderas_reforzadas_derecho_tuerca_m3.FCStd) | [lámina](pdf/070_caderas_reforzadas_derecho_tuerca_m3.pdf) |
| ELT-071 | caderas_corona_plana_izquierdo | ABS y Variante / pieza de placa y confirmar montaje | [abrir](freecad/071_caderas_corona_plana_izquierdo.FCStd) | [lámina](pdf/071_caderas_corona_plana_izquierdo.pdf) |
| ELT-072 | caderas_corona_plana_derecho | ABS y Variante / pieza de placa y confirmar montaje | [abrir](freecad/072_caderas_corona_plana_derecho.FCStd) | [lámina](pdf/072_caderas_corona_plana_derecho.pdf) |
| ELT-073 | front_strut | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/073_front_strut.FCStd) | [lámina](pdf/073_front_strut.pdf) |
| ELT-074 | mpu6050_mount_bossv23_1 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/074_mpu6050_mount_bossv23_1.FCStd) | [lámina](pdf/074_mpu6050_mount_bossv23_1.pdf) |
| ELT-075 | neo_pixel_tabv23_1 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/075_neo_pixel_tabv23_1.FCStd) | [lámina](pdf/075_neo_pixel_tabv23_1.pdf) |
| ELT-076 | pca9685_base_postv25_1 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/076_pca9685_base_postv25_1.FCStd) | [lámina](pdf/076_pca9685_base_postv25_1.pdf) |
| ELT-077 | pi_camera_carrierv27 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/077_pi_camera_carrierv27.FCStd) | [lámina](pdf/077_pi_camera_carrierv27.pdf) |
| ELT-078 | pololu1405_mountv23_1 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/078_pololu1405_mountv23_1.FCStd) | [lámina](pdf/078_pololu1405_mountv23_1.pdf) |
| ELT-079 | pololu1405_wall_spacerv26 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/079_pololu1405_wall_spacerv26.FCStd) | [lámina](pdf/079_pololu1405_wall_spacerv26.pdf) |
| ELT-080 | servobec_cradlev26_1 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/080_servobec_cradlev26_1.FCStd) | [lámina](pdf/080_servobec_cradlev26_1.pdf) |
| ELT-081 | servobec_cradlev26_2 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/081_servobec_cradlev26_2.FCStd) | [lámina](pdf/081_servobec_cradlev26_2.pdf) |
| ELT-082 | servobec_cradlev26_3 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/082_servobec_cradlev26_3.FCStd) | [lámina](pdf/082_servobec_cradlev26_3.pdf) |
| ELT-083 | speaker_cradlev23 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/083_speaker_cradlev23.FCStd) | [lámina](pdf/083_speaker_cradlev23.pdf) |
| ELT-084 | speaker_lid_postv23_1 | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/084_speaker_lid_postv23_1.FCStd) | [lámina](pdf/084_speaker_lid_postv23_1.pdf) |
| ELT-085 | referencia_hip_servo_left_output_link | ABS y Referencia del ensamble y verificar revision fisica | [abrir](freecad/085_referencia_hip_servo_left_output_link.FCStd) | [lámina](pdf/085_referencia_hip_servo_left_output_link.pdf) |
| ELT-086 | referencia_hip_servo_right_output_link | ABS y Referencia del ensamble y verificar revision fisica | [abrir](freecad/086_referencia_hip_servo_right_output_link.FCStd) | [lámina](pdf/086_referencia_hip_servo_right_output_link.pdf) |
| ELT-087 | referencia_hip_motor_pinion_left | PETG y Referencia del ensamble y verificar revision fisica | [abrir](freecad/087_referencia_hip_motor_pinion_left.FCStd) | [lámina](pdf/087_referencia_hip_motor_pinion_left.pdf) |
| ELT-088 | referencia_hip_motor_pinion_right | PETG y Referencia del ensamble y verificar revision fisica | [abrir](freecad/088_referencia_hip_motor_pinion_right.FCStd) | [lámina](pdf/088_referencia_hip_motor_pinion_right.pdf) |
| ELT-089 | engranaje_superior | PETG y Referencia del ensamble y verificar revision fisica | [abrir](freecad/089_engranaje_superior.FCStd) | [lámina](pdf/089_engranaje_superior.pdf) |
| ELT-090 | engranaje_inferior | PETG y Referencia del ensamble y verificar revision fisica | [abrir](freecad/090_engranaje_inferior.FCStd) | [lámina](pdf/090_engranaje_inferior.pdf) |
| ELT-091 | eje_retractil | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/091_eje_retractil.FCStd) | [lámina](pdf/091_eje_retractil.pdf) |
| ELT-092 | geometria_soporte_eje_exterior | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/092_geometria_soporte_eje_exterior.FCStd) | [lámina](pdf/092_geometria_soporte_eje_exterior.pdf) |
| ELT-093 | geometria_soporte_eje_interior | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/093_geometria_soporte_eje_interior.FCStd) | [lámina](pdf/093_geometria_soporte_eje_interior.pdf) |
| ELT-094 | llave_cadera_izquierda | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/094_llave_cadera_izquierda.FCStd) | [lámina](pdf/094_llave_cadera_izquierda.pdf) |
| ELT-095 | llave_cadera_derecha | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/095_llave_cadera_derecha.FCStd) | [lámina](pdf/095_llave_cadera_derecha.pdf) |
| ELT-096 | soporte_nuevo_izquierdo | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/096_soporte_nuevo_izquierdo.FCStd) | [lámina](pdf/096_soporte_nuevo_izquierdo.pdf) |
| ELT-097 | soporte_nuevo_derecho | Por confirmar y Referencia del ensamble y verificar revision fisica | [abrir](freecad/097_soporte_nuevo_derecho.FCStd) | [lámina](pdf/097_soporte_nuevo_derecho.pdf) |
| ELT-098 | raspberry_pi_4b | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/098_raspberry_pi_4b.FCStd) | [lámina](pdf/098_raspberry_pi_4b.pdf) |
| ELT-099 | camara_pi | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/099_camara_pi.FCStd) | [lámina](pdf/099_camara_pi.pdf) |
| ELT-100 | driver_pca9685 | Comercial y Referencia comercial: solo PCB y conectores y pines en el modelo 3D | [abrir](freecad/100_driver_pca9685.FCStd) | [lámina](pdf/100_driver_pca9685.pdf) |
| ELT-101 | imu_mpu6050 | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/101_imu_mpu6050.FCStd) | [lámina](pdf/101_imu_mpu6050.pdf) |
| ELT-102 | altavoz | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/102_altavoz.FCStd) | [lámina](pdf/102_altavoz.pdf) |
| ELT-103 | bola_loca_retractil | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/103_bola_loca_retractil.FCStd) | [lámina](pdf/103_bola_loca_retractil.pdf) |
| ELT-104 | bolas_chasis | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/104_bolas_chasis.FCStd) | [lámina](pdf/104_bolas_chasis.pdf) |
| ELT-105 | servo_parallax | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/105_servo_parallax.FCStd) | [lámina](pdf/105_servo_parallax.pdf) |
| ELT-106 | microservo | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/106_microservo.FCStd) | [lámina](pdf/106_microservo.pdf) |
| ELT-107 | bateria_lipo_1100 | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/107_bateria_lipo_1100.FCStd) | [lámina](pdf/107_bateria_lipo_1100.pdf) |
| ELT-108 | tuerca_tobillo | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/108_tuerca_tobillo.FCStd) | [lámina](pdf/108_tuerca_tobillo.pdf) |
| ELT-109 | tornillo_engranaje_servo | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/109_tornillo_engranaje_servo.FCStd) | [lámina](pdf/109_tornillo_engranaje_servo.pdf) |
| ELT-110 | conector_servo | Comercial y Referencia CAD de componente comprado, aunque no fabricar | [abrir](freecad/110_conector_servo.FCStd) | [lámina](pdf/110_conector_servo.pdf) |

## Regeneración

En este equipo (FreeCAD Snap 1.1), ejecutar `./generar_planos.sh` desde esta carpeta. Para una sola lámina: `./generar_planos.sh ELT-010`. La configuración y la caché del proceso son temporales y se conservan los archivos fuente.

`generar_planos.py` requiere el Python de FreeCAD, con `FreeCAD`, `Part`, `TechDraw` y `PySide6`. Lee el catálogo y busca las fuentes relativas a `Mecatronica_loca/`. No ejecutar con un Python que no tenga estos módulos. Los documentos generados incorporan la geometría y la plantilla, por lo que pueden abrirse sin las fuentes originales. El catálogo y el generador permiten reconstruirlos.

Los PDF se dibujan a partir de las mismas aristas proyectadas por las vistas de TechDraw y las cotas se verifican numéricamente contra el documento nativo. `generar_planos.py ELT-010` regenera una lámina concreta.
