# Simulaciones anteriores archivadas el 20/12/2026

- `sim_pie_ws/` conserva la simulación C++ independiente y eltronico_climb. Tiene su propio paquete eltronico y modelo distinto. No cargar con el sim_ws activo.
- `eltronico_sim_anterior/` conserva el paquete anterior sustituido por la revisión reciente en sim_ws/src/eltronico_sim.
- `overlay_compilado_anterior/` conserva build, install y log del antiguo overlay de entrega. Sus rutas pueden haber quedado obsoletas tras moverlos. No cargar sus setup.bash. Los fuentes activos se trasladaron a sim_ws.

COLCON_IGNORE impide descubrir estos paquetes al compilar desde carpetas superiores. Para estudiar una variante histórica, copiar su workspace a un directorio independiente y reconstruirlo.
