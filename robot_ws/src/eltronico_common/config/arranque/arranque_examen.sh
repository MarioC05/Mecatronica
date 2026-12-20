#!/bin/bash
# Arranque del modo examen al encender la Pi (19/12/2026). Lo lanza eltronico-examen.service (en el HOST).
# Entra en el contenedor ROS 2 y ejecuta examen.launch.py. Registro: journalctl -u eltronico-examen -f
CONTENEDOR=ros2_jazzy_container
set -u
for intento in $(seq 1 60); do                      # esperar a docker y al contenedor
    docker start "$CONTENEDOR" >/dev/null 2>&1 && break
    sleep 2
done
exec docker exec "$CONTENEDOR" bash -lc '
    source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
    export ROS_DOMAIN_ID=67 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    cd ~/ros2_ws && exec ros2 launch eltronico_common examen.launch.py'
