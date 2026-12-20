"""Sistema de Gazebo que sostiene el chasis a la altura del suelo en modo IMU."""
import math
from gz.math7 import Pose3d, Quaterniond, Vector3d
from gz.msgs10.pose_pb2 import Pose
from gz.sim8 import Link, Model
from gz.transport13 import Node


class TwinSupport:
    def configure(self, entity, _sdf, ecm, _events):
        self.model = Model(entity)
        self.base = Link(self.model.canonical_link(ecm))
        self.base.enable_velocity_checks(ecm)
        self.links = [Link(link) for link in self.model.links(ecm)]
        for link in self.links:
            link.enable_bounding_box_checks(ecm)
        self.imu_pose = None
        self.floor_offset = 0.015
        self.node = Node()
        self.node.subscribe(Pose, '/gemelo/soporte', self.on_support)

    def on_support(self, msg):
        q = msg.orientation
        if not any((q.w, q.x, q.y, q.z)):
            self.imu_pose = None
            return
        rotation = Quaterniond(q.w, q.x, q.y, q.z)
        # El origen del URDF está a la altura de los pies; el pivote está en el chasis.
        pivot = Vector3d(0, 0, 0.216)
        p = msg.position
        origin = Vector3d(p.x, p.y, 0) + pivot - rotation.rotate_vector(pivot)
        self.imu_pose = Pose3d(origin, rotation), p.z

    def pre_update(self, info, ecm):
        target = self.imu_pose
        if not info.paused and target is not None:
            pose, height = target
            # Fuerzas de un solo paso: al soltar el soporte se recupera la caída libre.
            for link in self.links:
                inertial = link.world_inertial(ecm)
                if inertial is not None:
                    link.add_world_force(ecm, Vector3d(0, 0, 9.81 * inertial.mass_matrix().mass()))
            velocity = self.base.world_linear_velocity(ecm) or Vector3d()
            angular = self.base.world_angular_velocity(ecm) or Vector3d()
            self.base.add_world_wrench(ecm, velocity * -20.0, angular * -0.5)
            # Conserva la inclinación y desplaza verticalmente hasta apoyar la
            # geometría de colisión más baja, con una holgura mínima para el solver.
            base_pose = self.base.world_pose(ecm)
            boxes = [link.world_axis_aligned_box(ecm) for link in self.links]
            lowest = min((box.min().z() for box in boxes if box is not None
                          and math.isfinite(box.min().z()) and box.min().z() < 1e6), default=None)
            if base_pose is not None and lowest is not None:
                self.floor_offset = base_pose.pos().z() - lowest + 0.004
            pos = pose.pos()
            origin = Vector3d(pos.x(), pos.y(), self.floor_offset + height)
            self.model.set_world_pose_cmd(ecm, Pose3d(origin, pose.rot()))


def get_system():
    return TwinSupport()
