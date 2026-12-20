#!/usr/bin/env python3
"""Dynamic Eltronico v4 teleop adapted from the previous stair controller.

CAD meshes are rendered as visuals. Compact link collision shapes in the URDF
are the simulation approximation; all motion has gravity, contact, self-
collision and 3:1 gear constraints enabled.

GUI mode is interactive. `--direct` runs the same walk controller headless and
writes a JSON report, which is useful for repeatable controller iterations.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import queue
import random
import sys
import threading
import time
from pathlib import Path

import pybullet as p
import pybullet_data
from control_viabilidad import Envelope, LIMIT
from auditoria_apoyos import measure as audit_physics, release_margin

ROOT = Path(__file__).resolve().parent
URDF = ROOT / "eltronico.urdf"
STAIRS = ROOT / "escaleras.csv"
DT = 1.0 / 240.0
OUTPUTS = ("hip_left", "knee_left", "hip_right", "knee_right", "front_pitch")
LEG_OUTPUTS = OUTPUTS[:4]
EFFORT = {"hip_left": 0.40, "hip_right": 0.40,
          "knee_left": 0.30, "knee_right": 0.30, "front_pitch": 0.18}
OUT_SPEED = math.radians(30.0)  # conservative versus the servo's 3:1 output limit


class ComplementaryIMU:
    """Deterministic MPU6050-like gyro/accelerometer estimator for PyBullet."""
    def __init__(self, robot: int, client: int, dt: float):
        self.robot = robot
        self.client = client
        self.dt = dt
        self.alpha = 0.985
        self.rng = random.Random(0x6050)
        _, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
        self.roll, self.pitch, _ = p.getEulerFromQuaternion(quat)
        self.yaw = 0.0  # yaw is relative: the MPU6050 has no magnetometer
        self.prev_velocity = p.getBaseVelocity(robot, physicsClientId=client)[0]
        self.gyro_bias = (0.0, 0.0, 0.0)  # zero-bias sensor model; measurement noise is simulated
        self.filtered_rates = (0.0, 0.0, 0.0)

    def update(self) -> tuple[float, float, float, tuple[float, float, float]]:
        _, quat = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        velocity, omega_world = p.getBaseVelocity(self.robot, physicsClientId=self.client)
        rot = p.getMatrixFromQuaternion(quat)
        # Specific force: a_world - gravity, transformed into sensor/body axes.
        acc_world = tuple((velocity[i] - self.prev_velocity[i]) / self.dt for i in range(3))
        self.prev_velocity = velocity
        specific_world = (acc_world[0], acc_world[1], acc_world[2] + 9.81)
        accel_body = tuple(sum(rot[3 * r + c] * specific_world[r] for r in range(3))
                           for c in range(3))
        gyro_body = tuple(sum(rot[3 * r + c] * omega_world[r] for r in range(3))
                          - self.gyro_bias[c] + self.rng.gauss(0.0, 0.0015)
                          for c in range(3))
        accel_body = tuple(v + self.rng.gauss(0.0, 0.025) for v in accel_body)
        roll_acc = math.atan2(accel_body[1], accel_body[2])
        pitch_acc = math.atan2(-accel_body[0], math.hypot(accel_body[1], accel_body[2]))
        self.roll = self.alpha * (self.roll + gyro_body[0] * self.dt) + (1 - self.alpha) * roll_acc
        self.pitch = self.alpha * (self.pitch + gyro_body[1] * self.dt) + (1 - self.alpha) * pitch_acc
        self.yaw += gyro_body[2] * self.dt  # MPU6050 has no absolute yaw reference
        self.filtered_rates = gyro_body
        return self.roll, self.pitch, self.yaw, gyro_body


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def build_scene(gui: bool, stairs_enabled: bool, rear_friction: float,
                initial_yaw_deg: float = 0.0):
    if not URDF.is_file():
        raise FileNotFoundError(f"No se encuentra el URDF: {URDF}")
    if stairs_enabled and not STAIRS.is_file():
        raise FileNotFoundError(f"No se encuentra el CSV de escaleras: {STAIRS}")

    client = p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client)
    p.setTimeStep(DT, physicsClientId=client)
    p.setGravity(0, 0, -9.81, physicsClientId=client)
    p.setPhysicsEngineParameter(numSolverIterations=120, erp=0.2, contactERP=0.15,
                                physicsClientId=client)
    plane = p.createCollisionShape(p.GEOM_PLANE, planeNormal=(0, 0, 1), physicsClientId=client)
    ground = p.createMultiBody(0, plane, physicsClientId=client)
    p.changeDynamics(ground, -1, lateralFriction=0.8, physicsClientId=client)
    steps = []
    if stairs_enabled:
        previous_x = 0.0
        with STAIRS.open(newline="") as stream:
            for row in csv.DictReader(stream):
                x = float(row["x_acum_mm"]) * 0.001
                h = float(row["z_acum_mm"]) * 0.001
                length = x - previous_x
                width = float(row["ancho_mm"]) * .001
                bevel = float(row["chaflan_mm"]) * .001
                section = [(0, 0), (length, 0), (length, h), (bevel, h), (0, h-bevel)]
                vertices = [(px, y, z) for y in (-width/2, width/2) for px, z in section]
                triangles = [0, 1, 2, 0, 2, 3, 0, 3, 4, 5, 7, 6, 5, 8, 7, 5, 9, 8]
                for i in range(5):
                    j = (i + 1) % 5
                    triangles.extend([i, i+5, j+5, i, j+5, j])
                collision = p.createCollisionShape(p.GEOM_MESH, vertices=vertices, physicsClientId=client)
                visual = p.createVisualShape(p.GEOM_MESH, vertices=vertices, indices=triangles,
                                             rgbaColor=(.66, .68, .72, 1), physicsClientId=client)
                body = p.createMultiBody(0, collision, visual, basePosition=(previous_x, 0, 0),
                                         physicsClientId=client)
                p.changeDynamics(body, -1, lateralFriction=.8, collisionMargin=0,
                                 physicsClientId=client)
                steps.append(body)
                previous_x = x

    flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT
    yaw_q = p.getQuaternionFromEuler((0, 0, math.radians(initial_yaw_deg)))
    robot = p.loadURDF(str(URDF), basePosition=(-0.262, 0, 0), baseOrientation=yaw_q,
                       useFixedBase=False, flags=flags, physicsClientId=client)
    joints: dict[str, int] = {}
    links = {-1: "base"}
    for idx in range(p.getNumJoints(robot, physicsClientId=client)):
        info = p.getJointInfo(robot, idx, physicsClientId=client)
        joints[info[1].decode()] = idx
        links[idx] = info[12].decode()

    required_joints = set(OUTPUTS) | {"motor_" + name for name in LEG_OUTPUTS} | {
        "caster_left_roll", "caster_right_roll"
    }
    required_links = {"shin_left", "shin_right", "front_leg", "caster_left", "caster_right"}
    missing_joints = sorted(required_joints - joints.keys())
    missing_links = sorted(required_links - set(links.values()))
    if missing_joints or missing_links:
        raise ValueError(
            "El URDF no coincide con los nombres esperados por el controlador. "
            f"Articulaciones ausentes: {missing_joints}; enlaces ausentes: {missing_links}. "
            "Revisa el CAD exportado antes de activar los motores."
        )

    for idx in range(-1, p.getNumJoints(robot, physicsClientId=client)):
        p.changeDynamics(robot, idx, lateralFriction=0.65, linearDamping=0.06,
                         angularDamping=0.10, spinningFriction=0.001,
                         rollingFriction=0.001, physicsClientId=client)
    for name, mu in (("shin_left", rear_friction), ("shin_right", rear_friction),
                     ("front_leg", 0.30), ("caster_left", 0.35), ("caster_right", 0.35)):
        idx = next(i for i, n in links.items() if n == name)
        p.changeDynamics(robot, idx, lateralFriction=mu, spinningFriction=0.001,
                         rollingFriction=0.001, physicsClientId=client)

    # Gear ratio 3:1 couples the motor pinion joints to each leg output gear.
    # The output-side controller below is torque-capped and speed-limited.
    for name in LEG_OUTPUTS:
        motor = joints["motor_" + name]
        output = joints[name]
        for idx in (motor, output):
            p.setJointMotorControl2(robot, idx, p.VELOCITY_CONTROL,
                                    targetVelocity=0, force=0, physicsClientId=client)
        gear = p.createConstraint(robot, motor, robot, output, p.JOINT_GEAR,
                                  jointAxis=(0, 1, 0), parentFramePosition=(0, 0, 0),
                                  childFramePosition=(0, 0, 0), physicsClientId=client)
        p.changeConstraint(gear, gearRatio=3.0, maxForce=1000, erp=0.2,
                           physicsClientId=client)

    for name in OUTPUTS:
        p.setJointMotorControl2(robot, joints[name], p.VELOCITY_CONTROL,
                                targetVelocity=0, force=0, physicsClientId=client)
    for name, angle in (("hip_left", 0), ("knee_left", 0), ("hip_right", 0),
                        ("knee_right", 0), ("front_pitch", 0)):
        p.resetJointState(robot, joints[name], angle, targetVelocity=0, physicsClientId=client)
    for name in ("caster_left_roll", "caster_right_roll"):
        p.setJointMotorControl2(robot, joints[name], p.VELOCITY_CONTROL,
                                targetVelocity=0, force=0, physicsClientId=client)

    front = max(p.getAABB(robot, idx, physicsClientId=client)[1][0] for idx in links)
    position, orientation = p.getBasePositionAndOrientation(robot, physicsClientId=client)
    p.resetBasePositionAndOrientation(robot, (position[0] - .20 - front, position[1], position[2]),
                                      orientation, physicsClientId=client)

    if gui:
        p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1, physicsClientId=client)
        p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1, physicsClientId=client)
        # Deliberately fixed: leave camera motion to the operator.
        p.resetDebugVisualizerCamera(1.05, 53, -20, (0.02, 0, 0.19), physicsClientId=client)
        p.addUserDebugText("Eltronico v4 · dinámica · engranes 3:1 · IMU simulada · cámara libre",
                           (0.0, 0, 0.48), textColorRGB=(0.04, 0.10, 0.17),
                           textSize=1.0, lifeTime=0, physicsClientId=client)
    return client, robot, joints, links, ground, steps


class Controller:
    def __init__(self, client: int, robot: int, joints: dict[str, int], links: dict[int, str],
                 ground: int, steps: list[int], joint_speed_deg: float = 30.0,
                 yaw_kp: float = 5.0, yaw_kd: float = 0.5,
                 max_steer: float = 0.35, gait_scale: float = 0.6,
                 gait_period: float = 3.0, gait_phase: float = 0.92):
        self.client, self.robot, self.joints, self.links = client, robot, joints, links
        self.ground, self.steps = ground, steps
        self.pi_guard_link = next((idx for idx, name in links.items()
                                   if name == "pi_collision_guard"), None)
        self.envelope = Envelope(URDF, {name: idx for idx, name in links.items()})
        self.envelope_peak = [0.0, 0.0, 0.0]
        self.envelope_fault: str | None = None
        self.imu = ComplementaryIMU(robot, client, DT)
        self.heading_reference = 0.0
        self.joint_speed = min(math.radians(joint_speed_deg), OUT_SPEED)
        self.control_period = 0.02  # update servo references at 50 Hz (PCA9685/RC-servo scale)
        self.control_accum = 0.0
        self.yaw_kp = yaw_kp
        self.yaw_kd = yaw_kd
        self.max_steer = max_steer
        self.gait_scale = gait_scale
        self.approach_gait_scale = gait_scale
        self.folded_pair_gait = False
        self.gait_period = gait_period
        self.stair_gait_period = 2.0 * gait_period
        self.current_gait_period = gait_period
        self.brake_distance_m = 0.06
        self.slow_mode = False
        self.gait_cycles = 0.0
        self.hip_amp_deg = 12.0
        self.knee_amp_deg = 16.0
        self.gui_parameters = {}
        self.gui_label_id = -1
        self.display_speed_mm_s = None
        self.gait_phase = gait_phase % 1.0
        self.walking: dict | None = None
        self.sim_time = 0.0
        self.walk_elapsed = 0.0
        self.walk_distance = 0.0
        self.walk_start_pos: tuple[float, float, float] | None = None
        self.walk_start_yaw = 0.0
        self.walk_phase_elapsed = 0.0
        self.walk_phase_start = 0.0
        self.active_distance = 0.0
        self.active_elapsed = 0.0
        self.max_yaw_error = 0.0
        self.last_walk_print = 0.0
        self.max_tilt = 0.0
        self.last_stop_reason: str | None = None
        self.motor_step_clearance_mm: float | None = None
        # Parar antes del contacto de las patas con la contrahuella, dejando
        # un margen de 10 mm para la respuesta del control y los contactos.
        self.motor_trigger_m = 0.010
        self.fault: str | None = None
        self.realtime = False
        self.initial_pos = p.getBasePositionAndOrientation(robot, physicsClientId=client)[0]
        self.hold_pose()

    def create_gui_sliders(self) -> None:
        """Gait tuning controls in the PyBullet GUI (angles are in degrees)."""
        specs = (
            ("period_approach", "Periodo aproximacion [s]", 1.0, 10.0, self.gait_period),
            ("period_stair", "Periodo cerca escalon [s]", 1.0, 12.0, self.stair_gait_period),
            ("brake_mm", "Frenar a [mm]", 20.0, 150.0, 60.0),
            ("scale", "Gait: amplitud [0..1]", 0.1, 1.0, self.approach_gait_scale),
            ("phase", "Gait: fase inicial", 0.0, 0.99, self.gait_phase),
            ("hip_deg", "Cadera: amplitud [deg]", 2.0, 25.0, self.hip_amp_deg),
            ("knee_deg", "Rodilla: amplitud [deg]", 2.0, 30.0, self.knee_amp_deg),
            ("joint_deg_s", "Articulaciones max [deg/s]", 1.0, 30.0, math.degrees(self.joint_speed)),
        )
        for key, label, minimum, maximum, default in specs:
            self.gui_parameters[key] = p.addUserDebugParameter(
                label, minimum, maximum, default, physicsClientId=self.client)

    def read_gui_sliders(self) -> None:
        if not self.gui_parameters:
            return
        values = {key: p.readUserDebugParameter(idx, physicsClientId=self.client)
                  for key, idx in self.gui_parameters.items()}
        self.gait_period = max(1.0, values["period_approach"])
        self.stair_gait_period = max(1.0, values["period_stair"])
        self.brake_distance_m = values["brake_mm"] / 1000.0
        self.approach_gait_scale = values["scale"]
        if not self.folded_pair_gait:
            self.gait_scale = self.approach_gait_scale
        self.gait_phase = values["phase"]
        self.hip_amp_deg = values["hip_deg"]
        self.knee_amp_deg = values["knee_deg"]
        self.joint_speed = min(math.radians(values["joint_deg_s"]), OUT_SPEED)

    def update_approach_period(self) -> None:
        """Select a slower gait before the robot reaches the first stair edge."""
        if self.steps and not self.slow_mode:
            edge = p.getAABB(self.steps[0], physicsClientId=self.client)[0][0]
            front = max(p.getAABB(self.robot, idx, physicsClientId=self.client)[1][0]
                        for idx in self.links)
            if front >= edge - self.brake_distance_m:
                self.slow_mode = True
                print(f"Zona de escalon: marcha lenta, periodo {self.stair_gait_period:.2f} s", flush=True)
        self.current_gait_period = (self.stair_gait_period if self.slow_mode
                                    else self.gait_period)

    def show_gui_status(self) -> None:
        """Display measured forward speed alongside the selected gait mode."""
        velocity, _ = p.getBaseVelocity(self.robot, physicsClientId=self.client)
        _, orientation = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        yaw = p.getEulerFromQuaternion(orientation)[2]
        forward_mm_s = 1000.0 * (velocity[0] * math.cos(yaw) + velocity[1] * math.sin(yaw))
        if self.display_speed_mm_s is None:
            self.display_speed_mm_s = forward_mm_s
        else:
            self.display_speed_mm_s = 0.2 * forward_mm_s + 0.8 * self.display_speed_mm_s
        stage = "ESCALON: LENTO" if self.slow_mode else "APROXIMACION"
        label = (f"{stage}  |  v filtrada: {self.display_speed_mm_s:+.1f} mm/s  |  "
                 f"periodo: {self.current_gait_period:.2f} s")
        if self.fault:
            label += f"  |  FALLO: {self.fault[:45]}"
        self.gui_label_id = p.addUserDebugText(
            label, (0, 0, 0.30), textColorRGB=(0.1, 0.15, 0.2), textSize=1.0,
            replaceItemUniqueId=self.gui_label_id,
            parentObjectUniqueId=self.robot, parentLinkIndex=-1,
            physicsClientId=self.client)

    def targets(self, targets: dict[str, float], speed: float | None = None) -> None:
        max_velocity = self.joint_speed if speed is None else min(speed, OUT_SPEED)
        for name, target in targets.items():
            p.setJointMotorControl2(self.robot, self.joints[name], p.POSITION_CONTROL,
                                    targetPosition=target, force=EFFORT[name],
                                    positionGain=0.10, velocityGain=1.0,
                                    maxVelocity=max_velocity, physicsClientId=self.client)

    def hold_pose(self) -> None:
        self.targets({name: p.getJointState(self.robot, self.joints[name],
                                             physicsClientId=self.client)[0]
                      for name in OUTPUTS})

    def tick(self) -> None:
        """One 240 Hz physics step, with the actuator loop updated at 50 Hz."""
        self.imu.update()
        self.control_accum += DT
        if self.control_accum >= self.control_period:
            self.control_accum -= self.control_period
            self.update_walk()
        p.stepSimulation(physicsClientId=self.client)
        _, _, dims = self.envelope.measure(self.robot, self.client)
        self.envelope_dims = dims
        excess = dims - LIMIT
        if max(excess) > 1e-6:
            measured = [round(float(d) * 1000.0, 2) for d in dims]
            self.envelope_fault = f"envolvente medida: {measured} mm supera 250 mm"
            self.fault = self.envelope_fault
            if self.walking is not None:
                self.request_stop("límite de envolvente 25 cm")
            self.hold_pose()
        self.envelope_peak = [max(a, float(b)) for a, b in zip(self.envelope_peak, dims)]
        self.sim_time += DT
        if self.fault is None:
            audit = audit_physics(self, with_geometry=False)
            front_retracted = (self.folded_pair_gait and
                               p.getJointState(self.robot, self.joints["front_pitch"],
                                               physicsClientId=self.client)[0] >= math.radians(80))
            forbidden = [c for c in audit['forbidden_contacts']
                         if not (front_retracted and c['link'] == "front_leg")]
            impacts = forbidden + audit['self_contacts']
            impacts = [c for c in impacts if c['normal_force_n'] > .2]
            if impacts:
                self.last_contact_violation = impacts
                self.fault = "contacto no permitido: " + ", ".join(sorted({c['link'] for c in impacts}))
                if self.walking is not None:
                    self.request_stop(self.fault)
                self.hold_pose()

    def state(self) -> dict:
        pos, quat = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        _, _, dims = self.envelope.measure(self.robot, self.client)
        rpy_truth = p.getEulerFromQuaternion(quat)
        roll, pitch, yaw = self.imu.roll, self.imu.pitch, self.imu.yaw
        rates = self.imu.filtered_rates
        supports = set()
        for contact in p.getContactPoints(bodyA=self.robot, physicsClientId=self.client):
            if contact[9] < 0.05:
                continue
            if contact[2] == self.ground:
                supports.add(self.links.get(contact[3], "base"))
            elif contact[2] in self.steps:
                supports.add(self.links.get(contact[3], "base") + ":peldaño")
        q = {name: round(math.degrees(p.getJointState(self.robot, self.joints[name],
                                                     physicsClientId=self.client)[0]), 1)
             for name in OUTPUTS}
        return {"base_xyz_m": [round(v, 4) for v in pos],
                "envolvente_mm": [round(float(v) * 1000.0, 2) for v in dims],
                "limite_envolvente_mm": 250.0,
                "imu_rpy_deg": [round(math.degrees(v), 2) for v in (roll, pitch, yaw)],
                "truth_rpy_deg": [round(math.degrees(v), 2) for v in rpy_truth],
                "imu_rate_dps": [round(math.degrees(v), 1) for v in rates],
                "joints_deg": q, "contacts": sorted(supports), "fault": self.fault,
                "last_contact_violation": getattr(self, "last_contact_violation", [])}

    def start_walk(self, seconds: float | None = None) -> None:
        if self.fault:
            print(f"Marcha no iniciada: {self.fault}", flush=True)
            return
        self.walk_entry_targets = {n: p.getJointState(self.robot, self.joints[n], physicsClientId=self.client)[0] for n in LEG_OUTPUTS}
        folded = p.getJointState(self.robot, self.joints["front_pitch"],
                                 physicsClientId=self.client)[0] > math.radians(80)
        self.folded_pair_gait = bool(self.steps and folded)
        self.gait_scale = 0.45 if self.folded_pair_gait else self.approach_gait_scale
        yaw = self.heading_reference
        self.walk_start_yaw = yaw
        self.walk_phase_start = self.walk_phase_elapsed
        self.walking = {"start": self.sim_time, "duration": seconds, "stop": None,
                        "yaw_ref": yaw, "pitch_ref": self.imu.pitch, "roll_ref": self.imu.roll,
                        "stop_targets": None, "stop_reason": None}
        pos = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)[0]
        self.walk_start_pos = pos
        self.walk_distance = 0.0
        self.active_distance = 0.0
        self.active_elapsed = 0.0
        self.max_yaw_error = 0.0
        self.max_tilt = 0.0
        self.caster_stair_dwell = 0.0
        self.last_stop_reason = None
        self.motor_step_clearance_mm = None
        self.fault = None
        print(f"Marcha con rumbo cerrado iniciada: "
              f"ciclo aproximacion {self.gait_period:.1f} s, "
              f"ciclo escalon {self.stair_gait_period:.1f} s, fase {self.gait_phase:.2f}, "
              "corrección diferencial de rumbo con IMU. "
              + ("hasta ‘parar’" if seconds is None else f"duración {seconds:g} s"), flush=True)

    def request_stop(self, reason: str = "parada manual") -> None:
        if self.walking is None:
            print("La marcha no está activa.", flush=True)
            return
        if self.walking["stop"] is None:
            self.walking["stop"] = self.sim_time
            self.walking["stop_reason"] = reason
            self.active_elapsed = max(0.0, self.sim_time - self.walking["start"])
            self.walk_phase_elapsed = self.walk_phase_start + self.active_elapsed
            pos = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)[0]
            start = self.walk_start_pos or pos
            self.active_distance = pos[0] - start[0]
            self.walking["stop_targets"] = {
                n: p.getJointState(self.robot, self.joints[n], physicsClientId=self.client)[0]
                for n in OUTPUTS}
            print(f"Parada solicitada ({reason}): conservar la postura medida para no deshacer el paso.", flush=True)

    def knee_motor_near_riser(self, clearance_m: float = 0.006) -> float | None:
        """Clearance from the actual knee motor collision box to the riser."""
        if not self.steps:
            return None
        best = None
        for side in ("left", "right"):
            link = next((idx for idx, name in self.links.items() if name == "thigh_" + side), None)
            if link is None:
                continue
            link_state = p.getLinkState(self.robot, link, physicsClientId=self.client)
            origin, rotation = link_state[4], link_state[5]
            inv_origin, inv_rotation = p.invertTransform(origin, rotation)
            motor_y = -.0456 if side == "left" else .0456
            for stair in self.steps[:1]:
                for cp in p.getClosestPoints(self.robot, stair, distance=clearance_m,
                                             linkIndexA=link, physicsClientId=self.client):
                    local, _ = p.multiplyTransforms(inv_origin, inv_rotation, cp[5], (0, 0, 0, 1))
                    if (0.012 <= local[0] <= .055 and
                            abs(local[1] - motor_y) <= .020 and
                            -.084 <= local[2] <= -.060 and
                            cp[7][0] < -.65):
                        best = cp[8] if best is None else min(best, cp[8])
        return best

    def rear_legs_near_riser(self, clearance_m: float = 0.030) -> float | None:
        """Distancia de las patas a la contrahuella, sin usar waypoints."""
        if not self.steps:
            return None
        first_step = self.steps[0]
        aabb = p.getAABB(first_step, physicsClientId=self.client)
        edge, top = aabb[0][0], aabb[1][2]
        best = None
        for link, name in self.links.items():
            if name not in ("shin_left", "shin_right", "thigh_left", "thigh_right"):
                continue
            contacts = p.getClosestPoints(self.robot, first_step, distance=clearance_m,
                                          linkIndexA=link, physicsClientId=self.client)
            for contact in contacts:
                px, _, pz = contact[6]  # Punto más próximo del escalón
                # Evitar confundir la huella horizontal con la contrahuella.
                if not (edge - .004 <= px <= edge + .035 and .005 <= pz <= top - .004):
                    continue
                dist = contact[8]
                best = dist if best is None else min(best, dist)
        return best

    def caster_indices(self) -> dict[str, int]:
        """Devuelve los enlaces de las dos ruedas del torso."""
        return {name: idx for idx, name in self.links.items()
                if name in ("caster_left", "caster_right")}

    def caster_contacts(self) -> set[str]:
        """Obtiene las ruedas con contacto vertical real sobre el primer peldaño."""
        supported = set()
        if not self.steps:
            return supported
        top = p.getAABB(self.steps[0], physicsClientId=self.client)[1][2]
        for contact in p.getContactPoints(bodyA=self.robot, physicsClientId=self.client):
            name = self.links.get(contact[3])
            if (contact[2] == self.steps[0]
                    and name in ("caster_left", "caster_right")
                    and contact[9] > 0.05
                    and contact[7][2] > 0.8
                    and contact[5][2] >= top - 0.004):
                supported.add(name)
        return supported

    def caster_heights_mm(self) -> dict[str, float]:
        """Distancia vertical aproximada entre cada rueda y la huella en mm."""
        if not self.steps:
            return {}
        top = p.getAABB(self.steps[0], physicsClientId=self.client)[1][2]
        return {name: round((p.getAABB(self.robot, idx, physicsClientId=self.client)[0][2] - top) * 1000, 1)
                for name, idx in self.caster_indices().items()}

    def casters_over_tread(self) -> bool:
        """Comprueba que ambas ruedas están suficientemente dentro de la huella.

        A diferencia de comprobar solo el centro, se comprueba la proyección
        de su geometría de colisión. Deja un pequeño margen respecto al borde
        para que una rueda no caiga junto a la contrahuella durante el repliegue.
        """
        if not self.steps:
            return False
        bounds = p.getAABB(self.steps[0], physicsClientId=self.client)
        edge, right_end = bounds[0][0], bounds[1][0]
        y_min, y_max = bounds[0][1], bounds[1][1]
        top = bounds[1][2]
        wheels = self.caster_indices()
        if set(wheels) != {"caster_left", "caster_right"}:
            return False
        margin = 0.003  # 3 mm de margen geométrico, ajustable con el CAD.
        for idx in wheels.values():
            low, high = p.getAABB(self.robot, idx, physicsClientId=self.client)
            if not (low[0] > edge + margin and high[0] < right_end - margin
                    and low[1] > y_min + margin and high[1] < y_max - margin
                    and high[2] > top):
                return False
        return True

    def report_caster_contacts(self) -> None:
        """Muestra el apoyo real y la altura aproximada de cada rueda."""
        supported = self.caster_contacts()
        heights = self.caster_heights_mm()
        print("Ruedas dentro de la huella por geometría: "
              f"{'sí' if self.casters_over_tread() else 'no'}; "
              f"apoyos verticales: {', '.join(sorted(supported)) or 'ninguno'}; "
              f"altura sobre huella (AABB): {heights} mm.", flush=True)

    def both_casters_on_step(self) -> bool:
        """Require real, upward contact from both torso casters before lifting."""
        supported = set()
        for contact in p.getContactPoints(bodyA=self.robot, physicsClientId=self.client):
            name = self.links.get(contact[3])
            top = (p.getAABB(contact[2], physicsClientId=self.client)[1][2]
                   if contact[2] in self.steps else -math.inf)
            if (contact[2] in self.steps and name in ("caster_left", "caster_right")
                    and contact[7][2] > 0.98 and contact[5][2] >= top - .002
                    and contact[9] > 0.05):
                supported.add(name)
        return supported == {"caster_left", "caster_right"}

    @staticmethod
    def gait(t: float, left_scale: float = 1.0, right_scale: float = 1.0,
             amplitude_scale: float = 1.0, period: float = 3.2,
             phase_origin: float = 0.81,
             right_phase_offset: float = 0.5,
             hip_amp_deg: float = 12.0, knee_amp_deg: float = 16.0) -> dict[str, float]:
        hip_amp = math.radians(hip_amp_deg) * amplitude_scale
        knee_amp = math.radians(knee_amp_deg) * amplitude_scale
        stance = 0.62
        result: dict[str, float] = {}
        for side, offset, side_scale in (("left", 0.0, left_scale),
                                         ("right", right_phase_offset, right_scale)):
            phase = (t / period + offset + phase_origin) % 1.0
            if phase < stance:
                u = phase / stance
                hip = hip_amp * math.cos(math.pi * u)
                knee = 0.0
            else:
                u = (phase - stance) / (1.0 - stance)
                hip = -hip_amp * math.cos(math.pi * u)
                knee = knee_amp * math.sin(math.pi * u)
            result["hip_" + side] = hip * side_scale - math.radians(10.0) * min(1.0, (left_scale + right_scale) / 2)
            result["knee_" + side] = knee
        return result

    def update_walk(self) -> None:
        if self.walking is None:
            return
        now = self.sim_time
        elapsed = now - self.walking["start"]
        self.walk_elapsed = elapsed
        if (self.walking["duration"] is not None and elapsed >= self.walking["duration"]
                and self.walking["stop"] is None):
            self.request_stop("duración solicitada cumplida")

        if (self.steps and not getattr(self, "ignore_caster_gate", False)
                and self.walking["stop"] is None
                and p.getJointState(self.robot, self.joints["front_pitch"], physicsClientId=self.client)[0] < math.radians(20)):
            yaw_error = wrap(self.imu.yaw - self.heading_reference)
            ready = self.casters_over_tread() and abs(yaw_error) < math.radians(7.0)
            self.caster_stair_dwell = self.caster_stair_dwell + self.control_period if ready else 0.0
            if self.caster_stair_dwell >= .08:
                self.request_stop("ruedas del torso situadas sobre la huella; apoyo pendiente de verificar")

        if (self.steps and self.walking["stop"] is None and
                p.getJointState(self.robot, self.joints["front_pitch"],
                                physicsClientId=self.client)[0] > math.radians(80)):
            motor_clearance = self.knee_motor_near_riser(self.motor_trigger_m)
            leg_clearance = self.rear_legs_near_riser(self.motor_trigger_m)
            distances = [d for d in (motor_clearance, leg_clearance) if d is not None]
            if distances:
                self.motor_step_clearance_mm = round(min(distances) * 1000, 2)
                self.request_stop("patas próximas a la contrahuella; preparar subida")

        roll, pitch, yaw = self.imu.roll, self.imu.pitch, self.imu.yaw
        wx, wy, wz = self.imu.filtered_rates
        tilt = max(abs(wrap(roll - self.walking["roll_ref"])),
                   abs(wrap(pitch - self.walking["pitch_ref"])))
        self.max_tilt = max(self.max_tilt, math.degrees(tilt))
        if tilt > math.radians(12.0) and self.walking["stop"] is None:
            self.request_stop("límite de inclinación IMU de 12°")
            self.fault = "inclinación IMU >12°"
            print("Marcha detenida por inclinación IMU >12°; revisa apoyos.", flush=True)

        if self.walking["stop"] is None:
            self.update_approach_period()
            # Advance accumulated phase instead of recomputing t / period.
            # This avoids sudden angle jumps when a slider changes the period.
            self.gait_cycles += self.control_period / self.current_gait_period
            ramp = min(1.0, elapsed / 2.0)
            # Differential stride length, not a constant joint offset: this
            # gives a small steering correction while preserving the support arc.
            yaw_error = wrap(yaw - self.walking["yaw_ref"])
            self.max_yaw_error = max(self.max_yaw_error, abs(yaw_error))
            steer = clamp(-self.yaw_kp * yaw_error - self.yaw_kd * wz,
                          -self.max_steer, self.max_steer)
            if self.folded_pair_gait:
                left_scale, right_scale = 1.0 + steer, 1.0 - steer
                paired = self.gait(self.gait_cycles,
                                   left_scale, left_scale, self.gait_scale,
                                   1.0, self.gait_phase, 0.0,
                                   self.hip_amp_deg, self.knee_amp_deg)
                targets = {"hip_left": paired["hip_left"],
                           "knee_left": paired["knee_left"],
                           "hip_right": paired["hip_left"] * right_scale / left_scale,
                           "knee_right": paired["knee_left"] * right_scale / left_scale}
            else:
                targets = self.gait(self.gait_cycles, 1.0 + steer,
                                    1.0 - steer, self.gait_scale,
                                    1.0, self.gait_phase, 0.5,
                                    self.hip_amp_deg, self.knee_amp_deg)
            blend = ramp ** 3 * (10 - 15 * ramp + 6 * ramp ** 2)
            targets = {name: self.walk_entry_targets[name] + blend * wrap(target - self.walk_entry_targets[name])
                       for name, target in targets.items()}
        else:
            # Hold the current joint pose while the body settles. Fading joint
            # targets to zero can reverse the last step and pull the robot away
            # from a stair edge exactly when it is trying to transfer support.
            targets = self.walking["stop_targets"]

        self.targets(targets)
        pos = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)[0]
        if self.walk_start_pos is not None:
            self.walk_distance = pos[0] - self.walk_start_pos[0]
        if now - self.last_walk_print > 2.0:
            print(f"marcha t={elapsed:.1f}s dx={self.walk_distance*1000:+.1f} mm "
                  f"yaw={math.degrees(wrap(yaw-self.walking['yaw_ref'])):+.1f}° "
                  f"tilt={math.degrees(tilt):.1f}° pico={self.max_tilt:.1f}°",
                  flush=True)
            self.last_walk_print = now
        if self.walking["stop"] is not None and now - self.walking["stop"] >= 0.5:
            self.hold_pose()
            print(f"Marcha parada: {self.walk_distance*1000:+.1f} mm en {elapsed:.1f}s, "
                  f"inclinación pico {self.max_tilt:.1f}°; motivo: "
                  f"{self.walking['stop_reason']}.", flush=True)
            self.last_stop_reason = self.walking["stop_reason"]
            self.walking = None

    def move_joint(self, name: str, target_deg: float, seconds: float | None = None) -> bool:
        if name not in OUTPUTS:
            print("Articulaciones: " + ", ".join(OUTPUTS), flush=True)
            return False
        if self.fault:
            print(f"Movimiento no iniciado: {self.fault}", flush=True)
            return False
        if self.walking is not None:
            print("Detén la marcha antes de mover una articulación manualmente.", flush=True)
            return False
        start = p.getJointState(self.robot, self.joints[name], physicsClientId=self.client)[0]
        # V50's front joint used 0°=retracted/90°=deployed; V4's joint is
        # reversed, with 0° deployed and 90° retracted. Preserve command names.
        joint_target_deg = 90.0 - target_deg if name == "front_pitch" else target_deg
        target = math.radians(joint_target_deg)
        if seconds is None:
            seconds = max(0.5, abs(target - start) / self.joint_speed)
        self.targets({name: target})
        for i in range(round(seconds / DT)):
            self.tick()
            if self.realtime:
                time.sleep(DT)
            if self.fault:
                self.hold_pose()
                print(f"Movimiento abortado: {self.fault}.", flush=True)
                self.print_status()
                return False
            if i % 24 == 0:
                roll, pitch = self.imu.roll, self.imu.pitch
                if max(abs(roll), abs(pitch)) > math.radians(12):
                    self.hold_pose()
                    self.fault = "inclinación IMU >12° durante movimiento manual"
                    print("Movimiento pausado: inclinación IMU >12°.", flush=True)
                    self.print_status()
                    return False
                if self.pi_guard_link is not None and self.steps:
                    hit = any(p.getClosestPoints(self.robot, stair, distance=0.002,
                                                  linkIndexA=self.pi_guard_link,
                                                  physicsClientId=self.client)
                              for stair in self.steps)
                    if hit:
                        self.hold_pose()
                        print("Movimiento pausado: la guarda de la Pi está a ≤2 mm del escalón; checkpoint no alcanzado.",
                              flush=True)
                        self.print_status()
                        return False
        actual = math.degrees(p.getJointState(self.robot, self.joints[name],
                                              physicsClientId=self.client)[0])
        error = math.degrees(wrap(math.radians(actual - joint_target_deg)))
        if abs(error) > 8:
            self.hold_pose()
            print(f"{name}: checkpoint {target_deg:.1f}° (consigna V4 {joint_target_deg:.1f}°) no alcanzado; quedó en {actual:.1f}° "
                  f"(error circular {error:+.1f}°).", flush=True)
            return False
        print(f"{name}: checkpoint {target_deg:.1f}° alcanzado ({actual:.1f}° V4) en {seconds:.1f}s.", flush=True)
        return True

    def retract_front_slow(self) -> bool:
        """Recoge el frontal con consigna gradual y audita el asentamiento.

        El parámetro 'seconds' de move_joint() no era una trayectoria de ocho
        segundos: enviaba directamente 90 grados al control de posición.
        Aquí la consigna avanza en pasos de 20 ms, a 6 grados/s al comienzo
        y 2.5 grados/s al final, sin desactivar las restricciones físicas.
        """
        if self.walking is not None or self.fault:
            return False
        index = self.joints["front_pitch"]
        start = p.getJointState(self.robot, index, physicsClientId=self.client)[0]
        goal = math.radians(90.0)
        if start >= goal - math.radians(2.0):
            return True
        if not self.casters_over_tread():
            self.fault = "las ruedas no están suficientemente dentro de la huella antes del repliegue"
            print(f"Repliegue cancelado: {self.fault}.", flush=True)
            self.report_caster_contacts()
            return False

        EFFORT["front_pitch"] = 0.203
        target = start
        elapsed = 0.0
        last_report = -1.0
        print("Repliegue progresivo: 6°/s inicial y 2.5°/s al final; "
              "vigilando caída del cuerpo y contactos.", flush=True)

        # A 50 Hz se actualiza la referencia, con pasos físicos de 240 Hz.
        while target < goal - 1e-6:
            current = p.getJointState(self.robot, index, physicsClientId=self.client)[0]
            rate = (2.5 if current >= math.radians(60) else 6.0)
            # Si alguna rueda se acerca a la huella, frenar antes del contacto.
            gaps = self.caster_heights_mm()
            if current >= math.radians(30) and gaps and min(gaps.values()) <= 8.0:
                rate = min(rate, 2.0)
            rate = min(rate, math.degrees(self.joint_speed))
            target = min(goal, target + math.radians(rate) * self.control_period)
            self.targets({"front_pitch": target}, speed=math.radians(rate))

            for _ in range(max(1, round(self.control_period / DT))):
                self.tick()
                if self.realtime:
                    time.sleep(DT)
                if self.fault:
                    self.hold_pose()
                    print(f"Repliegue detenido: {self.fault}.", flush=True)
                    self.report_caster_contacts()
                    return False

                vertical_speed = p.getBaseVelocity(self.robot, physicsClientId=self.client)[0][2]
                if vertical_speed < -0.08:
                    self.fault = f"descenso brusco del cuerpo ({vertical_speed * 1000:.1f} mm/s)"
                    self.hold_pose()
                    print(f"Repliegue detenido: {self.fault}.", flush=True)
                    self.report_caster_contacts()
                    return False
                if max(abs(self.imu.roll), abs(self.imu.pitch)) > math.radians(12):
                    self.fault = "inclinación IMU >12° durante repliegue"
                    self.hold_pose()
                    print(f"Repliegue detenido: {self.fault}.", flush=True)
                    return False

            elapsed += self.control_period
            if elapsed - last_report >= 2.0:
                actual = math.degrees(p.getJointState(self.robot, index, physicsClientId=self.client)[0])
                print(f"repliegue t={elapsed:.1f}s front_pitch={actual:.1f}° "
                      f"objetivo={math.degrees(target):.1f}° "
                      f"ruedas={sorted(self.caster_contacts())} "
                      f"alturas={self.caster_heights_mm()} mm", flush=True)
                last_report = elapsed

        # Dejar que el actuador alcance el objetivo real, sin imponer un salto.
        for _ in range(round(3.0 / DT)):
            self.tick()
            if self.realtime:
                time.sleep(DT)
            if self.fault:
                return False
            if p.getJointState(self.robot, index, physicsClientId=self.client)[0] >= goal - math.radians(2):
                break

        actual = math.degrees(p.getJointState(self.robot, index, physicsClientId=self.client)[0])
        if abs(actual - 90.0) > 2.0:
            self.fault = f"front_pitch no terminó el repliegue: {actual:.1f}° V4"
            self.hold_pose()
            print(self.fault, flush=True)
            return False
        self.hold_pose()
        return True

    def settle_on_casters(self, settle_seconds: float = 2.0) -> bool:
        """Confirma contactos en cada rueda durante el asentamiento, sin forzar una marcha."""
        hits = {"caster_left": 0, "caster_right": 0}
        dt = DT
        for _ in range(round(settle_seconds / dt)):
            self.tick()
            if self.realtime:
                time.sleep(dt)
            if self.fault:
                self.report_caster_contacts()
                return False
            if max(abs(self.imu.roll), abs(self.imu.pitch)) > math.radians(12):
                self.fault = "inclinación IMU >12° al asentar las ruedas"
                return False
            for name in self.caster_contacts():
                hits[name] += 1

        self.report_caster_contacts()
        print(f"Asentamiento: contactos acumulados {hits} fotogramas "
              f"durante {settle_seconds:.1f} s.", flush=True)
        # No exigir simultaneidad, pero sí una presencia mínima por rueda.
        min_frames = round(0.06 / dt)
        if any(hits[name] < min_frames for name in hits):
            self.fault = "asentamiento incompleto: una rueda no llegó a apoyar sobre la huella"
            self.hold_pose()
            print(f"Marcha no reanudada: {self.fault}.", flush=True)
            return False
        return True

    def retract_and_resume(self, seconds: float | None = None) -> bool:
        """Repliega con consigna lenta, confirma el asentamiento y retoma la marcha."""
        if self.walking is not None or self.fault:
            return False
        if not self.retract_front_slow():
            return False
        if not self.settle_on_casters():
            return False
        if not self.casters_over_tread():
            self.fault = "el cuerpo se desplazó y las ruedas salieron de la zona segura"
            self.hold_pose()
            print(f"Marcha no reanudada: {self.fault}.", flush=True)
            return False

        self.start_walk(seconds)
        if self.walking is not None:
            print("Apoyo verificado tras el repliegue lento. Avanzo hacia las patas "
                  "sin ejecutar waypoints de subida.", flush=True)
        return self.walking is not None

    def move_waypoint(self, targets_deg: dict[str, float], label: str,
                      settle_s: float = 0.20, tilt_limit_deg: float = 10.0) -> bool:
        """Move hip and knee together through one small, timed climb waypoint."""
        if self.fault:
            return False
        if self.walking is not None:
            print("Detén la marcha antes de iniciar la subida.", flush=True)
            return False
        starts = {name: p.getJointState(self.robot, self.joints[name],
                                        physicsClientId=self.client)[0]
                  for name in targets_deg}
        targets = {}
        speeds = {}
        duration = 0.0
        base_speed = self.joint_speed
        for name, target_deg in targets_deg.items():
            start = starts[name]
            delta = wrap(math.radians(target_deg) - start)
            targets[name] = start + delta
            # Match the collision-audited hip:knee path rate of 1:1.5.
            speed = base_speed * (1.5 if name.startswith("knee_") else 1.0)
            speeds[name] = min(speed, OUT_SPEED)
            duration = max(duration, abs(delta) / speeds[name])
        for name, target in targets.items():
            p.setJointMotorControl2(self.robot, self.joints[name], p.POSITION_CONTROL,
                                    targetPosition=target, force=EFFORT[name],
                                    positionGain=0.10, velocityGain=1.0,
                                    maxVelocity=speeds[name], physicsClientId=self.client)
        frames = max(1, round(duration / DT))
        for i in range(frames):
            self.tick()
            if self.realtime:
                time.sleep(DT)
            if self.fault:
                self.hold_pose()
                print(f"Subida abortada en {label}: {self.fault}.", flush=True)
                self.print_status()
                return False
            roll, pitch = self.imu.roll, self.imu.pitch
            if max(abs(roll), abs(pitch)) > math.radians(tilt_limit_deg):
                self.hold_pose()
                self.fault = f"inclinación IMU >{tilt_limit_deg:g}° durante waypoint de subida"
                print(f"Subida pausada en {label}: inclinación IMU >{tilt_limit_deg:g}°.", flush=True)
                self.print_status()
                return False
            if i % 24 == 0:
                if self.pi_guard_link is not None and self.steps:
                    hit = any(p.getClosestPoints(self.robot, stair, distance=0.002,
                                                  linkIndexA=self.pi_guard_link,
                                                  physicsClientId=self.client)
                              for stair in self.steps)
                    if hit:
                        self.hold_pose()
                        self.fault = "guarda de la Pi a ≤2 mm del escalón"
                        print(f"Subida pausada en {label}: guarda de la Pi a ≤2 mm del escalón.",
                              flush=True)
                        self.print_status()
                        return False
        for _ in range(round(settle_s / DT)):
            self.tick()
            if self.realtime:
                time.sleep(DT)
        errors = {}
        for name, target_deg in targets_deg.items():
            actual = math.degrees(p.getJointState(self.robot, self.joints[name],
                                                   physicsClientId=self.client)[0])
            errors[name] = round(math.degrees(wrap(math.radians(actual - target_deg))), 2)
        if any(abs(error) > 8.0 for error in errors.values()):
            self.hold_pose()
            self.fault = f"waypoint no alcanzado: {errors}"
            print(f"Subida abortada en {label}: waypoint no alcanzado, error angular {errors}°.",
                  flush=True)
            self.print_status()
            return False
        print(f"Waypoint {label} alcanzado; articulaciones {errors}° de error.", flush=True)
        return True

    def phase_lift_both(self, tilt_limit_deg: float = 10.0,
                        path: str = "sweep", knee_ratio: float = 1.5) -> bool:
        """Fold both rear legs together when their motor housings reach the riser."""
        if self.walking is not None or self.fault:
            print(f"Subida simultánea no iniciada: {self.fault or 'marcha aún activa'}.", flush=True)
            return False
        if self.motor_step_clearance_mm is None:
            print("Subida simultánea no iniciada: los motores aún no están junto al escalón.", flush=True)
            return False
        start = {name: math.degrees(p.getJointState(self.robot, self.joints[name],
                                                     physicsClientId=self.client)[0])
                 for name in LEG_OUTPUTS}
        if not self.both_casters_on_step():
            self.fault = "subida bilateral cancelada: las dos ruedas del torso no soportan el peldaño"
            self.hold_pose()
            print(f"Subida simultánea no iniciada: {self.fault}.", flush=True)
            return False
        original_speed = self.joint_speed
        original_efforts = {name: EFFORT[name] for name in LEG_OUTPUTS}
        self.joint_speed = min(self.joint_speed, math.radians(4.0))
        for name in LEG_OUTPUTS:
            EFFORT[name] = 0.2157 * 3.0 * 0.8
        try:
            print(f"Motores a {self.motor_step_clearance_mm:.1f} mm de la contrahuella: "
                  "pliego ambas patas a la vez.", flush=True)
            if path == "fold-first":
                for knee_delta in range(15, 91, 15):
                    targets = {f"knee_{side}": start[f"knee_{side}"] + knee_delta
                               for side in ("left", "right")}
                    if not self.move_waypoint(targets, f"ambas rodillas +{knee_delta}°",
                                              tilt_limit_deg=tilt_limit_deg):
                        return False
            for hip_delta in range(-10, -91, -10):
                knee_delta = min(135.0, max(90.0 if path == "fold-first" else 0.0,
                                            knee_ratio * abs(hip_delta)))
                targets = {f"hip_{side}": start[f"hip_{side}"] + hip_delta
                           for side in ("left", "right")}
                targets.update({f"knee_{side}": start[f"knee_{side}"] + knee_delta
                                for side in ("left", "right")})
                if not self.move_waypoint(targets, f"ambas caderas {hip_delta}° / rodillas +{knee_delta:.0f}°",
                                          tilt_limit_deg=tilt_limit_deg):
                    return False
            for knee_delta in (150.0, 165.0, 180.0):
                targets = {f"hip_{side}": start[f"hip_{side}"] - 90.0
                           for side in ("left", "right")}
                targets.update({f"knee_{side}": start[f"knee_{side}"] + knee_delta
                                for side in ("left", "right")})
                if not self.move_waypoint(targets, f"ambas rodillas +{knee_delta:.0f}°",
                                          tilt_limit_deg=tilt_limit_deg):
                    return False
            print("Recorrido simultáneo de las dos patas completado; apoyo sobre el peldaño pendiente de comprobar.", flush=True)
            return True

        finally:
            self.joint_speed = original_speed
            EFFORT.update(original_efforts)

    def straighten(self, seconds: float = 4.0) -> None:
        """Reduce yaw using differential stride pose, with a translation audit."""
        if self.walking is not None:
            self.request_stop()
            print("Enderezar espera a que termine la parada progresiva; repite el comando.", flush=True)
            return
        pos0, quat0 = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        yaw0 = p.getEulerFromQuaternion(quat0)[2]
        # Do not use the caster as a gate; only the IMU heading error is used.
        self.targets({"knee_left": 0.0, "knee_right": 0.0,
                      "hip_left": math.radians(2.0), "hip_right": -math.radians(2.0)})
        max_x = 0.0
        for i in range(round(seconds / DT)):
            self.tick()
            roll, pitch, yaw = self.imu.roll, self.imu.pitch, self.imu.yaw
            pos, _ = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
            max_x = max(max_x, abs(pos[0] - pos0[0]))
            if max_x > 0.005:
                print("Enderezar parado: deriva en X alcanzó 5 mm; priorizo no trasladar el torso.",
                      flush=True)
                break
            error = wrap(yaw - self.heading_reference)
            if abs(error) < math.radians(1.5):
                break
            # Step-wise bounded differential correction; common-mode is zero.
            if i % 5 == 0:
                corr = clamp(1.2 * error, -math.radians(2.0), math.radians(2.0))
                self.targets({"hip_left": corr, "hip_right": -corr,
                              "knee_left": 0.0, "knee_right": 0.0})
        self.hold_pose()
        pos1, quat1 = p.getBasePositionAndOrientation(self.robot, physicsClientId=self.client)
        yaw1 = p.getEulerFromQuaternion(quat1)[2]
        print(f"Enderezar: yaw {math.degrees(yaw0):+.2f}° → {math.degrees(yaw1):+.2f}°; "
              f"dx={1000*(pos1[0]-pos0[0]):+.1f} mm, dy={1000*(pos1[1]-pos0[1]):+.1f} mm "
              f"(deriva X máxima {1000*max_x:.1f} mm).", flush=True)

    def calibrate_heading(self) -> None:
        """Set the current gyro-integrated heading as the straight-ahead reference."""
        self.heading_reference = self.imu.yaw
        print(f"Rumbo cero guardado en {math.degrees(self.heading_reference):+.2f}° IMU; "
              "enderezar volverá a esta dirección relativa.", flush=True)

    def print_status(self) -> None:
        print(json.dumps(self.state(), indent=2, ensure_ascii=False), flush=True)

    def phase_lift(self, side: str, knee_ratio: float = 1.5,
                   support_gain: float = 0.0, path: str = "sweep",
                   tilt_limit_deg: float = 10.0) -> bool:
        if self.walking is not None:
            print("Detén la marcha antes de iniciar la subida.", flush=True)
            return False
        if self.fault:
            print(f"Subida no iniciada: {self.fault}", flush=True)
            return False
        margin = release_margin(self, side)
        self.release_margin_mm = margin
        if margin is None or margin < 3.0:
            detail = "apoyos insuficientes" if margin is None else f"margen de apoyo {margin:.1f} mm; se requieren al menos 3 mm"
            self.fault = "transferencia de peso pendiente: " + detail
            self.hold_pose()
            print(f"Subida no iniciada: {self.fault}", flush=True)
            return False
        # Follow the stair-lift path from the previous design's B-rep sweep: move the hip
        # backward while folding the knee 1.5x, then finish the knee arc with
        # the hip held. Small paired checkpoints avoid the destabilizing
        # knee-first 180-degree jump. No IK is used.
        hip_name, knee_name = f"hip_{side}", f"knee_{side}"
        hip0 = math.degrees(p.getJointState(self.robot, self.joints[hip_name],
                                            physicsClientId=self.client)[0])
        knee0 = math.degrees(p.getJointState(self.robot, self.joints[knee_name],
                                             physicsClientId=self.client)[0])
        support_side = "right" if side == "left" else "left"
        support_hip_name, support_knee_name = f"hip_{support_side}", f"knee_{support_side}"
        support_hip0 = math.degrees(p.getJointState(self.robot, self.joints[support_hip_name],
                                                     physicsClientId=self.client)[0])
        support_knee0 = math.degrees(p.getJointState(self.robot, self.joints[support_knee_name],
                                                      physicsClientId=self.client)[0])
        support_sign = 1.0 if side == "left" else -1.0
        print(f"Subir {side}: trayectoria {path}, cadera hacia atrás, rodilla hasta +180°; "
              f"compensación de apoyo {support_gain:.2f}, sin IK.", flush=True)
        if path == "fold-first":
            for knee_delta in range(15, 136, 15):
                if not self.move_waypoint({hip_name: hip0,
                                           knee_name: knee0 + knee_delta},
                                          f"plegar rodilla +{knee_delta}° con cadera fija",
                                          tilt_limit_deg=tilt_limit_deg):
                    return False
            for hip_delta in range(-15, -91, -15):
                support_delta = support_gain * abs(hip_delta)
                if not self.move_waypoint({hip_name: hip0 + hip_delta,
                                           knee_name: knee0 + 135.0,
                                           support_hip_name: support_hip0 + support_sign * support_delta,
                                           support_knee_name: support_knee0 - support_sign * support_delta},
                                          f"cadera {hip_delta}° / rodilla +135°",
                                          tilt_limit_deg=tilt_limit_deg):
                    return False
        elif path == "sweep":
            for hip_delta in range(-15, -91, -15):
                support_delta = support_gain * abs(hip_delta)
                knee_delta = min(135.0, knee_ratio * abs(hip_delta))
                if not self.move_waypoint({hip_name: hip0 + hip_delta,
                                           knee_name: knee0 + knee_delta,
                                           support_hip_name: support_hip0 + support_sign * support_delta,
                                           support_knee_name: support_knee0 - support_sign * support_delta},
                                          f"cadera {hip_delta}° / rodilla {knee_delta:.1f}°",
                                          tilt_limit_deg=tilt_limit_deg):
                    return False
        else:
            raise ValueError(f"Trayectoria desconocida: {path}")
        support_delta = support_gain * 90.0
        for knee_delta in (150.0, 165.0, 180.0):
            if not self.move_waypoint({hip_name: hip0 - 90.0,
                                       knee_name: knee0 + knee_delta,
                                       support_hip_name: support_hip0 + support_sign * support_delta,
                                       support_knee_name: support_knee0 - support_sign * support_delta},
                                      f"cadera −90° / rodilla {knee_delta:.0f}°",
                                      tilt_limit_deg=tilt_limit_deg):
                return False
        print(f"Recorrido articular {side} completado: cadera −90°, rodilla +180°; "
              "torso y apoyos listos para revisar antes de levantar la otra pata.", flush=True)

        return True


def run_direct(args: argparse.Namespace) -> None:
    client, robot, joints, links, ground, steps = build_scene(False, not args.flat,
                                                              args.rear_friction,
                                                              args.initial_yaw_deg)
    controller = Controller(client, robot, joints, links, ground, steps,
                            args.joint_speed_deg, args.yaw_kp, args.yaw_kd,
                            args.max_steer, args.gait_scale, args.gait_period,
                            args.gait_phase)
    # Let the free body settle onto its supports before measuring gait. Starting
    # the walk at t=0 mixes the drop/contact transient into the first stride and
    # makes the headless result differ from the interactive teleop.
    settle_seconds = 2.5
    for _ in range(round(settle_seconds / DT)):
        controller.tick()
    controller.start_walk(args.seconds)
    total_steps = round((args.seconds + 2.7) / DT)
    samples = []
    max_tilt = 0.0
    fell = False
    start_pos = p.getBasePositionAndOrientation(robot, physicsClientId=client)[0]
    for k in range(total_steps):
        controller.tick()
        if k % 24 == 0:
            state = controller.state()
            tilt = max(abs(state["imu_rpy_deg"][0]), abs(state["imu_rpy_deg"][1]))
            max_tilt = max(max_tilt, tilt)
            if len(samples) < 300:
                samples.append({"t_s": round(k * DT, 2), "base_xyz_m": state["base_xyz_m"],
                                "imu_rpy_deg": state["imu_rpy_deg"], "contacts": state["contacts"]})
        pos, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
        truth_tilt = max(abs(math.degrees(a)) for a in p.getEulerFromQuaternion(quat)[:2])
        if truth_tilt > 25 or pos[2] < -0.02:
            fell = True
            break
    final_pos, final_quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
    elapsed = min(args.seconds, controller.active_elapsed)
    start_yaw = math.radians(args.initial_yaw_deg)
    final_yaw = p.getEulerFromQuaternion(final_quat)[2]
    report = {"model": "Eltronico v4", "mode": "dynamic; gravity, contacts, self-collision and 3:1 gear constraints",
              "controller": "slow alternating gait; gyro yaw feedback; complementary simulated IMU roll/pitch safety; stop on sustained front-caster tread contact; no translational speed sensor",
              "environment": "flat floor" if args.flat else "CSV stair scene (approach test)",
              "requested_seconds": args.seconds, "elapsed_walk_s": round(elapsed, 3),
              "pre_walk_settle_s": settle_seconds,
              "active_distance_x_mm": round(controller.active_distance * 1000, 2),
              "active_mean_forward_mm_s": round(controller.active_distance / max(elapsed, 1e-6) * 1000, 2),
              "max_abs_yaw_error_deg": round(math.degrees(controller.max_yaw_error), 2),
              "final_yaw_error_vs_start_deg": round(math.degrees(wrap(final_yaw - start_yaw)), 2),
              "joint_speed_cap_deg_s": args.joint_speed_deg, "rear_foot_friction": args.rear_friction,
              "displacement_xyz_m": [round(final_pos[i] - start_pos[i], 4) for i in range(3)],
              "total_elapsed_including_settle_and_stop_s": round(controller.sim_time, 3),
              "mean_forward_including_stop_mm_s": round((final_pos[0] - start_pos[0]) /
                                                          max(controller.sim_time - settle_seconds, 1e-6) * 1000, 2),
              "max_imu_tilt_deg": round(max_tilt, 2),
              "envelope_limit_mm": 250.0,
              "envelope_frame": "body-aligned CAD mesh envelope",
              "peak_envelope_mm": [round(d * 1000.0, 2) for d in controller.envelope_peak],
              "envelope_fault": controller.envelope_fault,
              "gait_parameters": {"joint_speed_cap_deg_s": args.joint_speed_deg,
                                  "yaw_kp": args.yaw_kp, "yaw_kd": args.yaw_kd,
                                  "max_steer_fraction": args.max_steer,
                                  "gait_amplitude_scale": args.gait_scale,
                                  "gait_period_s": args.gait_period,
                                  "gait_phase": args.gait_phase,
                                  "tilt_stop_deg": 12.0},
              "termination_reason": controller.last_stop_reason,
              "final_truth_rpy_deg": [round(math.degrees(x), 2) for x in p.getEulerFromQuaternion(final_quat)],
              "fallen_or_aborted": fell or bool(controller.fault), "fault": controller.fault, "final_contacts": controller.state()["contacts"], "samples": samples}
    args.report.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps({k: v for k, v in report.items() if k != "samples"}, indent=2, ensure_ascii=False), flush=True)
    p.disconnect(physicsClientId=client)


def read_commands(cmdq: queue.Queue) -> None:
    while True:
        line = sys.stdin.readline()
        if not line:
            return
        cmdq.put(line.strip())


def print_help() -> None:
    print("Comandos Eltronico v4 (PyBullet con físicas, cámara móvil manual):\n"
          "  estado                         IMU, pose, articulaciones y apoyos\n"
          "  andar [seg]                    aproximación, recogida y avance hasta acercar las patas\n"
          "  parar                          frenar y sostener la postura medida\n"
          "  calibrar                       guardar el rumbo actual como recto\n"
          "  enderezar                      volver al rumbo guardado, sin avance\n"
          "  mover <joint> <deg> [seg]      mover una articulación con límite de velocidad/par\n"
          "  subir ambas                   prueba MANUAL de los waypoints antiguos de subida\n"
          "  subir izq | subir der          prueba MANUAL de waypoints individuales\n"
          "  plegar | extender              recoger/desplegar la pierna delantera\n"
          "  esperar <seg>                  dejar avanzar la dinámica\n"
          "  Sliders GUI: periodos de aproximacion/escalon, amplitudes, fase, velocidad articular y frenado.\n"
          "  La velocidad lineal aparece medida en mm/s (no es una consigna exacta).\n"
          "  La marcha se detiene con inclinación >12° y conserva la última postura.\n"
          "  ayuda | salir", flush=True)


def run_gui(args: argparse.Namespace) -> None:
    client, robot, joints, links, ground, steps = build_scene(True, not args.flat,
                                                              args.rear_friction,
                                                              args.initial_yaw_deg)
    controller = Controller(client, robot, joints, links, ground, steps,
                            args.joint_speed_deg, args.yaw_kp, args.yaw_kd,
                            args.max_steer, args.gait_scale, args.gait_period,
                            args.gait_phase)
    controller.realtime = True
    # Match direct-mode initial conditions: settle under gravity before taking
    # commands, so the first gait cycle starts from supported contact.
    for _ in range(round(2.5 / DT)):
        controller.tick()
    controller.create_gui_sliders()
    print("PyBullet Eltronico v4 abierto. La cámara no sigue al robot. Escribe ‘ayuda’.", flush=True)
    print("Se arranca a 20 cm del primer peldaño, con la extensible desplegada.", flush=True)
    controller.print_status()
    cmdq: queue.Queue[str] = queue.Queue()
    threading.Thread(target=read_commands, args=(cmdq,), daemon=True).start()
    automatic_transfer = bool(args.auto and steps)
    # Los waypoints de subida permanecen disponibles solo por comando manual.
    transfer_duration: float | None = None
    last_gui_update = -1.0
    if args.auto:
        controller.start_walk()
    try:
        while p.isConnected(client):
            if controller.sim_time - last_gui_update >= 0.2:
                controller.read_gui_sliders()
                controller.show_gui_status()
                last_gui_update = controller.sim_time
            try:
                command = cmdq.get_nowait()
            except queue.Empty:
                if (controller.walking is None and controller.last_stop_reason ==
                        "patas próximas a la contrahuella; preparar subida" and
                        not getattr(controller, "climb_ready_reported", False)):
                    controller.climb_ready_reported = True
                    print("Patas cerca del escalón. Parada para preparar la maniobra "
                          "de subida: no se ejecutan los waypoints antiguos de forma automática.",
                          flush=True)
                    controller.print_status()
                    continue
                if (automatic_transfer and controller.walking is None
                        and controller.last_stop_reason ==
                        "ruedas del torso situadas sobre la huella; apoyo pendiente de verificar"):
                    automatic_transfer = False
                    remaining = (None if transfer_duration is None else
                                 max(0.0, transfer_duration - controller.active_elapsed))
                    if remaining is None or remaining > 0:
                        controller.retract_and_resume(remaining)
                    continue
                controller.tick()
                time.sleep(DT)
                continue
            if not command:
                continue
            parts = command.split()
            verb = parts[0].lower()
            try:
                if verb in ("ayuda", "help"):
                    print_help()
                elif verb in ("estado", "status"):
                    controller.print_status()
                elif verb == "andar" and len(parts) <= 2:
                    automatic_transfer = bool(steps)
                    controller.climb_ready_reported = False
                    transfer_duration = float(parts[1]) if len(parts) == 2 else None
                    controller.start_walk(transfer_duration)
                elif verb == "parar":
                    automatic_transfer = False
                    controller.request_stop()
                elif verb == "enderezar":
                    controller.straighten(float(parts[1]) if len(parts) > 1 else 4.0)
                elif verb == "calibrar":
                    controller.calibrate_heading()
                elif verb == "mover" and len(parts) >= 3:
                    controller.move_joint(parts[1], float(parts[2]),
                                          float(parts[3]) if len(parts) > 3 else None)
                elif verb == "subir" and len(parts) == 2 and parts[1] in ("izq", "der"):
                    controller.phase_lift("left" if parts[1] == "izq" else "right")
                elif verb == "subir" and len(parts) == 2 and parts[1] == "ambas":
                    controller.phase_lift_both()
                elif verb in ("plegar", "recoger"):
                    controller.move_joint("front_pitch", 0.0)
                elif verb in ("extender", "desplegar"):
                    controller.move_joint("front_pitch", 90.0)
                elif verb == "esperar" and len(parts) == 2:
                    for _ in range(round(float(parts[1]) / DT)):
                        controller.tick()
                        time.sleep(DT)
                    controller.print_status()
                elif verb in ("salir", "quit", "exit"):
                    break
                else:
                    print("Comando no reconocido. Escribe ‘ayuda’.", flush=True)
            except (ValueError, KeyError) as exc:
                print(f"Argumento inválido: {exc}", flush=True)
    finally:
        p.disconnect(physicsClientId=client)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--auto", action="store_true",
                        help="marcha, repliegue y avance hasta dejar las patas junto al escalón")
    parser.add_argument("--direct", action="store_true", help="simulación headless repetible")
    parser.add_argument("--flat", action="store_true", help="suelo plano, sin escalera")
    parser.add_argument("--seconds", type=float, default=12.0,
                        help="duración de la marcha en --direct (default: 12)")
    parser.add_argument("--initial-yaw-deg", type=float, default=0.0,
                        help="orientación inicial del torso para probar corrección de rumbo")
    parser.add_argument("--joint-speed-deg", type=float, default=30.0)
    parser.add_argument("--rear-friction", type=float, default=0.65)
    parser.add_argument("--yaw-kp", type=float, default=5.0,
                        help="differential stride response per radian of IMU yaw error")
    parser.add_argument("--yaw-kd", type=float, default=0.5,
                        help="differential stride damping from IMU yaw rate")
    parser.add_argument("--max-steer", type=float, default=0.35,
                        help="maximum fractional left/right stride correction")
    parser.add_argument("--gait-scale", type=float, default=0.6,
                        help="multiplier on the conservative hip/knee stride amplitudes")
    parser.add_argument("--gait-period", type=float, default=3.0,
                        help="seconds per left/right gait cycle")
    parser.add_argument("--gait-phase", type=float, default=0.92,
                        help="fase normalizada inicial de la marcha")
    parser.add_argument("--report", type=Path, default=ROOT / "informe_marcha_v4.json")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds debe ser mayor que cero")
    if args.direct:
        run_direct(args)
    else:
        run_gui(args)


if __name__ == "__main__":
    main()