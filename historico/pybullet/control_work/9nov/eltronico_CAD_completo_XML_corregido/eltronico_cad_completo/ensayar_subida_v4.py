#!/usr/bin/env python3
"""Acercamiento, plegado de la pata frontal y primer intento de subida."""
from __future__ import annotations

import json
import math
import time
import argparse
from pathlib import Path

import pybullet as p

import teleop_eltronico_v4 as sim
from auditoria_apoyos import measure, step_is_supported, release_margin, release_equilibrium

HERE = Path(__file__).resolve().parent
OUT = HERE / "intento_subida_v4.json"
JOINTS = ("hip_left", "knee_left", "hip_right", "knee_right", "front_pitch")


def pose_summary(ctrl: sim.Controller) -> dict:
    pos, quat = p.getBasePositionAndOrientation(ctrl.robot, physicsClientId=ctrl.client)
    rpy = p.getEulerFromQuaternion(quat)
    state = ctrl.state()
    return {
        "base_xyz_m": [round(float(x), 4) for x in pos],
        "truth_rpy_deg": [round(math.degrees(x), 2) for x in rpy],
        "imu_rpy_deg": state["imu_rpy_deg"],
        "joints_deg": state["joints_deg"],
        "contacts": state["contacts"],
        "envelope_mm": state["envolvente_mm"],
        "fault": ctrl.fault,
        "last_contact_violation": getattr(ctrl, "last_contact_violation", []),
        "physical_audit": measure(ctrl),
        "release_margin_left_mm": release_margin(ctrl, "left"),
        "release_margin_right_mm": release_margin(ctrl, "right"),
        "release_equilibrium_left": release_equilibrium(ctrl, "left"),
        "release_equilibrium_right": release_equilibrium(ctrl, "right"),
    }


def run(lift_speed_deg_s: float = 4.0, output: Path = OUT, side: str = "left",
        stow_command_deg: float = 0.0, knee_ratio: float = 1.5,
        support_gain: float = 0.0, path: str = "sweep",
        tilt_limit_deg: float = 10.0, seat_seconds: float = 40.0,
        gui: bool = False, motor_trigger_mm: float = 30.0) -> dict:
    sim.EFFORT.update({"hip_left": 0.40, "hip_right": 0.40,
                       "knee_left": 0.30, "knee_right": 0.30,
                       "front_pitch": 0.18})
    client, robot, joints, links, ground, steps = sim.build_scene(gui, True, 0.65, 0.0)
    ctrl = sim.Controller(client, robot, joints, links, ground, steps,
                          30.0, 5.0, 0.5, 0.35, 0.6, 3.0, 0.92)
    ctrl.motor_trigger_m = motor_trigger_mm / 1000.0
    stage = "asentamiento"
    peaks: dict[str, dict] = {}
    start_x = p.getBasePositionAndOrientation(robot, physicsClientId=client)[0][0]
    original_tick = sim.Controller.tick

    def sampled_tick(self):
        original_tick(self)
        if gui:
            time.sleep(sim.DT)
        pos, quat = p.getBasePositionAndOrientation(robot, physicsClientId=client)
        rpy = p.getEulerFromQuaternion(quat)
        record = peaks.setdefault(stage, {"tilt_deg": 0.0, "joint_torque_nm": {n: 0.0 for n in JOINTS},
                                          "envelope_mm": [0.0, 0.0, 0.0]})
        record["tilt_deg"] = max(record["tilt_deg"],
                                 abs(math.degrees(rpy[0])), abs(math.degrees(rpy[1])))
        record["joint_torque_nm"] = {
            n: max(record["joint_torque_nm"][n], abs(float(p.getJointState(
                robot, joints[n], physicsClientId=client)[3]))) for n in JOINTS}
        record["envelope_mm"] = [round(max(a, b * 1000.0), 2) for a, b in zip(
            record["envelope_mm"], self.envelope_dims)]
    sim.Controller.tick = sampled_tick
    try:
        for _ in range(round(2.5 / sim.DT)):
            ctrl.tick()

        stage = "acercamiento"
        ctrl.start_walk(None)
        max_walk_s = 150.0
        for _ in range(round(max_walk_s / sim.DT)):
            ctrl.tick()
            if ctrl.walking is None:
                break
        if ctrl.walking is not None:
            ctrl.request_stop("tiempo máximo de acercamiento")
            for _ in range(round(0.7 / sim.DT)):
                ctrl.tick()

        approach = pose_summary(ctrl)
        walk_reason = ctrl.last_stop_reason
        x_after_approach = p.getBasePositionAndOrientation(robot, physicsClientId=client)[0][0]
        approach_mm = (x_after_approach - start_x) * 1000
        report = {
            "model": "Eltronico v4",
            "full_step_completed": False,
            "sequence": f"acercar → retraer pata frontal a {stow_command_deg:g}° → andar hasta los motores → subir ambas patas",
            "lift_path": {"pattern": "simultaneous " + path, "knee_hip_ratio": knee_ratio},
            "physics": "PyBullet dynamics, gravity, self-collision and 3:1 gear constraints",
            "envelope_limit_mm": 250.0,
            "approach_distance_mm": round(approach_mm, 2),
            "approach_stop_reason": walk_reason,
            "approach_pose": approach,
            "retraction": None,
            "seat": None,
            "lift": None,
            "peak_by_stage": peaks,
            "peak_envelope_mm": None,
            "envelope_fault": None,
        }

        if walk_reason != "ruedas del torso situadas sobre la huella; apoyo pendiente de verificar":
            report["result"] = "No se replegó: no se alcanzó la posición de transferencia sobre la huella."
        else:
            stage = "repliegue frontal"
            if stow_command_deg == 0.0 and seat_seconds > 0:
                retracted = ctrl.retract_and_resume(seat_seconds)
            else:
                sim.EFFORT["front_pitch"] = 0.203
                retracted = ctrl.move_joint("front_pitch", stow_command_deg, seconds=8.0)
            report["retraction"] = {"completed": retracted, **pose_summary(ctrl)}
            if not retracted:
                report["result"] = "El repliegue no alcanzó su consigna; se canceló la subida."
            else:
                if seat_seconds > 0:
                    stage = "marcha con extensible plegada"
                    x_before_seat = p.getBasePositionAndOrientation(robot, physicsClientId=client)[0][0]
                    if ctrl.walking is None:
                        ctrl.start_walk(seat_seconds)
                    for _ in range(round((seat_seconds + 1.0) / sim.DT)):
                        ctrl.tick()
                        if ctrl.walking is None:
                            break
                    x_after_seat = p.getBasePositionAndOrientation(robot, physicsClientId=client)[0][0]
                    report["seat"] = {
                        "requested_seconds": seat_seconds,
                        "distance_mm": round((x_after_seat - x_before_seat) * 1000.0, 2),
                        "stop_reason": ctrl.last_stop_reason,
                        "motor_step_clearance_mm": ctrl.motor_step_clearance_mm,
                        **pose_summary(ctrl),
                    }
                if ctrl.fault:
                    report["result"] = f"Marcha plegada detenida: {ctrl.fault}."
                elif ctrl.last_stop_reason != "motores de rodilla próximos a la contrahuella":
                    report["result"] = "No se alcanzaron los motores antes de terminar la marcha plegada."
                else:
                    stage = "subida simultánea"
                    stall_output_cap = 0.2157 * 3.0 * 0.8
                    for name in ("hip_left", "hip_right", "knee_left", "knee_right"):
                        sim.EFFORT[name] = stall_output_cap
                    ctrl.joint_speed = math.radians(lift_speed_deg_s)
                    waypoints_completed = ctrl.phase_lift_both(tilt_limit_deg, path, knee_ratio)
                    report["lift"] = {
                        "output_torque_cap_nm": round(stall_output_cap, 4),
                        "joint_speed_deg_s": lift_speed_deg_s,
                        "tilt_limit_deg": tilt_limit_deg,
                        "waypoints_completed": waypoints_completed,
                        "completed": False,
                        **pose_summary(ctrl),
                    }
                    report["result"] = ("Recorrido simultáneo terminado; subida completa NO validada." if waypoints_completed
                                        else f"Subida detenida: {ctrl.fault}; no se alcanzó el final de la escalera.")

        supported_duration = 0.0
        for _ in range(round(2.0 / sim.DT)):
            ctrl.tick()
            if step_is_supported(ctrl, measure(ctrl)):
                supported_duration += sim.DT
            else:
                supported_duration = 0.0
        report["full_step_completed"] = supported_duration >= 2.0 - sim.DT
        report["final_pose"] = pose_summary(ctrl)
        report["success_criterion"] = "Ambos pies en el primer peldaño, sin apoyo en suelo, sin contactos prohibidos, geometría sobre la huella y reposo durante 2 s."
        report["peak_envelope_mm"] = [round(x * 1000.0, 2) for x in ctrl.envelope_peak]
        report["envelope_fault"] = ctrl.envelope_fault
        output.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
        return report
    finally:
        sim.Controller.tick = original_tick
        p.disconnect(physicsClientId=client)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lift-speed", type=float, default=4.0,
                        help="velocidad de cadera durante la subida, grados/s")
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--gui", action="store_true", help="mostrar PyBullet en tiempo real")
    parser.add_argument("--side", choices=("left", "right"), default="left")
    parser.add_argument("--stow-command", type=float, default=0.0,
                        help="consigna heredada de repliegue; 0° pliega del todo, mayor conserva extensión")
    parser.add_argument("--knee-ratio", type=float, default=1.5,
                        help="grados de rodilla por cada grado de cadera en el tramo acoplado")
    parser.add_argument("--support-gain", type=float, default=0.0,
                        help="compensación opuesta en la pata de apoyo; 0 desactivada")
    parser.add_argument("--path", choices=("sweep", "fold-first"), default="sweep",
                        help="sweep acopla cadera/rodilla; fold-first pliega rodilla antes de llevar cadera atrás")
    parser.add_argument("--tilt-limit", type=float, default=10.0,
                        help="umbral de inclinación para cortar la prueba")
    parser.add_argument("--seat-seconds", type=float, default=40.0,
                        help="segundos de marcha normal con la extensible plegada")
    parser.add_argument("--motor-trigger-mm", type=float, default=30.0)
    args = parser.parse_args()
    result = run(args.lift_speed, args.output, args.side, args.stow_command,
        args.knee_ratio, args.support_gain, args.path, args.tilt_limit,
        args.seat_seconds, args.gui, args.motor_trigger_mm)

    raise SystemExit(0 if result["full_step_completed"] else 2)
