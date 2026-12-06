"""
CoppeliaSim Python ZMQ Remote API Controller for the Bio-Inspired Climbing Lizard Robot (27 DOFs)
Prerequisites:
  1. Import 'climbing_lizard_robot_coppeliasim.urdf' in CoppeliaSim (or run coppeliasim_auto_build_scene.lua)
  2. Install client: pip install coppeliasim-zmqremoteapi-client
  3. Run: python coppeliasim_remote_controller.py
"""

import math
import time
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

JOINT_EFFORTS = {
    "J_Hip_FL_yaw": 1.08, "J_Hip_FL_pitch": 1.08, "J_Knee_FL": 0.52, "J_Ankle_FL": 0.52, "J_Claw_FL": 0.22,
    "J_Hip_FR_yaw": 1.08, "J_Hip_FR_pitch": 1.08, "J_Knee_FR": 0.52, "J_Ankle_FR": 0.52, "J_Claw_FR": 0.22,
    "J_Hip_RL_yaw": 1.08, "J_Hip_RL_pitch": 1.08, "J_Knee_RL": 0.52, "J_Ankle_RL": 0.52, "J_Claw_RL": 0.22,
    "J_Hip_RR_yaw": 1.08, "J_Hip_RR_pitch": 1.08, "J_Knee_RR": 0.52, "J_Ankle_RR": 0.52, "J_Claw_RR": 0.22,
    "J_Tail_01": 1.08, "J_Tail_02": 1.08, "J_Tail_03": 0.52, "J_Tail_04": 0.52, "J_Tail_05": 0.52, "J_Tail_06": 0.52,
    "J_Head_Pan": 0.22,
}

DEG2RAD = math.pi / 180.0


def main():
    client = RemoteAPIClient()
    sim = client.require("sim")

    # Discover all 27 joints by alias
    all_joints = sim.getObjectsInTree(sim.handle_scene, sim.object_joint_type, 0)
    joints = {}
    for jh in all_joints:
        alias = sim.getObjectAlias(jh, 0)
        for jname, max_torque in JOINT_EFFORTS.items():
            if alias == jname or jname in alias:
                joints[jname] = jh
                sim.setJointMode(jh, sim.jointmode_dynamic, 0)
                if hasattr(sim, "jointdynctrl_position"):
                    sim.setObjectInt32Param(jh, sim.jointintparam_dynctrlmode, sim.jointdynctrl_position)
                sim.setJointTargetForce(jh, max_torque, True)
                sim.setJointTargetVelocity(jh, 5.82)
                sim.setJointTargetPosition(jh, 0.0)

    print(f"[ClimbingLizard] Connected to CoppeliaSim: configured {len(joints)} / 27 joints.")

    sim.startSimulation()
    try:
        t0 = time.time()
        while (t := sim.getSimulationTime()) < 20.0:
            freq_hz = 0.85
            phase_a = 2.0 * math.pi * freq_hz * t
            phase_b = phase_a + math.pi

            for leg_id, is_right, phase in [
                ("FL", False, phase_a),
                ("RR", True,  phase_a),
                ("FR", True,  phase_b),
                ("RL", False, phase_b),
            ]:
                s = math.sin(phase)
                lift = max(0.0, math.cos(phase))
                stance = 1.0 - lift
                yaw_sign = -1.0 if is_right else 1.0

                targets = {
                    f"J_Hip_{leg_id}_yaw":   yaw_sign * 22.0 * DEG2RAD * s,
                    f"J_Hip_{leg_id}_pitch": (24.0 * lift - 6.0 * stance) * DEG2RAD,
                    f"J_Knee_{leg_id}":      (-34.0 * lift + 4.0 * stance) * DEG2RAD,
                    f"J_Ankle_{leg_id}":     (12.0 * lift - 4.0 * stance) * DEG2RAD,
                    f"J_Claw_{leg_id}":      (20.0 * lift - 22.0 * stance) * DEG2RAD,
                }
                for jname, q in targets.items():
                    if jname in joints:
                        sim.setJointTargetPosition(joints[jname], q)

            # Active 6-DOF Segmented Tail Balancing
            if "J_Tail_01" in joints:
                sim.setJointTargetPosition(joints["J_Tail_01"], -26.0 * DEG2RAD * math.sin(phase_a))
            for s_idx in range(1, 6):
                jname = f"J_Tail_0{s_idx + 1}"
                if jname in joints:
                    q_pitch = (8.0 * math.sin(phase_a - (s_idx - 1) * 0.45) - 5.0) * DEG2RAD
                    sim.setJointTargetPosition(joints[jname], q_pitch)

            # Head Camera Pan
            if "J_Head_Pan" in joints:
                sim.setJointTargetPosition(joints["J_Head_Pan"], 28.0 * DEG2RAD * math.sin(0.5 * phase_a))

            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        sim.stopSimulation()
        print("[ClimbingLizard] Simulation stopped.")


if __name__ == "__main__":
    main()
