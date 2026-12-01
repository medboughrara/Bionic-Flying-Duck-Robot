"""
Bionic Flying Duck Robot — Real-Time Interactive 3D Flight Simulator (PyBullet OpenGL)
======================================================================================
Authors: Mouhamed Boughrara & Adem Armani

Features:
  - Loads the authoritative 7-link URDF (`bionic_flying_duck.urdf`) with authentic SolidWorks meshes
  - True horizontal level flight attitude (900 mm wingspan across Y, dorsal +Z up, flying along -X)
  - Interactive sliders for Flight Speed, Flap Frequency (2–8 Hz), Stroke Amplitude, Altitude, Bank/Steer, and Chase Cam
  - Aerodynamic wingtip vortex ribbons & live 3D telemetry HUD
"""

import math
import os
import sys
import time
from collections import deque
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from flight_controller import compute_flapping_aerodynamics


def load_duck_urdf(base_pos=(0.0, 0.0, 3.50), base_rpy=(0.0, 0.0, 0.0)):
    urdf_path = os.path.join(HERE, "bionic_flying_duck.urdf")
    orn = p.getQuaternionFromEuler(base_rpy)
    duck_id = p.loadURDF(
        urdf_path,
        basePosition=list(base_pos),
        baseOrientation=orn,
        flags=p.URDF_USE_INERTIA_FROM_FILE,
    )
    joint_map = {}
    for j in range(p.getNumJoints(duck_id)):
        info = p.getJointInfo(duck_id, j)
        jname = info[1].decode("utf-8")
        joint_map[jname] = j
    return duck_id, joint_map


def main():
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
    p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)

    plane_id = p.loadURDF("plane.urdf")
    p.changeDynamics(plane_id, -1, lateralFriction=0.8, restitution=0.1)

    duck_id, joints = load_duck_urdf(base_pos=(0.0, 0.0, 3.50))

    sl_speed = p.addUserDebugParameter("Flight Speed (m/s)", 2.0, 12.0, 6.0)
    sl_freq = p.addUserDebugParameter("Flap Freq (Hz)", 2.0, 8.0, 5.5)
    sl_amp = p.addUserDebugParameter("Flap Amp (deg)", 10.0, 32.0, 22.0)
    sl_alt = p.addUserDebugParameter("Flight Alt (m)", 1.0, 8.0, 3.5)
    sl_pitch = p.addUserDebugParameter("Pitch Trim (deg)", -12.0, 12.0, 0.0)
    sl_bank = p.addUserDebugParameter("Turn Bank (deg)", -25.0, 25.0, 0.0)
    sl_dist = p.addUserDebugParameter("Cam Distance (m)", 1.2, 5.0, 1.85)
    sl_follow = p.addUserDebugParameter("Follow Cam (0/1)", 0.0, 1.0, 1.0)

    p.resetDebugVisualizerCamera(
        cameraDistance=1.85, cameraYaw=135.0, cameraPitch=-18.0, cameraTargetPosition=[0.08, 0.0, 3.52]
    )

    dt = 1.0 / 60.0
    p.setTimeStep(dt)
    sim_time = 0.0
    x_pos, y_pos, yaw_rad = 0.0, 0.0, 0.0
    trail_l, trail_r = deque(maxlen=24), deque(maxlen=24)
    lines_l, lines_r = [], []
    hud_id = -1

    print("=========================================================================")
    print("BIONIC FLYING DUCK — INTERACTIVE 3D FLIGHT SIMULATOR (PyBullet OpenGL)")
    print("Authors: Mouhamed Boughrara & Adem Armani")
    print("=========================================================================")

    try:
        while p.isConnected():
            speed = p.readUserDebugParameter(sl_speed)
            freq = p.readUserDebugParameter(sl_freq)
            amp_deg = p.readUserDebugParameter(sl_amp)
            alt_m = p.readUserDebugParameter(sl_alt)
            pitch_deg = p.readUserDebugParameter(sl_pitch)
            bank_deg = p.readUserDebugParameter(sl_bank)
            cam_dist = p.readUserDebugParameter(sl_dist)
            follow = p.readUserDebugParameter(sl_follow)

            sim_time += dt
            aero = compute_flapping_aerodynamics(
                sim_time, airspeed_mps=speed, flap_freq_hz=freq, stroke_amp_deg=amp_deg, bank_deg=bank_deg
            )

            # Coordinated heading update
            yaw_rate = -(9.81 / max(speed, 1.0)) * math.tan(math.radians(bank_deg)) * 0.55
            yaw_rad += yaw_rate * dt
            x_pos -= speed * math.cos(yaw_rad) * dt
            y_pos -= speed * math.sin(yaw_rad) * dt

            orn = p.getQuaternionFromEuler([math.radians(bank_deg), math.radians(pitch_deg), yaw_rad])
            p.resetBasePositionAndOrientation(duck_id, [x_pos, y_pos, alt_m], orn)

            p.setJointMotorControl2(
                duck_id, joints["left_wing_flap_joint"], p.POSITION_CONTROL,
                targetPosition=aero["flap_l_rad"], targetVelocity=aero["flap_vel_l"], force=35.0
            )
            p.setJointMotorControl2(
                duck_id, joints["right_wing_flap_joint"], p.POSITION_CONTROL,
                targetPosition=aero["flap_r_rad"], targetVelocity=aero["flap_vel_r"], force=35.0
            )
            p.setJointMotorControl2(
                duck_id, joints["tail_elevator_pitch_joint"], p.POSITION_CONTROL,
                targetPosition=math.radians(-4.2 - 0.2 * abs(bank_deg)), force=5.0
            )
            p.setJointMotorControl2(
                duck_id, joints["tail_rudder_yaw_joint"], p.POSITION_CONTROL,
                targetPosition=math.radians(-0.5 * bank_deg), force=5.0
            )

            p.stepSimulation()

            if follow > 0.5:
                p.resetDebugVisualizerCamera(
                    cameraDistance=cam_dist,
                    cameraYaw=135.0 + math.degrees(yaw_rad),
                    cameraPitch=-18.0,
                    cameraTargetPosition=[x_pos + 0.08 * math.cos(yaw_rad), y_pos + 0.08 * math.sin(yaw_rad), alt_m + 0.03],
                )

            # Wingtip contrails
            span_proj = 0.420 * math.cos(aero["flap_l_rad"])
            vert_proj = 0.420 * math.sin(aero["flap_l_rad"])
            cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
            tip_l = [x_pos + 0.105 * cy - span_proj * sy, y_pos + 0.105 * sy + span_proj * cy, alt_m + 0.04 + vert_proj]
            tip_r = [x_pos + 0.105 * cy + span_proj * sy, y_pos + 0.105 * sy - span_proj * cy, alt_m + 0.04 + vert_proj]
            trail_l.append(tip_l)
            trail_r.append(tip_r)

            for lid in lines_l + lines_r:
                p.removeUserDebugItem(lid)
            lines_l.clear()
            lines_r.clear()
            for i in range(1, len(trail_l)):
                lines_l.append(p.addUserDebugLine(trail_l[i - 1], trail_l[i], [0.15, 0.75, 1.0], lineWidth=2.5))
                lines_r.append(p.addUserDebugLine(trail_r[i - 1], trail_r[i], [0.15, 0.75, 1.0], lineWidth=2.5))

            if int(sim_time * 60) % 10 == 0:
                if hud_id >= 0:
                    p.removeUserDebugItem(hud_id)
                hud_id = p.addUserDebugText(
                    f"Speed: {speed:.1f} m/s | Flap: {freq:.1f} Hz | Lift: {aero['lift_n']:.2f} N | Alt: {alt_m:.2f} m",
                    [x_pos, y_pos, alt_m + 0.30],
                    textColorRGB=[0.1, 0.25, 0.45],
                    textSize=1.3,
                )

            time.sleep(dt * 0.85)
    except KeyboardInterrupt:
        pass
    finally:
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    main()
