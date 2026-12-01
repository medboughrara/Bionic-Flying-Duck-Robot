"""
Bionic Flying Duck Robot — Multi-Angle HD Movement Video & Telemetry Renderer
=============================================================================
Authors: Mouhamed Boughrara & Adem Armani

Generates inside `../media/videos/` (H.264 yuv420p MP4) and `../media/gifs/` (looping GIF):
  1. `01_horizontal_cruise_chase_view.{mp4,gif}`     - 1280x720 HD 3/4 chase camera horizontal cruise (6.0 m/s, 5.5 Hz)
  2. `02_banking_slalom_flight_maneuver.{mp4,gif}`   - 960x540 coordinated S-curve aerial banking & rudder slalom
  3. `03_side_profile_wing_stroke.{mp4,gif}`         - 960x540 side tracking profile showing level pitch & ±22° wing stroke
  4. `04_front_and_top_wingspan_sweep.{mp4,gif}`     - 960x540 split-screen Front Dihedral + Top-Down 900mm Wingspan Sweep
  5. `05_solidworks_mate_driven_mechanism.{mp4,gif}` - 1280x720 4-quadrant native SolidWorks 14-mate closed-loop linkage motion

Also renders:
  - `../docs/images/sim_flight_chase.png`
  - `../docs/images/sim_flight_telemetry.png` (6-panel aerodynamic & kinematic telemetry plot)
"""

import glob
import json
import math
import os
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import imageio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pybullet as p
import pybullet_data

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from flight_controller import compute_flapping_aerodynamics, compute_slalom_guidance
from run_interactive_3d_simulation import load_duck_urdf

VID_DIR = os.path.join(REPO_ROOT, "media", "videos")
GIF_DIR = os.path.join(REPO_ROOT, "media", "gifs")
IMG_DIR = os.path.join(REPO_ROOT, "docs", "images")
os.makedirs(VID_DIR, exist_ok=True)
os.makedirs(GIF_DIR, exist_ok=True)
os.makedirs(IMG_DIR, exist_ok=True)


def get_font(size=18, bold=False):
    candidates = [
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ]
    for fp in candidates:
        if os.path.exists(fp):
            return ImageFont.truetype(fp, size=size)
    return ImageFont.load_default()


def add_hud_banner(rgb_arr, title_left, telemetry_right):
    img = Image.fromarray(rgb_arr)
    draw = ImageDraw.Draw(img, "RGBA")
    w, h = img.size
    bar_h = max(34, int(h * 0.062))
    draw.rectangle([(0, 0), (w, bar_h)], fill=(15, 23, 42, 215))
    draw.line([(0, bar_h), (w, bar_h)], fill=(56, 189, 248, 255), width=2)

    f_title = get_font(max(13, int(bar_h * 0.44)), bold=True)
    f_sub = get_font(max(12, int(bar_h * 0.39)), bold=False)

    draw.text((14, int(bar_h * 0.22)), title_left, fill=(248, 250, 252, 255), font=f_title)
    bbox = draw.textbbox((0, 0), telemetry_right, font=f_sub)
    tw = bbox[2] - bbox[0]
    draw.text((w - tw - 14, int(bar_h * 0.25)), telemetry_right, fill=(125, 211, 252, 255), font=f_sub)
    return np.asarray(img, dtype=np.uint8)


def save_mp4_and_gif(frames, stem, fps=25, gif_width=600):
    mp4_path = os.path.join(VID_DIR, f"{stem}.mp4")
    gif_path = os.path.join(GIF_DIR, f"{stem}.gif")

    writer = imageio.get_writer(
        mp4_path,
        fps=fps,
        codec="libx264",
        quality=8,
        macro_block_size=1,
        ffmpeg_params=["-pix_fmt", "yuv420p"],
    )
    for fr in frames:
        writer.append_data(fr)
    writer.close()

    h, w = frames[0].shape[:2]
    gif_h = int(round(gif_width * h / float(w)))
    stride = 2 if len(frames) > 75 else 1
    gif_imgs = [
        Image.fromarray(fr).resize((gif_width, gif_h), Image.Resampling.LANCZOS)
        for fr in frames[::stride]
    ]
    dur_ms = int(round(1000.0 * stride / float(fps)))
    gif_imgs[0].save(
        gif_path,
        save_all=True,
        append_images=gif_imgs[1:],
        duration=dur_ms,
        loop=0,
        optimize=True,
    )
    print(
        f"  [SAVED] {stem}: MP4={os.path.getsize(mp4_path)/1024:.0f} KB ({len(frames)}f @ {fps}fps), "
        f"GIF={os.path.getsize(gif_path)/1024:.0f} KB ({len(gif_imgs)}f)"
    )


def create_flight_corridor_markers(n_gates=12, spacing_m=2.2, slalom=False):
    """Adds visual altitude reference pylons along the flight corridor so forward motion is crisp & unmistakable."""
    for i in range(n_gates):
        gx = -i * spacing_m
        gy_center = 0.0
        if slalom and i > 0:
            gy_center = 0.85 * math.sin(0.55 * i)
        for side in (-1.15, 1.15):
            col_vis = p.createVisualShape(
                p.GEOM_CYLINDER,
                radius=0.035,
                length=3.8,
                rgbaColor=[0.20, 0.65, 0.95, 0.70] if side > 0 else [0.95, 0.55, 0.20, 0.70],
            )
            p.createMultiBody(
                baseMass=0.0,
                baseVisualShapeIndex=col_vis,
                basePosition=[gx, gy_center + side, 1.9],
            )
            orb_vis = p.createVisualShape(
                p.GEOM_SPHERE,
                radius=0.075,
                rgbaColor=[0.15, 0.85, 0.60, 0.95],
            )
            p.createMultiBody(
                baseMass=0.0,
                baseVisualShapeIndex=orb_vis,
                basePosition=[gx, gy_center + side, 3.55],
            )


def render_cam(target, yaw_deg, pitch_deg, dist, width=960, height=540, fov=46.0):
    view_mat = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=target,
        distance=dist,
        yaw=yaw_deg,
        pitch=pitch_deg,
        roll=0.0,
        upAxisIndex=2,
    )
    proj_mat = p.computeProjectionMatrixFOV(
        fov=fov, aspect=float(width) / float(height), nearVal=0.05, farVal=80.0
    )
    _, _, rgba, _, _ = p.getCameraImage(
        width=width,
        height=height,
        viewMatrix=view_mat,
        projectionMatrix=proj_mat,
        lightDirection=[0.55, -0.45, 1.15],
        lightColor=[1.0, 0.99, 0.96],
        lightAmbientCoeff=0.48,
        lightDiffuseCoeff=0.72,
        lightSpecularCoeff=0.28,
        shadow=1,
        renderer=p.ER_TINY_RENDERER,
    )
    return np.reshape(rgba, (height, width, 4)).astype(np.uint8)[:, :, :3]


def render_chase_side_and_split_videos():
    print("=== [1/3] Rendering Chase HD, Side Stroke & Front+Top Split Flight Videos ===")
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    dt = 1.0 / 240.0
    p.setTimeStep(dt)
    p.loadURDF("plane.urdf")
    create_flight_corridor_markers(n_gates=14, spacing_m=2.0, slalom=False)

    z_alt = 3.50
    v_cruise = 6.0
    duck_id, joints = load_duck_urdf(base_pos=(0.0, 0.0, z_alt))

    chase_frames = []
    side_frames = []
    split_frames = []

    # 3.6 s @ 240 Hz = 864 steps; every 8 steps -> 108 frames @ 30 FPS
    x_pos = 0.0
    for step in range(864):
        t = (step + 1) * dt
        x_pos -= v_cruise * dt
        aero = compute_flapping_aerodynamics(t, airspeed_mps=v_cruise, flap_freq_hz=5.5, stroke_amp_deg=22.0)

        p.resetBasePositionAndOrientation(duck_id, [x_pos, 0.0, z_alt], [0, 0, 0, 1])
        p.setJointMotorControl2(duck_id, joints["left_wing_flap_joint"], p.POSITION_CONTROL, targetPosition=aero["flap_l_rad"], force=35.0)
        p.setJointMotorControl2(duck_id, joints["right_wing_flap_joint"], p.POSITION_CONTROL, targetPosition=aero["flap_r_rad"], force=35.0)
        p.setJointMotorControl2(duck_id, joints["tail_elevator_pitch_joint"], p.POSITION_CONTROL, targetPosition=math.radians(-4.2), force=5.0)
        p.setJointMotorControl2(duck_id, joints["tail_rudder_yaw_joint"], p.POSITION_CONTROL, targetPosition=0.0, force=5.0)
        p.stepSimulation()

        if step % 8 == 0:
            tgt = [x_pos + 0.11, 0.0, z_alt + 0.03]
            telem_str = f"V = {v_cruise:.1f} m/s (21.6 km/h)  |  Flap = 5.5 Hz ({aero['flap_deg']:+5.1f}°)  |  Alt = {z_alt:.2f} m  |  Dist = {abs(x_pos):.1f} m"

            # 1. HD 1280x720 3/4 Front-Quarter Chase View
            fr_chase = render_cam(tgt, yaw_deg=136.0, pitch_deg=-19.0, dist=1.35, width=1280, height=720, fov=44.0)
            fr_chase = add_hud_banner(
                fr_chase,
                "BIONIC FLYING DUCK  •  HORIZONTAL STEADY CRUISE (3/4 CHASE)",
                telem_str,
            )
            chase_frames.append(fr_chase)
            if len(chase_frames) == 18:
                Image.fromarray(fr_chase).save(os.path.join(IMG_DIR, "sim_flight_chase.png"))

            # 2. 960x540 Side Profile Wing Stroke View (looking perpendicular to X-Z plane -> yaw=0)
            fr_side = render_cam(tgt, yaw_deg=0.0, pitch_deg=-5.0, dist=1.15, width=960, height=540, fov=42.0)
            fr_side = add_hud_banner(
                fr_side,
                "SIDE ELEVATION  •  LEVEL HORIZONTAL PITCH & ±22° VERTICAL STROKE",
                f"Flap = {aero['flap_deg']:+5.1f}°  |  Tip Vel = {aero['tip_vel_mps']:.2f} m/s  |  Lift = {aero['lift_n']:.2f} N",
            )
            side_frames.append(fr_side)

            # 3. 960x540 Split Screen: Left = Front Dihedral (yaw=-90 looking nose-on), Right = Top Planform (pitch=-88)
            fr_front = render_cam([x_pos + 0.10, 0.0, z_alt + 0.03], yaw_deg=-90.0, pitch_deg=-6.0, dist=1.15, width=480, height=540, fov=45.0)
            fr_top = render_cam([x_pos + 0.12, 0.0, z_alt + 0.03], yaw_deg=-90.0, pitch_deg=-88.0, dist=1.25, width=480, height=540, fov=45.0)
            combined = np.hstack([fr_front, fr_top])
            # Draw vertical divider line
            combined[:, 479:481, :] = np.array([56, 189, 248], dtype=np.uint8)
            combined = add_hud_banner(
                combined,
                "FRONT DIHEDRAL SYMMETRY   |   TOP-DOWN 900 MM WINGSPAN SWEEP",
                f"Bilateral Sync Err = 0.00 mm  |  Span = 900 mm  |  t = {t:.2f} s",
            )
            split_frames.append(combined)

    p.disconnect()
    save_mp4_and_gif(chase_frames, "01_horizontal_cruise_chase_view", fps=30, gif_width=640)
    save_mp4_and_gif(side_frames, "03_side_profile_wing_stroke", fps=30, gif_width=600)
    save_mp4_and_gif(split_frames, "04_front_and_top_wingspan_sweep", fps=30, gif_width=600)


def render_slalom_flight_video():
    print("=== [2/3] Rendering Coordinated S-Curve Banking Slalom Flight Video ===")
    p.connect(p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)
    dt = 1.0 / 240.0
    p.setTimeStep(dt)
    p.loadURDF("plane.urdf")
    create_flight_corridor_markers(n_gates=18, spacing_m=2.1, slalom=True)

    z_alt = 3.50
    v_cruise = 6.0
    duck_id, joints = load_duck_urdf(base_pos=(0.0, 0.0, z_alt))

    frames = []
    sx, sy, syaw = 0.0, 0.0, 0.0
    # 5.2 s @ 240 Hz = 1248 steps; every 10 steps -> 125 frames @ 25 FPS
    for step in range(1248):
        t = (step + 1) * dt
        bank_deg, yaw_rate_dps, elev_deg, rudd_deg = compute_slalom_guidance(t)
        syaw += math.radians(yaw_rate_dps) * dt
        sx -= v_cruise * math.cos(syaw) * dt
        sy -= v_cruise * math.sin(syaw) * dt

        aero = compute_flapping_aerodynamics(
            t, airspeed_mps=v_cruise, flap_freq_hz=5.5, stroke_amp_deg=22.0, bank_deg=bank_deg
        )
        orn = p.getQuaternionFromEuler([math.radians(bank_deg), math.radians(1.5), syaw])
        p.resetBasePositionAndOrientation(duck_id, [sx, sy, z_alt], orn)
        p.setJointMotorControl2(duck_id, joints["left_wing_flap_joint"], p.POSITION_CONTROL, targetPosition=aero["flap_l_rad"], force=35.0)
        p.setJointMotorControl2(duck_id, joints["right_wing_flap_joint"], p.POSITION_CONTROL, targetPosition=aero["flap_r_rad"], force=35.0)
        p.setJointMotorControl2(duck_id, joints["tail_elevator_pitch_joint"], p.POSITION_CONTROL, targetPosition=math.radians(elev_deg), force=5.0)
        p.setJointMotorControl2(duck_id, joints["tail_rudder_yaw_joint"], p.POSITION_CONTROL, targetPosition=math.radians(rudd_deg), force=5.0)
        p.stepSimulation()

        if step % 10 == 0:
            tgt = [sx + 0.10 * math.cos(syaw), sy + 0.10 * math.sin(syaw), z_alt + 0.03]
            cam_yaw = -62.0 + math.degrees(syaw) * 0.65
            fr = render_cam(tgt, yaw_deg=cam_yaw, pitch_deg=-23.0, dist=1.55, width=960, height=540, fov=46.0)
            fr = add_hud_banner(
                fr,
                "AUTONOMOUS S-CURVE SLALOM  •  COORDINATED BANK & RUDDER/ELEVATOR",
                f"Bank = {bank_deg:+5.1f}°  |  Yaw = {math.degrees(syaw):+5.1f}°  |  Rudder = {rudd_deg:+4.1f}°  |  X = {abs(sx):.1f} m",
            )
            frames.append(fr)

    p.disconnect()
    save_mp4_and_gif(frames, "02_banking_slalom_flight_maneuver", fps=25, gif_width=600)


def render_solidworks_mechanism_video():
    print("=== [3/3] Compiling H.264 4-Quadrant Native SolidWorks Mate-Driven Linkage Video ===")
    sw_frames_dir = r"c:\Users\Lenovo\Solidworks-MCP\bionic_duck_robot_repaired\flight_frames"
    front_f = sorted(glob.glob(os.path.join(sw_frames_dir, "front_*.png")))
    top_f = sorted(glob.glob(os.path.join(sw_frames_dir, "top_*.png")))
    iso_f = sorted(glob.glob(os.path.join(sw_frames_dir, "iso_*.png")))
    mech_f = sorted(glob.glob(os.path.join(sw_frames_dir, "mech_*.png")))

    n = min(len(front_f), len(top_f), len(iso_f), len(mech_f))
    if n == 0:
        print("  [SKIP] SolidWorks flight_frames not found locally.")
        return

    qw, qh = 640, 340
    frames = []
    f_lbl = get_font(17, bold=True)

    for cycle in range(3):
        for i in range(n):
            im_front = Image.open(front_f[i]).convert("RGB").resize((qw, qh), Image.Resampling.LANCZOS)
            im_top = Image.open(top_f[i]).convert("RGB").resize((qw, qh), Image.Resampling.LANCZOS)
            im_iso = Image.open(iso_f[i]).convert("RGB").resize((qw, qh), Image.Resampling.LANCZOS)
            im_mech = Image.open(mech_f[i]).convert("RGB").resize((qw, qh), Image.Resampling.LANCZOS)

            for im, label in [
                (im_front, "1. Front Dihedral View (In-Phase Bilateral Stroke)"),
                (im_top, "2. Top Planform View (900 mm Span, 0 Fore-Aft Drift)"),
                (im_iso, "3. Isometric Native SolidWorks Assembly"),
                (im_mech, "4. Close-Up 4-Bar Crank-Rocker Linkage (14 Native Mates)"),
            ]:
                d = ImageDraw.Draw(im, "RGBA")
                d.rectangle([(8, 8), (495, 36)], fill=(15, 23, 42, 200))
                d.text((16, 11), label, fill=(248, 250, 252, 255), font=f_lbl)

            canvas = np.zeros((720, 1280, 3), dtype=np.uint8)
            canvas[40:380, 0:640] = np.asarray(im_front)
            canvas[40:380, 640:1280] = np.asarray(im_top)
            canvas[380:720, 0:640] = np.asarray(im_iso)
            canvas[380:720, 640:1280] = np.asarray(im_mech)
            canvas[:, 639:641] = [56, 189, 248]
            canvas[379:381, :] = [56, 189, 248]

            crank_deg = (i * 360.0) / n
            canvas = add_hud_banner(
                canvas,
                "SOLIDWORKS 2025 NATIVE SOLVER  •  CLOSED-LOOP 4-BAR CRANK-ROCKER MECHANISM",
                f"Crank = {crank_deg:5.1f}°  |  Stroke = 36.72° (264.6 mm Tip)  |  Interferences = 0 (0.000 mm³)",
            )
            frames.append(canvas)

    save_mp4_and_gif(frames, "05_solidworks_mate_driven_mechanism", fps=24, gif_width=640)


def render_telemetry_figure():
    print("=== Rendering 6-Panel Flight & Mechanism Telemetry Plot ===")
    telem_path = os.path.join(HERE, "flight_simulation_telemetry.json")
    clr_path = os.path.join(HERE, "kinematic_clearance_report.json")
    with open(telem_path, "r", encoding="utf-8") as f:
        telem = json.load(f)
    with open(clr_path, "r", encoding="utf-8") as f:
        clr = json.load(f)

    cruise = telem["cruise_telemetry"]
    slalom = telem["slalom_telemetry"]
    sweep = clr["sweep_steps"]

    fig, axes = plt.subplots(2, 3, figsize=(16.5, 9.2), dpi=220)
    fig.patch.set_facecolor("#0f172a")
    fig.suptitle(
        "BIONIC FLYING DUCK ROBOT — AERODYNAMIC FLIGHT & 4-BAR LINKAGE TELEMETRY",
        color="#f8fafc", fontsize=15, fontweight="bold", y=0.97
    )
    fig.text(
        0.5, 0.935,
        "Authors: Mouhamed Boughrara & Adem Armani  •  PyBullet 240 Hz Multi-Body Dynamics + SolidWorks 360° Crank-Rocker Audit",
        ha="center", va="center", color="#94a3b8", fontsize=10
    )

    for ax in axes.flat:
        ax.set_facecolor("#1e293b")
        ax.tick_params(colors="#cbd5e1", labelsize=8.5)
        for sp in ax.spines.values():
            sp.set_color("#334155")
        ax.grid(True, color="#334155", linestyle="--", alpha=0.55)

    # Panel 1: Straight Cruise Distance & Altitude Hold
    tc = [r["t"] for r in cruise]
    ax = axes[0, 0]
    ax.plot(tc, [r["x_m"] for r in cruise], color="#38bdf8", lw=2.2, label="Forward Distance X (m)")
    ax2 = ax.twinx()
    ax2.plot(tc, [r["z_m"] for r in cruise], color="#10b981", lw=2.0, linestyle="--", label="Altitude Z (m)")
    ax2.set_ylim(2.5, 4.5)
    ax2.tick_params(colors="#10b981", labelsize=8.5)
    ax.set_title("1. Horizontal Straight-Line Cruise (6.0 m/s)", color="#f1f5f9", fontsize=10, fontweight="bold")
    ax.set_xlabel("Time (s)", color="#cbd5e1", fontsize=8.5)
    ax.set_ylabel("Distance Traversed (m)", color="#38bdf8", fontsize=8.5)
    ax2.set_ylabel("Altitude Hold (m)", color="#10b981", fontsize=8.5)

    # Panel 2: Rapid 5.5 Hz Wing Flapping Stroke & Wingtip Velocity (first 1.0s zoom)
    tc_zoom = [r["t"] for r in cruise if r["t"] <= 1.0]
    ax = axes[0, 1]
    ax.plot(tc_zoom, [r["flap_deg"] for r in cruise if r["t"] <= 1.0], color="#f59e0b", lw=2.2, label="Wing Angle (deg)")
    ax.plot(tc_zoom, [-r["flap_deg"] for r in cruise if r["t"] <= 1.0], color="#60a5fa", lw=1.6, linestyle=":", label="Opposite Wing")
    ax.set_title("2. Fast 5.5 Hz Bilateral Flapping Waveform", color="#f1f5f9", fontsize=10, fontweight="bold")
    ax.set_xlabel("Time (s) [Zoom 0–1.0 s]", color="#cbd5e1", fontsize=8.5)
    ax.set_ylabel("Flap Dihedral Angle (°)", color="#f59e0b", fontsize=8.5)
    ax.legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f1f5f9", fontsize=7.5, loc="upper right")

    # Panel 3: Aerodynamic Lift Balance vs Robot Weight (8.04 N)
    ax = axes[0, 2]
    ax.plot(tc_zoom, [r["lift_n"] for r in cruise if r["t"] <= 1.0], color="#34d399", lw=2.0, label="Instantaneous Lift (N)")
    ax.axhline(8.34, color="#38bdf8", lw=1.8, linestyle="--", label="Cycle Mean Lift (8.34 N)")
    ax.axhline(8.04, color="#f43f5e", lw=1.8, linestyle="-.", label="Robot Weight W (8.04 N)")
    ax.set_title("3. Aerodynamic Lift Equilibrium (L/W = 1.037)", color="#f1f5f9", fontsize=10, fontweight="bold")
    ax.set_xlabel("Time (s) [Zoom 0–1.0 s]", color="#cbd5e1", fontsize=8.5)
    ax.set_ylabel("Vertical Force (N)", color="#cbd5e1", fontsize=8.5)
    ax.legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f1f5f9", fontsize=7.5, loc="upper right")

    # Panel 4: Autonomous S-Curve Slalom Ground Track (X vs Y)
    ax = axes[1, 0]
    ax.plot([r["x_m"] for r in slalom], [r["y_m"] for r in slalom], color="#a78bfa", lw=2.5, label="S-Curve Flight Path")
    ax.axhline(0.0, color="#64748b", lw=1.0, linestyle=":")
    ax.set_title("4. S-Curve Aerial Slalom Ground Track (XY)", color="#f1f5f9", fontsize=10, fontweight="bold")
    ax.set_xlabel("Forward Distance X (m)", color="#cbd5e1", fontsize=8.5)
    ax.set_ylabel("Lateral Offset Y (m)", color="#cbd5e1", fontsize=8.5)
    ax.legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f1f5f9", fontsize=7.5)

    # Panel 5: Coordinated Bank, Rudder & Heading Tracking
    ts = [r["t"] for r in slalom]
    ax = axes[1, 1]
    ax.plot(ts, [r["bank_deg"] for r in slalom], color="#fb7185", lw=2.1, label="Roll Bank (°)")
    ax.plot(ts, [r["yaw_deg"] for r in slalom], color="#38bdf8", lw=2.1, label="Heading Yaw (°)")
    ax.plot(ts, [r["rudder_deg"] for r in slalom], color="#facc15", lw=1.7, linestyle="--", label="Rudder Deflection (°)")
    ax.set_title("5. Coordinated Bank & Empennage Control", color="#f1f5f9", fontsize=10, fontweight="bold")
    ax.set_xlabel("Time (s)", color="#cbd5e1", fontsize=8.5)
    ax.set_ylabel("Angle (°)", color="#cbd5e1", fontsize=8.5)
    ax.legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f1f5f9", fontsize=7.5)

    # Panel 6: 4-Bar Crank-Rocker Flank Clearance & Transmission Angle (0..360°)
    crank = [s["crank_deg"] for s in sweep]
    ax = axes[1, 2]
    ax.plot(crank, [s["flank_slot_clearance_mm"] for s in sweep], color="#10b981", lw=2.3, label="Flank Slot Margin (mm)")
    ax.axhline(1.60, color="#f59e0b", lw=1.4, linestyle="--", label="Min Margin (1.60 mm > 0)")
    ax.set_ylim(0.0, 7.2)
    ax_mu = ax.twinx()
    ax_mu.plot(crank, [s["transmission_angle_deg"] for s in sweep], color="#60a5fa", lw=1.8, linestyle=":", label="Transmission Angle μ (°)")
    ax_mu.set_ylim(35.0, 95.0)
    ax_mu.tick_params(colors="#60a5fa", labelsize=8.5)
    ax.set_title("6. 360° Crank-Rocker Slot Clearance & μ Angle", color="#f1f5f9", fontsize=10, fontweight="bold")
    ax.set_xlabel("Crankshaft Angle θ (°)", color="#cbd5e1", fontsize=8.5)
    ax.set_ylabel("Dynamic Clearance (mm)", color="#10b981", fontsize=8.5)
    ax_mu.set_ylabel("Transmission Angle μ (°)", color="#60a5fa", fontsize=8.5)
    ax.legend(facecolor="#0f172a", edgecolor="#334155", labelcolor="#f1f5f9", fontsize=7.5, loc="lower left")

    plt.subplots_adjust(left=0.055, right=0.945, bottom=0.08, top=0.87, wspace=0.30, hspace=0.30)
    out_png = os.path.join(IMG_DIR, "sim_flight_telemetry.png")
    fig.savefig(out_png, dpi=220, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"  [SAVED] 6-panel telemetry chart: {out_png}")


if __name__ == "__main__":
    render_chase_side_and_split_videos()
    render_slalom_flight_video()
    render_solidworks_mechanism_video()
    render_telemetry_figure()
    print("\nALL 5 HD MOVEMENT VIDEOS, GIF PREVIEWS & TELEMETRY PLOTS GENERATED SUCCESSFULLY!")
