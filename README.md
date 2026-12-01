# Bionic Flying Duck Robot

**Authors:** **Mouhamed Boughrara** & **Adem Armani**

An end-to-end biomimetic flapping-wing aerial robot (**`900 mm` wingspan**, **`300 mm` fuselage**, **`0.82 kg` ready-to-fly mass**) engineered natively in **SolidWorks 2025** (`24` mechanical mates, **`0.000 mm³` interference**), validated in **PyBullet `240 Hz` multi-body aerodynamic flight simulation**, equipped with a **3-domain `ESP32-WROOM-32` + `30A BLHeli ESC` + `MPU-6050` + `A3144` KiCad avionics architecture**, and packaged with **15 slicer-ready 3D-printable STL files** and **ESP32 flight control firmware**.

> **Full Engineering Project Report:** **[PDF Version](docs/Bionic_Flying_Duck_Robot_Report.pdf)** | **[Markdown Version](docs/Bionic_Flying_Duck_Robot_Report.md)**

---

## Movement Showcase (HD Videos & Animations)

| 1. Horizontal Steady Cruise — 3/4 Chase View (`6.0 m/s`, `5.5 Hz`) | 2. Autonomous S-Curve Banking Slalom Maneuver (`±18°` Bank) |
| :---: | :---: |
| ![Horizontal Cruise Chase View](media/gifs/01_horizontal_cruise_chase_view.gif) | ![Banking Slalom Flight Maneuver](media/gifs/02_banking_slalom_flight_maneuver.gif) |
| [Download HD MP4 (`1280×720`)](media/videos/01_horizontal_cruise_chase_view.mp4) | [Download HD MP4 (`960×540`)](media/videos/02_banking_slalom_flight_maneuver.mp4) |

| 3. Side Elevation — Level Pitch & `±22°` Wing Stroke | 4. Front Dihedral Symmetry & Top-Down `900 mm` Span Sweep |
| :---: | :---: |
| ![Side Profile Wing Stroke](media/gifs/03_side_profile_wing_stroke.gif) | ![Front and Top Wingspan Sweep](media/gifs/04_front_and_top_wingspan_sweep.gif) |
| [Download HD MP4 (`960×540`)](media/videos/03_side_profile_wing_stroke.mp4) | [Download HD MP4 (`960×540`)](media/videos/04_front_and_top_wingspan_sweep.mp4) |

### 5. Native SolidWorks 4-Quadrant Mate-Driven Crank-Rocker Mechanism (`360°` Closed-Loop Solver)

![SolidWorks Mate-Driven Mechanism](media/gifs/05_solidworks_mate_driven_mechanism.gif)

**[Download 4-Quadrant HD MP4 (`1280×720`)](media/videos/05_solidworks_mate_driven_mechanism.mp4)**

---

## Key Engineering Highlights

| Subsystem | Specification / Verified Result |
| :--- | :--- |
| **Mechanical CAD (`SolidWorks 2025`)** | `900 mm` wingspan (`2× 420 mm` wings), `300 × 60 × 67 mm` hollow fuselage, Mallard head fairing & active dual-axis tail; `24` native mates with **`0` interferences (`0.000 mm³`)** |
| **4-Bar Flapping Mechanism** | Transverse crank-rocker linkage (`R = 6.0 mm`, `Lc = 30.0 mm`, `Lr = 20.0 mm`, `F = 1` DOF); **`36.72°` symmetric stroke**, **`264.6 mm` tip sweep**, `0.00 mm` bilateral phase error, `μ_min = 54.1°`, `1.61 mm` min slot margin |
| **3D Printing (`cad/stl_3d_printing/`)** | `15` millimeter STL files (`20` printed parts total) pre-oriented flat on `Z = 0` (`LW-PLA` wings/tail + `PETG` drivetrain; `820 g` flying weight) |
| **Flight Simulation (`PyBullet 240 Hz`)** | Authoritative Z-up `bionic_flying_duck.urdf`; level horizontal cruise at **`6.00 m/s` (`21.6 km/h`)** and **`5.5 Hz`** flapping generates **`8.34 N` mean lift** (`W = 8.04 N`, `L/W = 1.037`) and **`1.22 N` net thrust**; `24.0 m` straight run + `35.3 m` S-curve slalom |
| **Electronics (`KiCad 10.0`)** | `3S 11.1V LiPo` + `30A BLHeli ESC (5V/3A BEC)` + `A2212 1000KV` outrunner + `ESP32-WROOM-32` + `2× MG90S` tail servos + `MPU-6050` IMU + `A3144` crank TDC Hall sensor + `ExpressLRS 2.4GHz` telemetry (`10.0–14.7 min` endurance) |
| **Firmware (`ESP32 Arduino & MicroPython`)** | ESC soft-arming (`1000 µs`), hardware PWM throttle & tail stabilization, `IRAM_ATTR` Hall stroke-rate sensing, `10.5 V` LiPo cutoff alarm, bench calibration sketch, and interactive Serial CLI |

---

## Repository Structure

```text
bionic-duck-robot/
├── README.md                                        # Project overview & showcase (this file)
├── docs/
│   ├── Bionic_Flying_Duck_Robot_Report.pdf          # Publication-grade PDF Report (Mouhamed Boughrara & Adem Armani)
│   ├── Bionic_Flying_Duck_Robot_Report.md           # Markdown Engineering Report
│   └── images/                                      # CAD views, 15-part STL overview, flight telemetry, schematics
├── media/
│   ├── videos/                                      # 5 H.264 HD MP4 movement videos (chase, slalom, side, split, SW linkage)
│   └── gifs/                                        # 5 looping GIF previews
├── cad/
│   ├── solidworks/                                  # Bionic_Flying_Duck.SLDASM + 2 subassemblies + 20 .SLDPRT files
│   ├── step/                                        # Bionic_Flying_Duck.STEP universal AP214 CAD export
│   └── stl_3d_printing/                             # 15 millimeter STLs (flat on Z=0) + 3D_PRINTING_GUIDE.md
├── simulation/
│   ├── bionic_flying_duck.urdf                      # Authoritative Z-up 7-link / 4-DOF URDF articulation
│   ├── sim_meshes/                                  # Authentic SolidWorks meshes for URDF & PyBullet
│   ├── flight_controller.py                         # 4-bar crank-rocker solver, blade-element aerodynamics & slalom guidance
│   ├── run_interactive_3d_simulation.py             # Real-time interactive PyBullet OpenGL 3D flight simulator
│   ├── verify_flight_and_clearance.py               # Automated 360° clearance sweep & 240 Hz flight verification
│   ├── render_movement_videos.py                    # Reproducible multi-angle MP4, GIF & 6-panel telemetry renderer
│   ├── flight_simulation_telemetry.json             # Verified cruise & slalom flight telemetry log
│   └── kinematic_clearance_report.json              # Verified 36-step crank-rocker clearance report
├── electronics/
│   ├── kicad/                                       # KiCad 10.0 project, schematic (.kicad_sch) & vector SVGs
│   ├── bionic_duck_bom.csv                          # Complete structured Bill of Materials (CSV)
│   ├── CIRCUIT_AND_COMPONENTS_GUIDE.html            # Standalone browser-viewable circuit & pinout reference
│   └── generate_duck_diagrams.py                    # Reproducible schematic & architecture diagram generator
└── firmware/
    ├── bionic_duck_flight_controller/               # Production ESP32 Arduino C++ flight controller sketch
    ├── servo_and_esc_calibration/                   # Bench MG90S servo centering & ESC safe-arm sketch
    ├── micropython/                                 # MicroPython ESP32 control script
    └── FIRMWARE_README.md                           # Flashing & Serial Monitor command instructions
```

---

## Visual Overview

### 3D Mechanical Assembly & Printable STL Suite
| Native SolidWorks Assembly (Isometric) | Peak Upstroke (`+18.4°` Mate-Driven Solver) |
| :---: | :---: |
| ![CAD Isometric](docs/images/cad_iso.png) | ![CAD Upstroke](docs/images/cad_flap_upstroke.png) |

![15-Panel 3D Printable STL Suite](docs/images/stl_parts_overview.png)

### Flight Dynamics & Linkage Telemetry
![6-Panel Aerodynamic Flight & Linkage Telemetry](docs/images/sim_flight_telemetry.png)

### Avionics Schematic & Fuselage Wiring Harness
| Component-Level Circuit Schematic | Physical Fuselage Wiring Harness |
| :---: | :---: |
| ![Circuit Schematic](docs/images/circuit_schematic.png) | ![Wiring Harness](docs/images/wiring_harness_diagram.png) |

---

## Quick Start

### 1. Run the Real-Time 3D Interactive Flight Simulation (`PyBullet`)
```bash
pip install pybullet numpy pillow
python simulation/run_interactive_3d_simulation.py
```
Use the right-hand sliders to tune **Flight Speed (`2–12 m/s`)**, **Flap Frequency (`2–8 Hz`)**, **Flap Amplitude (`10–32°`)**, **Altitude (`1–8 m`)**, **Turn Bank (`±25°`)**, and **Chase Cam**.

To run automated `360°` clearance & `240 Hz` aerodynamic flight verification:
```bash
python simulation/verify_flight_and_clearance.py
```

To regenerate all 5 HD MP4 movement videos, GIFs, and the 6-panel telemetry chart:
```bash
pip install imageio imageio-ffmpeg matplotlib
python simulation/render_movement_videos.py
```

### 2. 3D Print the Airframe
Load the `15` millimeter STLs from [`cad/stl_3d_printing/`](cad/stl_3d_printing/) into Cura, PrusaSlicer, OrcaSlicer, or Bambu Studio and follow [`3D_PRINTING_GUIDE.md`](cad/stl_3d_printing/3D_PRINTING_GUIDE.md) (`20` printed parts total).

### 3. Flash the ESP32 Flight Controller
1. Open [`firmware/servo_and_esc_calibration/servo_and_esc_calibration.ino`](firmware/servo_and_esc_calibration/servo_and_esc_calibration.ino) in Arduino IDE (`Board: ESP32 Dev Module`, library: `ESP32Servo`) to center the elevator (`94°`) and rudder (`90°`) servos before fastening the `P12` pushrods.
2. Flash [`firmware/bionic_duck_flight_controller/bionic_duck_flight_controller.ino`](firmware/bionic_duck_flight_controller/bionic_duck_flight_controller.ino) and open Serial Monitor (`115200 baud`) to send `ARM`, `FLAP`, `PITCH <deg>`, `YAW <deg>`, or `STOP`.

---

## Authors & Credits

Designed, simulated, and documented by **Mouhamed Boughrara** and **Adem Armani**.
