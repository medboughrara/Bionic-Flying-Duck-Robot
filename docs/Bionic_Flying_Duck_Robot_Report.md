# Bionic Flying Duck Robot — Engineering Design, Kinematic Flapping, Flight Simulation & Avionics Report

### Prepared by **Mouhamed Boughrara** & **Adem Armani**

**Project Repository:** `bionic-duck-robot`  
**CAD Platform:** SolidWorks 2025 (`Bionic_Flying_Duck.SLDASM` / `STEP` / Slicer-Ready `STL`)  
**Simulation Engine:** PyBullet (`240 Hz` Multi-Body URDF Aerodynamics) & SolidWorks Native `360°` Mate Solver  
**Electronics & Firmware:** KiCad `10.0` Schematic (`ESP32-WROOM-32` + `30A BLHeli ESC` + `MPU-6050` + `A3144` Hall Sync)

---

## 1. Project Overview & Engineering Objectives

This engineering report presents the end-to-end mechanical, kinematic, aerodynamic, electronic, and embedded software development of the **Bionic Flying Duck Robot**, designed and validated by **Mouhamed Boughrara** and **Adem Armani**. Unlike fixed-wing drones with static decorative wings, this biomimetic ornithopter achieves forward propulsion and sustained lift through **mechanically coupled flapping wings** spanning **`900 mm`** across a streamlined **`300 mm`** Mallard-inspired airframe, stabilized in pitch and yaw by an active dual-servo empennage.

### Core Engineering Milestones Achieved

1. **Collision-Free Native SolidWorks CAD Assembly**: Modeled `17` native SolidWorks parts across `3` hierarchical assemblies (`Bionic_Flying_Duck.SLDASM`, `wing_mechanism_subassembly.SLDASM`, `tail_control_subassembly.SLDASM`) constrained by `24` native mechanical mates. Remediated `51` initial baseline clashes (`18,201.36 mm³`) down to **`0` SolidWorks interferences (`0.000 mm³`)**.
2. **Closed-Loop 4-Bar Crank-Rocker Flapping Drivetrain**: Engineered a single-motor (`A2212 1000KV`), single-DOF (`F = 1` Grübler-Kutzbach mobility) transverse crank-rocker linkage (`R = 6.00 mm`, `Lc = 30.00 mm`, `Lr = 20.00 mm`) driving both `420 mm` wings in exact bilateral phase (`0.00 mm` left/right synchronization error, `36.72°` native CAD stroke, `264.6 mm` vertical tip sweep, minimum transmission angle `μ_min = 54.1°`, minimum flank slot clearance `1.61 mm`).
3. **Slicer-Ready 3D Printing Package**: Prepared and verified all `15` structural STL files (`20` printed parts total) in millimeters, pre-oriented flat on the `Z = 0` build plate for lightweight `LW-PLA` aero surfaces and fatigue-resistant `PETG` drivetrain links (`820 g` ready-to-fly mass).
4. **Horizontal Multi-Body Flight Simulation & HD Movement Videos**: Formulated the Z-up `bionic_flying_duck.urdf` articulation, validated horizontal steady cruise (`6.00 m/s` / `21.6 km/h` at `Z = 3.50 m` altitude and `5.5 Hz` flapping with `8.34 N` mean lift balancing `8.04 N` weight) plus coordinated `±18°` banking S-curve slalom flight, and rendered **five HD MP4 movement videos** with looping GIF previews.
5. **Isolated 3-Domain Avionics & ESP32 Flight Firmware**: Designed the `3S 11.1V LiPo` -> `30A BLHeli ESC (5V/3A BEC)` -> `ESP32-WROOM-32 (3.3V LDO)` avionics architecture with `MPU-6050` IMU stabilization, `A3144` crankshaft top-dead-center (TDC) Hall phase sensing, `ExpressLRS 2.4GHz` telemetry, and ready-to-flash Arduino C++ / MicroPython firmware.

---

## 2. Mechanical CAD Architecture & Interference Audit (`SolidWorks`)

### 2.1 Primary Airframe Dimensional Envelope & Coordinate System

| Airframe Parameter | Target Constraint | Verified CAD Value | Engineering Notes |
| :--- | :---: | :---: | :--- |
| **Overall Wingspan** | `900 mm` | **`900.0 mm`** (`Z_sw = ±450 mm`) | `2× 420 mm` articulated wings + `60 mm` fuselage span |
| **Fuselage Shell Length (`P01`)** | `300 mm` | **`300.0 mm`** (`375 mm` w/ head & tail) | Hollow `1.2 mm` wall shell with internal equipment bays |
| **Fuselage Max Cross-Section** | `60 × 70 mm` | **`60.0 × 67.0 mm`** (`73 mm` w/ hatch) | Streamlined dorsal deck + ventral crank clearance pocket |
| **Maximum Wing Chord (`P02`)** | `~140 mm` | **`140.0 mm`** (`150.9 mm` w/ LE spar) | Elliptical Mallard planform + tapered leading-edge spar |
| **Empennage Surfaces (`P08`)** | `100 × 55 mm` | **`100.0 mm` H-span / `55.0 mm` V-fin** | Independent elevator pitch (`±25°`) & rudder yaw (`±20°`) |
| **Wing Root Hinges (`P03`)** | `X = 105 mm` | **`(105.0, ±30.0, 40.0) mm`** | Longitudinal `X`-axis revolute pins mirrored across centerplane |
| **Motor & Crank Axis (`P04/P10`)** | `X = 145 mm` | **`(145.0, 0.0, 35.0) mm`** | Direct `A2212` shaft drive on longitudinal centerplane |
| **Ready-to-Fly Mass (`m_total`)** | `≤ 0.85 kg` | **`0.820 kg` (`8.04 N`)** | CG positioned at `X = 115 mm` (wing quarter-chord) |

| Isometric Native SolidWorks Assembly | Front Dihedral View (`900 mm` Span) |
| :---: | :---: |
| ![SolidWorks Isometric](images/cad_iso.png) | ![SolidWorks Front](images/cad_front.png) |

| Side Elevation Profile (`300 mm` Fuselage) | Top Planform Orthographic View |
| :---: | :---: |
| ![SolidWorks Side](images/cad_side.png) | ![SolidWorks Top](images/cad_top.png) |

### 2.2 Four-Bar Crank-Rocker Wing-Flapping Drivetrain

All flapping drivetrain links were modeled on the transverse `Y-Z` plane with revolute axes strictly parallel to the longitudinal `X`-axis, organized along a collision-free axial stackup (`X = 105 mm` wing root brackets -> `X = 118 mm` rocker hubs -> `X = 128 mm` left con-rod -> `X = 134 mm` right con-rod -> `X = 142 mm` crank web -> `X = 145 mm` motor bulkhead):

`A2212 Brushless Motor -> P04 Crankshaft (R = 6.00 mm) -> Dual P05 Connecting Rods (Lc = 30.00 mm) -> Dual P06 Rocker Arms (Lr = 20.00 mm) -> P02 Left & Right Wings (420 mm Half-Span)`

- **Spatial Grübler-Kutzbach Mobility**: With grounded frame (`P01/P03/P10`), `1` crank, `2` connecting rods, and `2` rocker-wing assemblies joined by `7` coaxial hinge constraints, the drivetrain exhibits **exact single-DOF closed-loop coupling (`F = 1`)** prior to motor actuation.
- **Bilateral Synchronization**: Stepping `Crank_Angle_Driver` across `0°–360°` in `SolidWorks` (`ModelDoc2::ForceRebuild3`) produced a symmetric **`36.72°` stroke (`-18.33°` to `+18.39°`)** and **`264.57 mm` vertical wingtip travel** with **`0.00 mm` bilateral phase error** between left and right wingtips at both Top Dead Center (`+163.11 mm`) and Bottom Dead Center (`-82.37 mm`).
- **Native Interference Audit**: Executing `InterferenceDetectionManager` across all `24` assembly mates and `17` parts confirmed **`0` interferences (`0.000 mm³`)**, down from `51` clashes (`18,201.36 mm³`) prior to bay repackaging and flank-slot relief cuts.

| Peak Upstroke (`+18.4°` TDC) | Neutral Horizon Mid-Stroke (`0.0°`) | Peak Downstroke (`-18.3°` BDC) |
| :---: | :---: | :---: |
| ![Peak Upstroke](images/cad_flap_upstroke.png) | ![Neutral Stroke](images/cad_flap_neutral.png) | ![Peak Downstroke](images/cad_flap_downstroke.png) |

---

## 3. 3D Printing & Lightweight Airframe Suite (`cad/stl_3d_printing/`)

Every structural part in `cad/stl_3d_printing/` (`15` STL files = `20` printed parts) is reconstructed and verified in **millimeters**, centered in `X/Y`, and seated flat on **`Z = 0.00 mm`** for direct slicing:

![15-Panel 3D Printable STL Suite](images/stl_parts_overview.png)

| STL File | Qty | Bounding Box (`X × Y × Z mm`) | Material | Infill | Structural Function |
| :--- | :---: | :---: | :--- | :---: | :--- |
| `01_P01_fuselage_shell_x1.stl` | `1` | `300.0 × 60.0 × 67.0` | PLA / PETG | `15%` Gyroid | Central monocoque body & equipment bays |
| `02_P02_left_wing_x1.stl` | `1` | `150.9 × 436.0 × 10.0` | LW-PLA | `10%` Grid | Port flapping wing w/ integrated LE spar |
| `03_P02_right_wing_x1.stl` | `1` | `150.9 × 425.0 × 10.0` | LW-PLA | `10%` Grid | Starboard flapping wing w/ LE spar |
| `04_P03_wing_root_bracket_x2.stl` | `2` | `30.0 × 20.0 × 25.0` | PETG / CF-PLA | `60%` Gyroid | Fixed `Ø3.0 mm` wing hinge towers |
| `05_P04_crankshaft_x1.stl` | `1` | `54.0 × 16.5 × 12.0` | PETG / ABS | `100%` Solid | `R = 6.0 mm` throw eccentric crankshaft |
| `06_P05_connecting_rod_x2.stl` | `2` | `37.5 × 8.0 × 3.5` | PETG / CF-PLA | `100%` Solid | `Lc = 30.0 mm` push-pull connecting rods |
| `07_P06_rocker_arm_x2.stl` | `2` | `28.0 × 9.0 × 10.0` | PETG / CF-PLA | `80%` Solid | `Lr = 20.0 mm` bellcrank rocker arms |
| `08_P07_servo_bracket_x2.stl` | `2` | `44.0 × 14.0 × 16.0` | PLA / PETG | `35%` Grid | Tail `MG90S` micro-servo mounting frames |
| `09_P08_tail_mount_x1.stl` | `1` | `28.0 × 20.0 × 14.0` | PETG / PLA+ | `40%` Gyroid | Aft empennage saddle mount |
| `10_P08_tail_horizontal_x1.stl` | `1` | `65.0 × 100.0 × 2.0` | LW-PLA | `10%` Grid | Pitch elevator control surface |
| `11_P08_tail_vertical_x1.stl` | `1` | `38.0 × 55.0 × 2.5` | LW-PLA | `10%` Grid | Directional rudder vertical fin |
| `12_P09_head_and_neck_x1.stl` | `1` | `72.0 × 24.0 × 55.0` | Silk Emerald PLA | `12%` Gyroid | Aerodynamic Mallard head & bill fairing |
| `13_P10_brushless_motor_mount_x1.stl` | `1` | `50.0 × 36.0 × 6.0` | PETG / ABS | `60%` Gyroid | `A2212` motor bulkhead (`Ø6 mm` center bore) |
| `14_P11_electronics_bay_cover_x1.stl` | `1` | `120.0 × 40.0 × 2.5` | PLA / PETG | `20%` Grid | Louvered dorsal avionics access hatch |
| `15_P12_tail_linkage_x2.stl` | `2` | `37.0 × 6.0 × 2.5` | PETG / CF-PLA | `100%` Solid | `31.0 mm` c-to-c elevator/rudder pushrods |

---

## 4. Multi-Body Flight Simulation & Movement Video Analysis

### 4.1 Spatial Frame Alignment & Quasi-Steady Ornithopter Aerodynamics

Because SolidWorks defines `+Y` vertical and `Z` lateral whereas physics engines (`PyBullet`, `ROS 2`, `Isaac Sim`) define `+Z` vertical upward and `Y` lateral, `simulation/bionic_flying_duck.urdf` applies an exact `+90°` roll transformation (`rpy="1.5707963 0 0"`) to each mesh. This places the duck in **true horizontal flight** (`Y_span ∈ [-423, +423] mm`, dorsal `+Z` up, flying forward along `-X`).

Cycle-averaged flapping lift and forward thrust are governed by quasi-steady blade-element aerodynamics incorporating plunge-induced leading-edge vortex (LEV) suction on the downstroke and passive washout feathering on the upstroke:

$$\bar{L} = \frac{1}{T} \int_0^T \frac{1}{2} \rho \, S \, C_L(\alpha_{\text{trim}} + \alpha_{\text{plunge}}) \left(V_\infty^2 + v_{\text{flap}}^2(t)\right) dt = 8.34\text{ N} > W = 8.04\text{ N}$$

$$\bar{T} = \frac{1}{T} \int_0^T \left(T_{\text{suction}}(v_{\text{flap}}) - D_{\text{parasitic}}(V_\infty)\right) dt = 1.22\text{ N}$$

### 4.2 Verified Flight Simulation Metrics (`240 Hz` PyBullet)

| Flight Benchmark Metric | Verified Value | Flight Regime / Condition |
| :--- | :---: | :--- |
| **Horizontal Cruising Airspeed (`V_∞`)** | **`6.00 m/s` (`21.6 km/h`)** | Straight-line level cruise at `Z = 3.50 m` altitude (`0.00 m` drift) |
| **Cruising Flap Frequency & Stroke** | **`5.5 Hz` (`±22.0°` dynamic)** | Peak wingtip speed **`6.38 m/s`**; `0` airframe self-collisions |
| **Cycle-Mean Aerodynamic Lift (`L_mean`)** | **`8.34 N`** (`L/W = 1.037`) | Cleanly supports `0.820 kg` (`8.04 N`) total ready-to-fly weight |
| **Cycle-Mean Net Forward Thrust (`T_mean`)** | **`1.22 N`** | Equilibrium cruise drag balance with `+4.2°` elevator pitch trim |
| **4.0 s Straight Cruise Distance** | **`24.00 m`** | Rock-steady heading (`0.00°` yaw/roll wobble) |
| **6.0 s S-Curve Slalom Navigation** | **`35.33 m` forward (`4.26 m` Y)** | Smooth `±18.0°` coordinated bank + active rudder/elevator turns |
| **360° Crank-Rocker Slot Clearance** | **`1.61 mm` minimum** (`0` clashes) | Minimum linkage transmission angle **`μ_min = 54.1°`** (`> 40°` safe) |

![PyBullet 3/4 Horizontal Flight Chase Snapshot](images/sim_flight_chase.png)

![6-Panel Aerodynamic Flight & Linkage Telemetry](images/sim_flight_telemetry.png)

### 4.3 Five HD Movement Videos (`media/videos/` & `media/gifs/`)

1. **HD 3/4 Chase Camera Horizontal Cruise (`1280×720`)** — [`01_horizontal_cruise_chase_view.mp4`](../media/videos/01_horizontal_cruise_chase_view.mp4)
2. **Autonomous S-Curve Banking Slalom Maneuver (`960×540`)** — [`02_banking_slalom_flight_maneuver.mp4`](../media/videos/02_banking_slalom_flight_maneuver.mp4)
3. **Side-Elevation Wing Stroke & Level Pitch Profile (`960×540`)** — [`03_side_profile_wing_stroke.mp4`](../media/videos/03_side_profile_wing_stroke.mp4)
4. **Synchronized Front Dihedral + Top-Down `900 mm` Span Split View (`960×540`)** — [`04_front_and_top_wingspan_sweep.mp4`](../media/videos/04_front_and_top_wingspan_sweep.mp4)
5. **SolidWorks 4-Quadrant Mate-Driven Crank-Rocker Linkage (`1280×720`)** — [`05_solidworks_mate_driven_mechanism.mp4`](../media/videos/05_solidworks_mate_driven_mechanism.mp4)

---

## 5. Avionics Architecture, Circuit Schematic & Power Budget

### 5.1 Three-Domain Isolated Power & Control Architecture

To prevent brush/commutation switching noise from corrupting inertial attitude estimation, the avionics (`electronics/kicad/bionic_duck_circuit.kicad_sch`) partition power into three isolated buses:
1. **High-Current `11.1V` Propulsion Bus (`3S LiPo`, `1500–2200 mAh 35C`)**: Protected by a `30A` blade fuse (`F1`), `40A` anti-spark master arm switch (`SW1`), and `1000 µF` low-ESR bulk capacitor (`C4`), feeding the `30A BLHeli ESC` (`U2_ESC`) and `A2212 1000KV` brushless flapping motor (`M1`).
2. **Regulated `5.0V / 3A` BEC Actuator Bus**: Powers the dual `MG90S` metal-gear tail servos (`SRV1` elevator, `SRV2` rudder), the `ExpressLRS 2.4GHz` CRSF receiver (`U5`), and the `ESP32` `VIN` rail.
3. **Clean `3.3V` Logic & Sensor Bus (`AMS1117-3.3` LDO)**: Supplies the `ESP32-WROOM-32` (`U1`), `MPU-6050` 6-DOF IMU (`U3` at CG `X = 110 mm`), and `A3144` crankshaft TDC Hall switch (`U4` triggered by `3×1.5 mm` N52 magnet `MAG1` on `P04`). A `30 kΩ / 10 kΩ (1%)` divider (`R1/R2` + `100 nF` filter `C1`) scales `V_BAT` by `1/4` (`12.6V -> 3.15V`) onto `GPIO34` (`ADC1_CH6`).

![Master Component-Level Circuit Schematic](images/circuit_schematic.png)

| System Power & Signal Block Diagram | Physical Fuselage Wiring Harness Map |
| :---: | :---: |
| ![System Block Diagram](images/circuit_block_diagram.png) | ![Visual Wiring Harness](images/wiring_harness_diagram.png) |

### 5.2 ESP32-WROOM-32 Pin Assignment & Endurance Budget

| ESP32 GPIO | Direction | Signal / Protocol | Connected Hardware | Operational Notes |
| :---: | :---: | :--- | :--- | :--- |
| **`GPIO16`** | `OUT` | `50 Hz` Servo/ESC PWM | `30A BLHeli ESC` (`U2_ESC`) | `1000 µs` Safe Stop; `1650 µs` = `5.5 Hz` Cruise |
| **`GPIO17`** | `OUT` | `50 Hz` Servo PWM | Elevator `MG90S` (`SRV1`) | `94°` (`+4.2°` pitch trim), `±25°` control range |
| **`GPIO18`** | `OUT` | `50 Hz` Servo PWM | Rudder `MG90S` (`SRV2`) | `90°` straight heading, `±20°` yaw range |
| **`GPIO19`** | `IN` | Falling-Edge Interrupt | `A3144` Crank Hall (`U4`) | Measures real-time flapping Hz & TDC wing phase |
| **`GPIO21 / 22`** | `I/O` | `400 kHz` I2C (`SDA/SCL`) | `MPU-6050` 6-DOF IMU (`U3`) | `4.7 kΩ` pullups (`R8/R9`), address `0x68` |
| **`GPIO13 / 14`** | `I/O` | `420 kbaud` UART2 CRSF | `ExpressLRS 2.4GHz RX` (`U5`) | Full-duplex RC commands + live Vbat telemetry |
| **`GPIO34`** | `IN` | `12-bit` Analog (`ADC1_CH6`) | `30kΩ / 10kΩ` Bat Sense | Triggers `GPIO5` alarm below `10.50 V` (`3.5V/cell`) |
| **`GPIO2 / 4 / 5`** | `OUT` | Digital Status Outputs | Arm / Flap / Low-Bat LEDs + Buzzer | Cockpit dorsal visual & audible flight status |

- **Flight Endurance**: At `5.5 Hz` steady horizontal cruise (`I_avg = 7.20 A`, `P_elec = 79.9 W` at `11.1 V` nominal) with an `80%` LiPo depth-of-discharge reserve, the standard `1500 mAh` pack delivers **`10.0 minutes` (`3.6 km` range)**, scaling to **`14.7 minutes` (`5.3 km` range)** with a `2200 mAh` 3S pack.

---

## 6. Embedded Flight Firmware (`firmware/`)

The repository includes three ready-to-deploy firmware targets:
1. **`firmware/servo_and_esc_calibration/servo_and_esc_calibration.ino`**: Bench alignment sketch that locks the ESC at `1000 µs` safe stop and centers `SRV1` (`94°`) and `SRV2` (`90°`) prior to fastening `P12` tail pushrods.
2. **`firmware/bionic_duck_flight_controller/bionic_duck_flight_controller.ino`**: Production ESP32 C++ flight controller featuring hardware PWM timers, `IRAM_ATTR` Hall TDC stroke frequency estimation with `80 ms` debounce, filtered `ADC1` battery protection (`10.5 V` cutoff warning), and interactive `115200 baud` Serial CLI (`ARM`, `FLAP`, `STOP`, `THROTTLE <us>`, `PITCH <deg>`, `YAW <deg>`).
3. **`firmware/micropython/duck_firmware.py`**: Rapid-prototyping MicroPython ESP32 control module for interactive REPL bench testing.

---

## 7. Conclusion & Credits

By integrating native zero-interference SolidWorks mechanism engineering, slicer-ready lightweight manufacturing meshes, multi-angle aerodynamic PyBullet flight verification, noise-isolated 3S avionics, and deterministic ESP32 flight control, the **Bionic Flying Duck Robot** establishes a complete, reproducible biomimetic aerial robotics platform.

**Designed, Simulated & Documented by Mouhamed Boughrara and Adem Armani.**
