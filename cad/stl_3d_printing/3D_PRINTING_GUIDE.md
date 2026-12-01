# Bionic Flying Duck Robot — 3D Printing & Fabrication Guide

**Authors:** **Mouhamed Boughrara** & **Adem Armani**

All `15` structural STL files (`20` printed parts total) in this folder are exported in **millimeters**, centered at `(X=0, Y=0)`, and pre-oriented **flat on the build plate (`Z = 0.00 mm`)** for immediate slicing in **Cura**, **PrusaSlicer**, **OrcaSlicer**, or **Bambu Studio**.

| STL Filename | Component | Print Qty | Bounding Box (`X × Y × Z mm`) | Material | Layer Height | Infill |
| :--- | :--- | :---: | :---: | :--- | :---: | :---: |
| `01_P01_fuselage_shell_x1.stl` | P01 Fuselage Shell | `1` | `300.0 × 60.0 × 67.0` | PLA / PETG | `0.16–0.20 mm` | 15% Gyroid |
| `02_P02_left_wing_x1.stl` | P02 Left Wing (420mm) | `1` | `150.9 × 436.0 × 10.0` | LW-PLA / Tough PLA | `0.16–0.20 mm` | 10% Grid |
| `03_P02_right_wing_x1.stl` | P02 Right Wing (420mm) | `1` | `150.9 × 425.0 × 10.0` | LW-PLA / Tough PLA | `0.16–0.20 mm` | 10% Grid |
| `04_P03_wing_root_bracket_x2.stl` | P03 Wing Root Bracket | `2` | `30.0 × 20.0 × 25.0` | PETG / CF-PLA | `0.16–0.20 mm` | 60% Gyroid |
| `05_P04_crankshaft_x1.stl` | P04 Crankshaft (R=6mm) | `1` | `54.0 × 16.5 × 12.0` | PETG / ABS | `0.16–0.20 mm` | 100% Solid |
| `06_P05_connecting_rod_x2.stl` | P05 Connecting Rod (30mm) | `2` | `37.5 × 8.0 × 3.5` | PETG / CF-PLA | `0.16–0.20 mm` | 100% Solid |
| `07_P06_rocker_arm_x2.stl` | P06 Rocker Arm (20mm) | `2` | `28.0 × 9.0 × 10.0` | PETG / CF-PLA | `0.16–0.20 mm` | 80% Solid |
| `08_P07_servo_bracket_x2.stl` | P07 MG90S Servo Bracket | `2` | `44.0 × 14.0 × 16.0` | PLA / PETG | `0.16–0.20 mm` | 35% Grid |
| `09_P08_tail_mount_x1.stl` | P08 Empennage Tail Mount | `1` | `28.0 × 20.0 × 14.0` | PETG / PLA+ | `0.16–0.20 mm` | 40% Gyroid |
| `10_P08_tail_horizontal_x1.stl` | P08 Horizontal Elevator | `1` | `65.0 × 100.0 × 2.0` | LW-PLA / PLA | `0.16–0.20 mm` | 10% Grid |
| `11_P08_tail_vertical_x1.stl` | P08 Vertical Fin Rudder | `1` | `38.0 × 55.0 × 2.5` | LW-PLA / PLA | `0.16–0.20 mm` | 10% Grid |
| `12_P09_head_and_neck_x1.stl` | P09 Mallard Head & Beak | `1` | `72.0 × 24.0 × 55.0` | Silk Emerald PLA | `0.16–0.20 mm` | 12% Gyroid |
| `13_P10_brushless_motor_mount_x1.stl` | P10 A2212 Motor Bulkhead | `1` | `50.0 × 36.0 × 6.0` | PETG / ABS | `0.16–0.20 mm` | 60% Gyroid |
| `14_P11_electronics_bay_cover_x1.stl` | P11 Dorsal Hatch Cover | `1` | `120.0 × 40.0 × 2.5` | PLA / PETG | `0.16–0.20 mm` | 20% Grid |
| `15_P12_tail_linkage_x2.stl` | P12 Tail Control Linkage | `2` | `37.0 × 6.0 × 2.5` | PETG / CF-PLA | `0.16–0.20 mm` | 100% Solid |

## Fabrication & Assembly Notes
- **Target Ready-to-Fly Mass:** `820 g` (`0.82 kg`, including `3S 1500 mAh` LiPo battery and avionics).
- **Aerodynamic Surfaces (`P02` Wings, `P08` Tail):** Print in **LW-PLA** (foaming lightweight PLA) or thin-wall Tough PLA (`2` perimeters) to minimize rotational inertia during `5.5 Hz` flapping.
- **4-Bar Flapping Drivetrain (`P04` Crankshaft, `P05` Connecting Rods, `P06` Rocker Arms, `P03` Brackets, `P10` Motor Bulkhead):** Print in **PETG** or **CF-PLA** (`4–5` walls, `80–100%` infill) for cyclic fatigue strength and thermal stability near the `A2212 1000KV` outrunner motor.
- **Hardware Fasteners:** Uses `Ø3.0 mm` stainless steel dowel pins / M3 shoulder screws for the wing root pivots and crank-rocker joints (`X = 105..145 mm`).
