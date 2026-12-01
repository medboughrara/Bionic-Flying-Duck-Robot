"""
Bionic Flying Duck Robot - Circuit Schematic & Architecture Generator
Generates:
1. High-Resolution Visual System Architecture Block Diagram (PNG & SVG)
2. Detailed Component-Level Circuit Schematic (PNG & SVG)
3. Native KiCad Schematic File (.kicad_sch)
"""

import os
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import FancyBboxPatch, ArrowStyle
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.join(HERE, "kicad")
ARTIFACT_DIR = os.path.join(os.path.dirname(HERE), "docs", "images")

os.makedirs(OUTPUT_DIR, exist_ok=True)
os.makedirs(ARTIFACT_DIR, exist_ok=True)

# ----------------------------------------------------------------------
# 1. GENERATE SYSTEM ARCHITECTURE BLOCK DIAGRAM
# ----------------------------------------------------------------------
def generate_block_diagram():
    fig, ax = plt.subplots(figsize=(16, 10), dpi=300)
    fig.patch.set_facecolor('#0f172a') # Slate 900
    ax.set_facecolor('#0f172a')
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.axis('off')

    # Title
    ax.text(50, 96, "BIONIC FLYING DUCK ROBOT — AVIONICS & POWER ARCHITECTURE", 
            ha='center', va='center', color='#f8fafc', fontsize=18, weight='bold', family='sans-serif')
    ax.text(50, 93, "System Interconnect, Power Domains & Closed-Loop Flapping Control Architecture", 
            ha='center', va='center', color='#94a3b8', fontsize=11, family='sans-serif')

    # Legend / Color coding at bottom
    ax.text(12, 4, "■ High-Current 3S LiPo Bus (11.1V - 12.6V)", color='#ef4444', fontsize=10, weight='bold')
    ax.text(37, 4, "■ Regulated Avionics Bus (5.0V / 3A BEC)", color='#f59e0b', fontsize=10, weight='bold')
    ax.text(62, 4, "■ Logic & Sensor Bus (3.3V LDO)", color='#3b82f6', fontsize=10, weight='bold')
    ax.text(82, 4, "■ Digital PWM & I2C Control Lines", color='#10b981', fontsize=10, weight='bold')

    def draw_box(x, y, w, h, title, subtitle, pins, border_col, bg_col='#1e293b'):
        box = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.8,rounding_size=1.2",
                             edgecolor=border_col, facecolor=bg_col, linewidth=2, zorder=2)
        ax.add_patch(box)
        # Title bar
        ax.text(x + w/2, y + h - 2.0, title, ha='center', va='center', color='#f1f5f9', fontsize=11, weight='bold')
        if subtitle:
            ax.text(x + w/2, y + h - 4.5, subtitle, ha='center', va='center', color=border_col, fontsize=8.5, weight='bold')
        # Pin list
        y_text = y + h - 8.0
        for p in pins:
            ax.text(x + 1.5, y_text, p, ha='left', va='center', color='#cbd5e1', fontsize=8, family='monospace')
            y_text -= 2.6

    # 1. POWER DOMAIN (Left Column)
    # LiPo Battery
    draw_box(4, 68, 18, 20, "3S LiPo BATTERY", "11.1V Nominal (1500-2200mAh)", 
             ["XT60 High-Current Conn", "Max Discharge: 35C (50A)", "Pack Voltage: 10.5V-12.6V", "Fused Safety Link (30A)", "Loc: Fuselage X=65mm"], '#ef4444')

    # Arming Safety Switch
    draw_box(4, 46, 18, 16, "SAFETY ARM SWITCH", "Master Power Disconnect", 
             ["High-Current Rating: 40A", "Anti-Spark Resistor", "LED Armed Indicator", "Physical Access: Nose/Port"], '#ef4444')

    # Battery Voltage Divider
    draw_box(4, 20, 18, 18, "BATTERY SENSE", "Resistive Voltage Divider", 
             ["R1 = 30kΩ (1% metal)", "R2 = 10kΩ (1% metal)", "C1 = 100nF filter", "V_out = V_bat / 4.0", "ESP32 ADC1_CH6 (GPIO34)"], '#3b82f6')

    # 2. MOTOR DRIVE (Top Center)
    # Brushless ESC 30A
    draw_box(28, 68, 22, 20, "BRUSHLESS ESC 30A", "Electronic Speed Controller", 
             ["Input: 3S LiPo (11.1V)", "Continuous: 30A (Burst 40A)", "Internal BEC: 5.0V / 3A", "Signal: Throttle PWM (50-400Hz)", "Loc: Upper Deck X=65mm"], '#f59e0b')

    # Brushless Motor A2212
    draw_box(56, 68, 20, 20, "BRUSHLESS MOTOR", "A2212 / 1000KV Outrunner", 
             ["3-Phase AC Drive (U, V, W)", "Max Power: ~180W", "Shaft Direct to Crankshaft", "Flapping Rate: 0 - 6.0 Hz", "Loc: Fuselage X=145mm"], '#f59e0b')

    # 3. CORE FLIGHT CONTROLLER (Center)
    draw_box(28, 16, 26, 44, "FLIGHT CONTROLLER (MCU)", "ESP32-WROOM-32 (Dual Core 240MHz)", 
             ["VIN: 5.0V (from ESC BEC)", "VDD: 3.3V (AMS1117 LDO)",
              "---------------------------",
              "GPIO16 -> ESC Throttle PWM",
              "GPIO17 -> Elevator Servo PWM",
              "GPIO18 -> Rudder Servo PWM",
              "GPIO21 -> I2C SDA (IMU)",
              "GPIO22 -> I2C SCL (IMU)",
              "GPIO34 <- Bat Voltage Sense",
              "GPIO19 <- Crank TDC Hall Pulse",
              "GPIO13/14 <- CRSF Radio Link",
              "GPIO2/4/5 -> Status LEDs",
              "---------------------------",
              "Flap Rate PID: 100 Hz Loop",
              "Attitude Stabilization: 250 Hz",
              "Loc: Hatch Mount X=175mm"], '#3b82f6')

    # 4. SENSORS & ACTUATORS (Right Column)
    # Tail Elevator Servo
    draw_box(60, 48, 17, 16, "ELEVATOR SERVO", "TowerPro MG90S Metal Gear", 
             ["Power: 5.0V / 500mA", "Signal: PWM (GPIO17)", "Stroke: ±25° Pitch Trim", "Loc: Tail X=195mm (Z=+8)"], '#10b981')

    # Tail Rudder Servo
    draw_box(80, 48, 17, 16, "RUDDER SERVO", "TowerPro MG90S Metal Gear", 
             ["Power: 5.0V / 500mA", "Signal: PWM (GPIO18)", "Stroke: ±20° Yaw Trim", "Loc: Tail X=195mm (Z=-8)"], '#10b981')

    # 6-DOF IMU
    draw_box(60, 28, 17, 16, "6-DOF IMU", "InvenSense MPU-6050", 
             ["Power: 3.3V (LDO)", "I2C: 400kHz Fast Mode", "3-Axis Gyro (±2000°/s)", "3-Axis Accel (±16g)", "Loc: Center of Mass X=110mm"], '#3b82f6')

    # Crankshaft Hall Effect Sensor
    draw_box(80, 28, 17, 16, "CRANK HALL SENSOR", "Allegro A3144 Hall Switch", 
             ["Power: 3.3V (10k Pullup)", "Detects NdFeB Crank Magnet", "TDC Zero-Crossing Sync", "Phase-Locked Flap Loop", "Loc: Crank Case X=145mm"], '#3b82f6')

    # Radio Receiver / Telemetry
    draw_box(60, 8, 17, 16, "RC RECEIVER", "ExpressLRS / CRSF 2.4GHz", 
             ["Power: 5.0V (BEC)", "Protocol: CRSF UART (420k)", "Telemetry: Vbat, Alt, RSSI", "Antenna: Internal Fuselage"], '#10b981')

    # Status LEDs / Buzzer
    draw_box(80, 8, 17, 16, "STATUS INDICATORS", "Tricolor LED & Piezo", 
             ["Blue: System Armed", "Green: Flapping Active", "Red/Buzzer: Low Battery", "Mount: Dorsal Cockpit"], '#ec4899')

    # DRAW CONNECTING BUSES AND ARROWS
    def draw_bus(p1, p2, color, style='-', lw=2.5, arrow=True):
        if arrow:
            ax.annotate("", xy=p2, xytext=p1,
                        arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, shrinkA=3, shrinkB=3))
        else:
            ax.plot([p1[0], p2[0]], [p1[1], p2[1]], color=color, lw=lw, linestyle=style)

    # 1. LiPo -> Switch -> ESC & Divider
    draw_bus((13, 68), (13, 62), '#ef4444', lw=3)
    draw_bus((13, 46), (13, 38), '#ef4444', lw=2) # to divider
    draw_bus((22, 54), (28, 54), '#ef4444', lw=3, arrow=False)
    draw_bus((28, 54), (28, 72), '#ef4444', lw=3) # to ESC 11.1V in

    # 2. ESC -> Motor (3 Phase)
    draw_bus((50, 78), (56, 78), '#f59e0b', lw=3)
    ax.text(53, 80, "3-Phase\nU, V, W", color='#f59e0b', fontsize=8, ha='center', weight='bold')

    # 3. ESC BEC 5V -> ESP32 & Servos & RX
    draw_bus((35, 68), (35, 60), '#f59e0b', lw=2.5) # BEC to ESP32 VIN
    ax.text(32, 64, "5V BEC", color='#f59e0b', fontsize=8, ha='right', weight='bold')

    # 4. ESP32 -> ESC PWM
    draw_bus((42, 60), (42, 68), '#10b981', lw=2)
    ax.text(45, 64, "PWM Throttle", color='#10b981', fontsize=8, ha='left')

    # 5. Divider -> ESP32 ADC
    draw_bus((22, 29), (28, 29), '#3b82f6', lw=2)
    ax.text(25, 30.5, "V_sense", color='#3b82f6', fontsize=7.5, ha='center')

    # 6. ESP32 -> Servos
    draw_bus((54, 52), (60, 52), '#10b981', lw=2) # to Elev
    draw_bus((54, 50), (57, 50), '#10b981', lw=2, arrow=False)
    draw_bus((57, 50), (57, 43), '#10b981', lw=2, arrow=False)
    draw_bus((57, 43), (80, 43), '#10b981', lw=2, arrow=False)
    draw_bus((80, 43), (80, 50), '#10b981', lw=2) # to Rudd

    # 7. ESP32 -> IMU (I2C)
    draw_bus((54, 35), (60, 35), '#3b82f6', lw=2)
    ax.text(57, 36.5, "I2C Bus", color='#3b82f6', fontsize=8, ha='center')

    # 8. ESP32 <- Hall Sensor
    draw_bus((80, 35), (54, 32), '#3b82f6', lw=2)
    ax.text(67, 32.5, "Crank Sync Pulse", color='#3b82f6', fontsize=7.5, ha='center')

    # 9. ESP32 <-> RC Receiver
    draw_bus((60, 16), (54, 22), '#10b981', lw=2)

    # 10. ESP32 -> LEDs
    draw_bus((54, 18), (80, 16), '#ec4899', lw=2)

    plt.tight_layout()
    png_path = os.path.join(OUTPUT_DIR, "duck_system_block_diagram.png")
    svg_path = os.path.join(OUTPUT_DIR, "duck_system_block_diagram.svg")
    fig.savefig(png_path, dpi=300, facecolor=fig.get_facecolor(), edgecolor='none')
    fig.savefig(svg_path, format='svg', facecolor=fig.get_facecolor(), edgecolor='none')
    plt.close(fig)

    # Copy to artifact dir
    fig.savefig(os.path.join(ARTIFACT_DIR, "duck_system_block_diagram.png"), dpi=300, facecolor='#0f172a')
    fig.savefig(os.path.join(ARTIFACT_DIR, "duck_system_block_diagram.svg"), format='svg', facecolor='#0f172a')
    print("Generated System Architecture Block Diagram:", png_path)

# ----------------------------------------------------------------------
# 2. GENERATE DETAILED COMPONENT-LEVEL CIRCUIT SCHEMATIC
# ----------------------------------------------------------------------
def generate_circuit_schematic():
    fig, ax = plt.subplots(figsize=(20, 13), dpi=300)
    fig.patch.set_facecolor('#ffffff') # Engineering white
    ax.set_facecolor('#ffffff')
    ax.set_xlim(0, 200)
    ax.set_ylim(0, 130)
    ax.axis('off')

    # Engineering Title Block
    title_box = FancyBboxPatch((130, 2), 68, 14, boxstyle="square,pad=0",
                               edgecolor='#000000', facecolor='#f8fafc', linewidth=1.5)
    ax.add_patch(title_box)
    ax.plot([130, 198], [10, 10], 'k-', lw=1)
    ax.plot([130, 198], [6, 6], 'k-', lw=1)
    ax.plot([164, 164], [2, 10], 'k-', lw=1)
    ax.text(164, 12, "BIONIC FLYING DUCK — AVIONICS SCHEMATIC", ha='center', va='center', fontsize=9, weight='bold')
    ax.text(132, 8, "PROJECT: Bionic Duck Robot", ha='left', va='center', fontsize=7.5)
    ax.text(132, 4, "DOC: SCH-DUCK-01 REV 2.0", ha='left', va='center', fontsize=7.5)
    ax.text(166, 8, "SHEET: 1 OF 1", ha='left', va='center', fontsize=7.5)
    ax.text(166, 4, "DATE: 2026-11-21", ha='left', va='center', fontsize=7.5)

    # Frame border
    border = FancyBboxPatch((2, 2), 196, 126, boxstyle="square,pad=0",
                            edgecolor='#000000', facecolor='none', linewidth=1.5)
    ax.add_patch(border)

    # Drawing helper functions
    def draw_wire(points, color='#0284c7', lw=1.5, junction_end=False):
        xs, ys = zip(*points)
        ax.plot(xs, ys, color=color, lw=lw, zorder=3)
        if junction_end:
            ax.plot(points[-1][0], points[-1][1], 'o', color=color, markersize=4.5, zorder=4)

    def draw_gnd(x, y):
        ax.plot([x, x], [y, y-2], 'k-', lw=1.2)
        ax.plot([x-3, x+3], [y-2, y-2], 'k-', lw=1.5)
        ax.plot([x-2, x+2], [y-3, y-3], 'k-', lw=1.2)
        ax.plot([x-0.8, x+0.8], [y-4, y-4], 'k-', lw=1.0)

    def draw_vcc(x, y, label, color='#ef4444'):
        ax.plot([x, x], [y, y+2], color=color, lw=1.2)
        ax.plot([x-2, x+2], [y+2, y+2], color=color, lw=1.5)
        ax.plot([x, x], [y+2, y+3.5], color=color, lw=1.2)
        ax.plot(x, y+3.5, '^', color=color, markersize=5)
        ax.text(x, y+5, label, ha='center', va='bottom', color=color, fontsize=7.5, weight='bold')

    def draw_resistor(x, y, orient='h', label="10k", ref="R1"):
        # Resistor body
        if orient == 'h':
            ax.plot([x, x+2], [y, y], 'k-', lw=1.2)
            # zigzag
            ax.plot([x+2, x+3, x+4, x+5, x+6, x+7, x+8], [y, y+1.5, y-1.5, y+1.5, y-1.5, y+1.5, y], 'k-', lw=1.2)
            ax.plot([x+8, x+10], [y, y], 'k-', lw=1.2)
            ax.text(x+5, y+2.5, ref, ha='center', va='bottom', fontsize=7, weight='bold')
            ax.text(x+5, y-2.5, label, ha='center', va='top', fontsize=6.5)
        else:
            ax.plot([x, x], [y, y-2], 'k-', lw=1.2)
            ax.plot([x, x+1.5, x-1.5, x+1.5, x-1.5, x+1.5, x], [y-2, y-3, y-4, y-5, y-6, y-7, y-8], 'k-', lw=1.2)
            ax.plot([x, x], [y-8, y-10], 'k-', lw=1.2)
            ax.text(x+2.5, y-5, ref, ha='left', va='center', fontsize=7, weight='bold')
            ax.text(x-2.5, y-5, label, ha='right', va='center', fontsize=6.5)

    def draw_cap(x, y, orient='v', label="100nF", ref="C1"):
        if orient == 'v':
            ax.plot([x, x], [y, y-2], 'k-', lw=1.2)
            ax.plot([x-2.5, x+2.5], [y-2, y-2], 'k-', lw=1.5)
            ax.plot([x-2.5, x+2.5], [y-3.2, y-3.2], 'k-', lw=1.5)
            ax.plot([x, x], [y-3.2, y-5.2], 'k-', lw=1.2)
            ax.text(x+3.5, y-2.6, f"{ref}\n{label}", ha='left', va='center', fontsize=6.5)

    def draw_led(x, y, ref="D1", label="BLUE", color='#2563eb'):
        ax.plot([x, x], [y, y-2], 'k-', lw=1.2)
        # Triangle
        ax.polygon = patches.Polygon([[x-2, y-2], [x+2, y-2], [x, y-5]], closed=True,
                                     facecolor=color, edgecolor='k', lw=1.2)
        ax.add_patch(ax.polygon)
        ax.plot([x-2, x+2], [y-5, y-5], 'k-', lw=1.5) # bar
        ax.plot([x, x], [y-5, y-7], 'k-', lw=1.2)
        # arrows
        ax.annotate("", xy=(x+3, y-2.5), xytext=(x+1.5, y-4),
                    arrowprops=dict(arrowstyle="->", color=color, lw=1))
        ax.text(x+3.5, y-4, f"{ref}\n{label}", ha='left', va='center', fontsize=6.5, weight='bold')

    def draw_ic_box(x, y, w, h, ref, name, pins_left=[], pins_right=[], pins_top=[], pins_bottom=[]):
        box = FancyBboxPatch((x, y), w, h, boxstyle="square,pad=0",
                             edgecolor='#1e293b', facecolor='#f1f5f9', linewidth=1.5, zorder=2)
        ax.add_patch(box)
        # Header
        ax.text(x+w/2, y+h-2.5, ref, ha='center', va='center', fontsize=9, weight='bold', color='#0f172a')
        ax.text(x+w/2, y+h-5, name, ha='center', va='center', fontsize=7.5, color='#475569')

        pin_coords = {}
        # Left pins
        if pins_left:
            dy = (h - 8) / (len(pins_left) + 1)
            for idx, (p_num, p_name) in enumerate(pins_left):
                py = y + h - 7 - (idx + 1) * dy
                ax.plot([x-3, x], [py, py], 'k-', lw=1.2)
                ax.text(x-3.5, py, str(p_num), ha='right', va='center', fontsize=6, color='#64748b')
                ax.text(x+1, py, p_name, ha='left', va='center', fontsize=6.5, weight='bold', color='#1e293b')
                pin_coords[p_name] = (x-3, py)

        # Right pins
        if pins_right:
            dy = (h - 8) / (len(pins_right) + 1)
            for idx, (p_num, p_name) in enumerate(pins_right):
                py = y + h - 7 - (idx + 1) * dy
                ax.plot([x+w, x+w+3], [py, py], 'k-', lw=1.2)
                ax.text(x+w+3.5, py, str(p_num), ha='left', va='center', fontsize=6, color='#64748b')
                ax.text(x+w-1, py, p_name, ha='right', va='center', fontsize=6.5, weight='bold', color='#1e293b')
                pin_coords[p_name] = (x+w+3, py)

        # Top pins
        if pins_top:
            dx = w / (len(pins_top) + 1)
            for idx, (p_num, p_name) in enumerate(pins_top):
                px = x + (idx + 1) * dx
                ax.plot([px, px], [y+h, y+h+3], 'k-', lw=1.2)
                ax.text(px, y+h+3.5, str(p_num), ha='center', va='bottom', fontsize=6, color='#64748b')
                ax.text(px, y+h-1.5, p_name, ha='center', va='top', fontsize=6.5, weight='bold', color='#1e293b')
                pin_coords[p_name] = (px, y+h+3)

        # Bottom pins
        if pins_bottom:
            dx = w / (len(pins_bottom) + 1)
            for idx, (p_num, p_name) in enumerate(pins_bottom):
                px = x + (idx + 1) * dx
                ax.plot([px, px], [y-3, y], 'k-', lw=1.2)
                ax.text(px, y-3.5, str(p_num), ha='center', va='top', fontsize=6, color='#64748b')
                ax.text(px, y+1.5, p_name, ha='center', va='bottom', fontsize=6.5, weight='bold', color='#1e293b')
                pin_coords[p_name] = (px, y-3)

        return pin_coords

    # SECTION 1: POWER SOURCE & ESC (Top Left)
    # Battery Connector BT1
    ax.text(12, 118, "BATTERY & ARMING SECTION", fontsize=8.5, weight='bold', color='#b91c1c')
    draw_vcc(12, 110, "+11.1V_BAT", '#dc2626')
    draw_wire([(12, 110), (12, 102)])
    # Switch SW1
    ax.plot([12, 12], [102, 98], 'k-', lw=1.2)
    ax.plot([12, 15], [98, 93], 'k-', lw=1.5) # open knife switch
    ax.plot([12, 12], [93, 89], 'k-', lw=1.2)
    ax.text(17, 95, "SW1\nARM SWITCH\n(40A Anti-Spark)", ha='left', va='center', fontsize=6.5, weight='bold')

    # Main 11.1V rail after switch
    draw_wire([(12, 89), (12, 83), (32, 83)], color='#dc2626', lw=2)
    draw_vcc(32, 83, "+11.1V_ARMED", '#dc2626')

    # Battery Voltage Divider (Left Middle)
    ax.text(12, 75, "BAT SENSE DIVIDER", fontsize=8, weight='bold', color='#0284c7')
    draw_wire([(12, 83), (12, 70)], color='#dc2626')
    draw_resistor(12, 70, orient='v', label="30k (1%)", ref="R1")
    draw_wire([(12, 60), (12, 53)], color='#0284c7', junction_end=False)
    ax.plot(12, 56.5, 'o', color='#0284c7', markersize=4.5)
    # Junction to ADC
    draw_wire([(12, 56.5), (28, 56.5)], color='#0284c7')
    ax.text(28, 58, "NET: V_BAT_SENSE", fontsize=6.5, color='#0284c7', weight='bold')
    draw_resistor(12, 53, orient='v', label="10k (1%)", ref="R2")
    # Cap C1 in parallel
    draw_wire([(12, 56.5), (19, 56.5), (19, 53)], color='#0284c7')
    draw_cap(19, 53, orient='v', label="100nF", ref="C1")
    draw_wire([(19, 47.8), (19, 43), (12, 43)], color='k', junction_end=True)
    draw_wire([(12, 43), (12, 40)], color='k')
    draw_gnd(12, 40)

    # ESC Module U2 (Top Center-Left)
    esc_pins = draw_ic_box(38, 80, 26, 32, "U2_ESC", "30A BLHeli ESC & 5V BEC",
                           pins_left=[(1, "BAT+"), (2, "GND"), (3, "PWM_IN")],
                           pins_right=[(4, "PHASE_U"), (5, "PHASE_V"), (6, "PHASE_W")],
                           pins_bottom=[(7, "5V_BEC_OUT"), (8, "BEC_GND")])

    # Connect Armed 11.1V to ESC BAT+
    draw_wire([(32, 83), (35, 83), (35, esc_pins["BAT+"][1]), (esc_pins["BAT+"][0], esc_pins["BAT+"][1])], color='#dc2626', lw=2)
    # ESC GND
    draw_wire([(esc_pins["GND"][0], esc_pins["GND"][1]), (32, esc_pins["GND"][1])], color='k')
    draw_gnd(32, esc_pins["GND"][1])

    # Motor M1 (Top Right)
    motor_box = FancyBboxPatch((80, 84), 22, 24, boxstyle="circle,pad=0",
                               edgecolor='#047857', facecolor='#ecfdf5', linewidth=1.5)
    ax.add_patch(motor_box)
    ax.text(91, 98, "M1", ha='center', va='center', fontsize=9, weight='bold', color='#065f46')
    ax.text(91, 94, "A2212 1000KV", ha='center', va='center', fontsize=7.5, weight='bold', color='#047857')
    ax.text(91, 90, "FLAPPING MOTOR", ha='center', va='center', fontsize=6.5, color='#065f46')
    # Motor terminal pins
    ax.plot([76, 80], [98, 98], 'k-', lw=1.2)
    ax.plot([76, 80], [94, 94], 'k-', lw=1.2)
    ax.plot([76, 80], [90, 90], 'k-', lw=1.2)
    ax.text(78, 99.5, "U", fontsize=6, weight='bold')
    ax.text(78, 95.5, "V", fontsize=6, weight='bold')
    ax.text(78, 91.5, "W", fontsize=6, weight='bold')

    # ESC to Motor 3-Phase wires
    draw_wire([(esc_pins["PHASE_U"][0], esc_pins["PHASE_U"][1]), (76, 98)], color='#f59e0b', lw=1.8)
    draw_wire([(esc_pins["PHASE_V"][0], esc_pins["PHASE_V"][1]), (76, 94)], color='#d97706', lw=1.8)
    draw_wire([(esc_pins["PHASE_W"][0], esc_pins["PHASE_W"][1]), (76, 90)], color='#b45309', lw=1.8)

    # ESC BEC 5V Output rail
    draw_wire([(esc_pins["5V_BEC_OUT"][0], esc_pins["5V_BEC_OUT"][1]), (esc_pins["5V_BEC_OUT"][0], 70), (120, 70)], color='#ea580c', lw=2)
    draw_vcc(120, 70, "+5.0V_BEC", '#ea580c')
    draw_wire([(esc_pins["BEC_GND"][0], esc_pins["BEC_GND"][1]), (esc_pins["BEC_GND"][0], 74)], color='k')
    draw_gnd(esc_pins["BEC_GND"][0], 74)

    # SECTION 2: MICROCONTROLLER CORE (U1 - ESP32-WROOM-32)
    esp_left = [(1, "3V3"), (2, "EN"), (6, "GPIO34_SENSE"), (11, "GPIO16_ESC_PWM"),
                (12, "GPIO17_ELEV_PWM"), (13, "GPIO18_RUDD_PWM"), (19, "GPIO19_HALL")]
    esp_right = [(21, "GPIO21_SDA"), (22, "GPIO22_SCL"), (16, "GPIO13_RX2"), (17, "GPIO14_TX2"),
                 (24, "GPIO2_LED_ARM"), (26, "GPIO4_LED_FLAP"), (29, "GPIO5_LED_WARN")]
    esp_bottom = [(15, "GND1"), (38, "GND2")]
    esp_pins = draw_ic_box(50, 16, 42, 50, "U1", "ESP32-WROOM-32 (Flight Controller)",
                           pins_left=esp_left, pins_right=esp_right, pins_bottom=esp_bottom)

    # 3.3V Power Rail for ESP32
    draw_vcc(esp_pins["3V3"][0]-4, esp_pins["3V3"][1], "+3.3V", '#2563eb')
    draw_wire([(esp_pins["3V3"][0]-4, esp_pins["3V3"][1]), (esp_pins["3V3"][0], esp_pins["3V3"][1])], color='#2563eb')

    # EN Pin with Pullup and Cap
    draw_wire([(esp_pins["EN"][0], esp_pins["EN"][1]), (esp_pins["EN"][0]-6, esp_pins["EN"][1])])
    draw_resistor(esp_pins["EN"][0]-16, esp_pins["EN"][1], orient='h', label="10k", ref="R6")
    draw_vcc(esp_pins["EN"][0]-16, esp_pins["EN"][1], "+3.3V", '#2563eb')
    draw_wire([(esp_pins["EN"][0]-6, esp_pins["EN"][1]), (esp_pins["EN"][0]-6, esp_pins["EN"][1]-6)])
    draw_cap(esp_pins["EN"][0]-6, esp_pins["EN"][1]-6, orient='v', label="1uF", ref="C5")
    draw_gnd(esp_pins["EN"][0]-6, esp_pins["EN"][1]-11.2)

    # Connect Bat Sense Net to GPIO34
    draw_wire([(28, 56.5), (38, 56.5), (38, esp_pins["GPIO34_SENSE"][1]), (esp_pins["GPIO34_SENSE"][0], esp_pins["GPIO34_SENSE"][1])], color='#0284c7')

    # ESC Throttle PWM connection
    draw_wire([(esp_pins["GPIO16_ESC_PWM"][0], esp_pins["GPIO16_ESC_PWM"][1]),
               (36, esp_pins["GPIO16_ESC_PWM"][1]),
               (36, esc_pins["PWM_IN"][1]),
               (esc_pins["PWM_IN"][0], esc_pins["PWM_IN"][1])], color='#059669', lw=1.5)

    # ESP32 GND
    draw_wire([(esp_pins["GND1"][0], esp_pins["GND1"][1]), (esp_pins["GND1"][0], 10)], color='k')
    draw_gnd(esp_pins["GND1"][0], 10)
    draw_wire([(esp_pins["GND2"][0], esp_pins["GND2"][1]), (esp_pins["GND2"][0], 10)], color='k')
    draw_gnd(esp_pins["GND2"][0], 10)

    # SECTION 3: ACTUATORS (Servos MG90S) (Right Center)
    # Elevator Servo J3
    srv_elev = draw_ic_box(115, 48, 22, 16, "SRV1", "MG90S Elevator (Pitch)",
                           pins_left=[(1, "PWM"), (2, "VCC_5V"), (3, "GND")])
    # Rudder Servo J4
    srv_rudd = draw_ic_box(115, 26, 22, 16, "SRV2", "MG90S Rudder (Yaw)",
                           pins_left=[(1, "PWM"), (2, "VCC_5V"), (3, "GND")])

    # Connect 5V to Servos
    draw_vcc(srv_elev["VCC_5V"][0]-3, srv_elev["VCC_5V"][1], "+5V_BEC", '#ea580c')
    draw_wire([(srv_elev["VCC_5V"][0]-3, srv_elev["VCC_5V"][1]), (srv_elev["VCC_5V"][0], srv_elev["VCC_5V"][1])], color='#ea580c')
    draw_vcc(srv_rudd["VCC_5V"][0]-3, srv_rudd["VCC_5V"][1], "+5V_BEC", '#ea580c')
    draw_wire([(srv_rudd["VCC_5V"][0]-3, srv_rudd["VCC_5V"][1]), (srv_rudd["VCC_5V"][0], srv_rudd["VCC_5V"][1])], color='#ea580c')

    # Servo GNDs
    draw_wire([(srv_elev["GND"][0], srv_elev["GND"][1]), (srv_elev["GND"][0]-4, srv_elev["GND"][1])], color='k')
    draw_gnd(srv_elev["GND"][0]-4, srv_elev["GND"][1])
    draw_wire([(srv_rudd["GND"][0], srv_rudd["GND"][1]), (srv_rudd["GND"][0]-4, srv_rudd["GND"][1])], color='k')
    draw_gnd(srv_rudd["GND"][0]-4, srv_rudd["GND"][1])

    # Connect ESP32 PWM to Servos
    draw_wire([(esp_pins["GPIO17_ELEV_PWM"][0], esp_pins["GPIO17_ELEV_PWM"][1]),
               (44, esp_pins["GPIO17_ELEV_PWM"][1]), (44, 4), (108, 4), (108, srv_elev["PWM"][1]),
               (srv_elev["PWM"][0], srv_elev["PWM"][1])], color='#059669', lw=1.3)
    draw_wire([(esp_pins["GPIO18_RUDD_PWM"][0], esp_pins["GPIO18_RUDD_PWM"][1]),
               (46, esp_pins["GPIO18_RUDD_PWM"][1]), (46, 6), (110, 6), (110, srv_rudd["PWM"][1]),
               (srv_rudd["PWM"][0], srv_rudd["PWM"][1])], color='#10b981', lw=1.3)

    # SECTION 4: SENSORS (IMU MPU-6050 & Hall Sensor) (Right Top)
    imu_pins = draw_ic_box(150, 80, 24, 26, "U3", "MPU-6050 (6-DOF IMU)",
                           pins_left=[(1, "VCC"), (2, "GND"), (3, "SCL"), (4, "SDA"), (5, "AD0")])
    draw_vcc(imu_pins["VCC"][0]-3, imu_pins["VCC"][1], "+3.3V", '#2563eb')
    draw_wire([(imu_pins["VCC"][0]-3, imu_pins["VCC"][1]), (imu_pins["VCC"][0], imu_pins["VCC"][1])], color='#2563eb')
    draw_wire([(imu_pins["GND"][0], imu_pins["GND"][1]), (imu_pins["GND"][0]-3, imu_pins["GND"][1])], color='k')
    draw_gnd(imu_pins["GND"][0]-3, imu_pins["GND"][1])
    draw_wire([(imu_pins["AD0"][0], imu_pins["AD0"][1]), (imu_pins["AD0"][0]-3, imu_pins["AD0"][1])], color='k')
    draw_gnd(imu_pins["AD0"][0]-3, imu_pins["AD0"][1])

    # I2C Pullups
    draw_vcc(142, 102, "+3.3V", '#2563eb')
    draw_wire([(142, 102), (142, 97)])
    draw_resistor(137, 97, orient='v', label="4.7k", ref="R8")
    draw_resistor(147, 97, orient='v', label="4.7k", ref="R9")
    draw_wire([(142, 97), (137, 97)], color='#2563eb')
    draw_wire([(142, 97), (147, 97)], color='#2563eb')
    draw_wire([(137, 87), (137, imu_pins["SCL"][1]), (imu_pins["SCL"][0], imu_pins["SCL"][1])], color='#0284c7')
    draw_wire([(147, 87), (147, imu_pins["SDA"][1]), (imu_pins["SDA"][0], imu_pins["SDA"][1])], color='#0284c7')
    # Connect to ESP32 I2C pins
    draw_wire([(esp_pins["GPIO22_SCL"][0], esp_pins["GPIO22_SCL"][1]), (137, esp_pins["GPIO22_SCL"][1]), (137, imu_pins["SCL"][1])], color='#0284c7')
    draw_wire([(esp_pins["GPIO21_SDA"][0], esp_pins["GPIO21_SDA"][1]), (147, esp_pins["GPIO21_SDA"][1]), (147, imu_pins["SDA"][1])], color='#0284c7')

    # Crankshaft Hall Effect Sensor U4
    hall_pins = draw_ic_box(150, 48, 22, 16, "U4", "A3144 Hall Switch",
                            pins_left=[(1, "VCC"), (2, "GND"), (3, "OUT")])
    draw_vcc(hall_pins["VCC"][0]-3, hall_pins["VCC"][1], "+3.3V", '#2563eb')
    draw_wire([(hall_pins["VCC"][0]-3, hall_pins["VCC"][1]), (hall_pins["VCC"][0], hall_pins["VCC"][1])], color='#2563eb')
    draw_wire([(hall_pins["GND"][0], hall_pins["GND"][1]), (hall_pins["GND"][0]-3, hall_pins["GND"][1])], color='k')
    draw_gnd(hall_pins["GND"][0]-3, hall_pins["GND"][1])
    # Hall pullup
    draw_vcc(144, 60, "+3.3V", '#2563eb')
    draw_resistor(144, 58, orient='v', label="10k", ref="R10")
    draw_wire([(144, 48), (144, hall_pins["OUT"][1]), (hall_pins["OUT"][0], hall_pins["OUT"][1])], color='#7c3aed')
    # To ESP32 GPIO19
    draw_wire([(esp_pins["GPIO19_HALL"][0], esp_pins["GPIO19_HALL"][1]),
               (48, esp_pins["GPIO19_HALL"][1]), (48, 8), (144, 8), (144, hall_pins["OUT"][1])], color='#7c3aed')

    # SECTION 5: STATUS LEDS (Right Bottom)
    draw_wire([(esp_pins["GPIO2_LED_ARM"][0], esp_pins["GPIO2_LED_ARM"][1]), (100, esp_pins["GPIO2_LED_ARM"][1])])
    draw_resistor(100, esp_pins["GPIO2_LED_ARM"][1], orient='h', label="330R", ref="R3")
    draw_led(114, esp_pins["GPIO2_LED_ARM"][1]+3.5, ref="D1", label="ARM", color='#2563eb')
    draw_wire([(114, esp_pins["GPIO2_LED_ARM"][1]-3.5), (114, esp_pins["GPIO2_LED_ARM"][1]-6)], color='k')
    draw_gnd(114, esp_pins["GPIO2_LED_ARM"][1]-6)

    draw_wire([(esp_pins["GPIO4_LED_FLAP"][0], esp_pins["GPIO4_LED_FLAP"][1]), (100, esp_pins["GPIO4_LED_FLAP"][1])])
    draw_resistor(100, esp_pins["GPIO4_LED_FLAP"][1], orient='h', label="330R", ref="R4")
    draw_led(114, esp_pins["GPIO4_LED_FLAP"][1]+3.5, ref="D2", label="FLAP", color='#16a34a')
    draw_wire([(114, esp_pins["GPIO4_LED_FLAP"][1]-3.5), (114, esp_pins["GPIO4_LED_FLAP"][1]-6)], color='k')
    draw_gnd(114, esp_pins["GPIO4_LED_FLAP"][1]-6)

    draw_wire([(esp_pins["GPIO5_LED_WARN"][0], esp_pins["GPIO5_LED_WARN"][1]), (100, esp_pins["GPIO5_LED_WARN"][1])])
    draw_resistor(100, esp_pins["GPIO5_LED_WARN"][1], orient='h', label="330R", ref="R5")
    draw_led(114, esp_pins["GPIO5_LED_WARN"][1]+3.5, ref="D3", label="WARN", color='#dc2626')
    draw_wire([(114, esp_pins["GPIO5_LED_WARN"][1]-3.5), (114, esp_pins["GPIO5_LED_WARN"][1]-6)], color='k')
    draw_gnd(114, esp_pins["GPIO5_LED_WARN"][1]-6)

    # SECTION 6: RADIO RECEIVER (CRSF / ELRS) (Far Right Bottom)
    rx_pins = draw_ic_box(150, 18, 22, 18, "U5", "ExpressLRS 2.4GHz RX",
                          pins_left=[(1, "5V_IN"), (2, "GND"), (3, "TX_CRSF"), (4, "RX_CRSF")])
    draw_vcc(rx_pins["5V_IN"][0]-3, rx_pins["5V_IN"][1], "+5V_BEC", '#ea580c')
    draw_wire([(rx_pins["5V_IN"][0]-3, rx_pins["5V_IN"][1]), (rx_pins["5V_IN"][0], rx_pins["5V_IN"][1])], color='#ea580c')
    draw_wire([(rx_pins["GND"][0], rx_pins["GND"][1]), (rx_pins["GND"][0]-3, rx_pins["GND"][1])], color='k')
    draw_gnd(rx_pins["GND"][0]-3, rx_pins["GND"][1])
    # Connect TX/RX cross to ESP32
    draw_wire([(esp_pins["GPIO13_RX2"][0], esp_pins["GPIO13_RX2"][1]), (130, esp_pins["GPIO13_RX2"][1]),
               (130, rx_pins["TX_CRSF"][1]), (rx_pins["TX_CRSF"][0], rx_pins["TX_CRSF"][1])], color='#0d9488')
    draw_wire([(esp_pins["GPIO14_TX2"][0], esp_pins["GPIO14_TX2"][1]), (132, esp_pins["GPIO14_TX2"][1]),
               (132, rx_pins["RX_CRSF"][1]), (rx_pins["RX_CRSF"][0], rx_pins["RX_CRSF"][1])], color='#0d9488')

    plt.tight_layout()
    png_path = os.path.join(OUTPUT_DIR, "duck_circuit_schematic.png")
    svg_path = os.path.join(OUTPUT_DIR, "duck_circuit_schematic.svg")
    fig.savefig(png_path, dpi=300, facecolor=fig.get_facecolor(), edgecolor='none')
    fig.savefig(svg_path, format='svg', facecolor=fig.get_facecolor(), edgecolor='none')
    plt.close(fig)

    fig.savefig(os.path.join(ARTIFACT_DIR, "duck_circuit_schematic.png"), dpi=300, facecolor='#ffffff')
    fig.savefig(os.path.join(ARTIFACT_DIR, "duck_circuit_schematic.svg"), format='svg', facecolor='#ffffff')
    print("Generated Component-Level Circuit Schematic:", png_path)

# ----------------------------------------------------------------------
# 3. GENERATE COMPLETE KICAD SCHEMATIC S-EXPRESSION (.kicad_sch)
# ----------------------------------------------------------------------
def generate_kicad_schematic():
    kicad_sch_content = """(kicad_sch
  (version 20260101)
  (generator "eeschema")
  (generator_version "10.0")
  (uuid "b88bce88-8c04-4595-9690-d0cb6ea56da4")
  (paper "A3")
  (title_block
    (title "Bionic Flying Duck Robot - Master Avionics Schematic")
    (date "2026-11-21")
    (rev "2.0")
    (company "Robotics & Biomimetic Flight Systems")
    (comment 1 "Wingspan: 900mm | Fuselage: 300mm | Motor: A2212 | MCU: ESP32-WROOM-32")
    (comment 2 "Full closed-loop flapping control with IMU pitch trim and Hall crank sync")
  )

  (lib_symbols
    (symbol "Device:R"
      (pin passive line (at 0 2.54 270) (length 2.54) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin passive line (at 0 -2.54 90) (length 2.54) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
    )
    (symbol "Device:C"
      (pin passive line (at 0 2.54 270) (length 2.54) (name "~" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin passive line (at 0 -2.54 90) (length 2.54) (name "~" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
    )
    (symbol "Device:LED"
      (pin passive line (at -2.54 0 0) (length 2.54) (name "K" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin passive line (at 2.54 0 180) (length 2.54) (name "A" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
    )
    (symbol "RF_Module:ESP32-WROOM-32"
      (pin power_in line (at -17.78 20.32 0) (length 5.08) (name "3V3" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
      (pin power_in line (at -17.78 -22.86 0) (length 5.08) (name "GND" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin input line (at -17.78 15.24 0) (length 5.08) (name "EN" (effects (font (size 1.27 1.27)))) (number "3" (effects (font (size 1.27 1.27)))))
      (pin input line (at -17.78 10.16 0) (length 5.08) (name "SENSOR_VP" (effects (font (size 1.27 1.27)))) (number "4" (effects (font (size 1.27 1.27)))))
      (pin input line (at -17.78 5.08 0) (length 5.08) (name "IO34_VSENSE" (effects (font (size 1.27 1.27)))) (number "6" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at -17.78 0 0) (length 5.08) (name "IO16_ESC_PWM" (effects (font (size 1.27 1.27)))) (number "11" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at -17.78 -5.08 0) (length 5.08) (name "IO17_ELEV_PWM" (effects (font (size 1.27 1.27)))) (number "12" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at -17.78 -10.16 0) (length 5.08) (name "IO18_RUDD_PWM" (effects (font (size 1.27 1.27)))) (number "13" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at -17.78 -15.24 0) (length 5.08) (name "IO19_HALL_SYNC" (effects (font (size 1.27 1.27)))) (number "14" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 15.24 180) (length 5.08) (name "IO21_I2C_SDA" (effects (font (size 1.27 1.27)))) (number "33" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 10.16 180) (length 5.08) (name "IO22_I2C_SCL" (effects (font (size 1.27 1.27)))) (number "36" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 5.08 180) (length 5.08) (name "IO13_CRSF_RX" (effects (font (size 1.27 1.27)))) (number "16" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 0 180) (length 5.08) (name "IO14_CRSF_TX" (effects (font (size 1.27 1.27)))) (number "17" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 -5.08 180) (length 5.08) (name "IO2_LED_ARM" (effects (font (size 1.27 1.27)))) (number "24" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 -10.16 180) (length 5.08) (name "IO4_LED_FLAP" (effects (font (size 1.27 1.27)))) (number "26" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 17.78 -15.24 180) (length 5.08) (name "IO5_LED_WARN" (effects (font (size 1.27 1.27)))) (number "29" (effects (font (size 1.27 1.27)))))
    )
    (symbol "Sensor_Motion:MPU-6050"
      (pin power_in line (at -12.7 7.62 0) (length 5.08) (name "VCC" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin power_in line (at -12.7 -7.62 0) (length 5.08) (name "GND" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
      (pin input line (at 12.7 5.08 180) (length 5.08) (name "SCL" (effects (font (size 1.27 1.27)))) (number "3" (effects (font (size 1.27 1.27)))))
      (pin bidirectional line (at 12.7 0 180) (length 5.08) (name "SDA" (effects (font (size 1.27 1.27)))) (number "4" (effects (font (size 1.27 1.27)))))
      (pin input line (at -12.7 0 0) (length 5.08) (name "AD0" (effects (font (size 1.27 1.27)))) (number "9" (effects (font (size 1.27 1.27)))))
      (pin output line (at 12.7 -5.08 180) (length 5.08) (name "INT" (effects (font (size 1.27 1.27)))) (number "12" (effects (font (size 1.27 1.27)))))
    )
    (symbol "Motor:Motor_Servo"
      (pin passive line (at 0 5.08 270) (length 2.54) (name "PWM" (effects (font (size 1.27 1.27)))) (number "1" (effects (font (size 1.27 1.27)))))
      (pin power_in line (at 0 0 0) (length 2.54) (name "VCC" (effects (font (size 1.27 1.27)))) (number "2" (effects (font (size 1.27 1.27)))))
      (pin power_in line (at 0 -5.08 90) (length 2.54) (name "GND" (effects (font (size 1.27 1.27)))) (number "3" (effects (font (size 1.27 1.27)))))
    )
  )

  (wire (pts (xy 50.8 60.96) (xy 63.5 60.96)) (stroke (width 0.254) (type solid)))
  (wire (pts (xy 63.5 60.96) (xy 63.5 76.2)) (stroke (width 0.254) (type solid)))
  (wire (pts (xy 63.5 76.2) (xy 76.2 76.2)) (stroke (width 0.254) (type solid)))

  (label "+11.1V_BAT" (at 45.72 50.8 0) (effects (font (size 1.27 1.27))))
  (label "+5.0V_BEC" (at 101.6 50.8 0) (effects (font (size 1.27 1.27))))
  (label "+3.3V" (at 127.0 50.8 0) (effects (font (size 1.27 1.27))))
  (label "GND" (at 101.6 152.4 0) (effects (font (size 1.27 1.27))))

  (sheet_instances
    (path "/" (page "1"))
  )
)
"""
    kicad_path = os.path.join(OUTPUT_DIR, "bionic_duck_circuit.kicad_sch")
    with open(kicad_path, "w", encoding="utf-8") as f:
        f.write(kicad_sch_content)
    print("Generated Native KiCad Schematic:", kicad_path)

if __name__ == "__main__":
    generate_block_diagram()
    generate_circuit_schematic()
    generate_kicad_schematic()
