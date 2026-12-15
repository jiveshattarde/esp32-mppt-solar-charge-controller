# esp32-mppt-solar-charge-controller
18 V solar to 3S Li-ion synchronous buck MPPT controller with ESP32-WROOM-32

# Synchronous Buck MPPT Solar Charge Controller with ESP32-WROOM-32

## 1. Project Overview & Core Idea

This project is a custom **Maximum Power Point Tracking (MPPT) Solar Charge Controller** designed in KiCad to harvest power from an **18 V nominal solar photovoltaic (PV) panel** and charge a **3S lithium-ion battery pack** (11.1 V nominal, 12.6 V full charge) connected through an external **3S Battery Management System (BMS)**.

A solar panel's current-voltage (`I-V`) relationship changes dynamically with sunlight intensity and temperature. Directly connecting an 18 V solar panel to a 12.6 V 3S battery pack—or using a basic series/PWM charge controller—forces the solar panel down toward the battery voltage, sacrificing available power and operating away from the panel's Maximum Power Point (MPP).

To solve this, the controller uses a **synchronous buck DC-DC converter** regulated by an integrated **ESP32-WROOM-32** microcontroller:
- **Synchronous Buck Stage:** Uses `IRLZ44N` logic-level N-channel MOSFETs driven by an `IR2104` half-bridge gate driver with bootstrap high-side drive, replacing a conventional freewheeling diode with a low-resistance switch to reduce conduction losses.
- **MPPT + CC/CV Control:** Uses real-time voltage and current sensing to track the solar MPP via Perturb and Observe (P&O) while enforcing Constant-Current / Constant-Voltage (CC/CV) charging limits up to 12.6 V for a 3S Li-ion pack.
- **Prototype-Friendly Hardware:** Combines through-hole (THT) power and passive components for straightforward hand soldering, oscilloscope probing, and thermal inspection with an on-board `ESP32-WROOM-32` module for control and Wi-Fi/BLE telemetry.

---

## 2. System Architecture & Functional Blocks

The hardware architecture is divided into six functional stages:

1. **Input Protection & Reverse-Blocking Stage (`PV_IN1`, `F1`, `C_BULK1`, `1N5822`, `C_HF1`–`C_HF3`)**
   - Accepts solar input at `PV_IN1` and routes `PV+` through fuse `F1` for overcurrent protection.
   - Uses bulk capacitor `C_BULK1` for low-frequency energy buffering and Schottky diode `1N5822` to block reverse current from the battery into the solar panel at night or under low irradiance.
   - Places high-frequency ceramic capacitors `C_HF1`–`C_HF3` on `PV_BUS` close to the high-side MOSFET to supply fast switching current pulses.

2. **Synchronous Buck Power Stage (`Q_HS1`, `Q_LS1`, `L1`)**
   - High-side MOSFET `Q_HS1` (`IRLZ44N`) and low-side MOSFET `Q_LS1` (`IRLZ44N`) form the synchronous half-bridge switching into the `SW` node.
   - Inductor `L1` smooths switching current into `BUCK_OUT`.
   - Gate resistors (`R_G1`, `R_G2`) damp gate ringing and control switching edges, while gate-source pull-downs (`R_GS1`, `R_GS2`) keep MOSFETs off during startup or shutdown.

3. **Half-Bridge Gate Driver Stage (`U1` — `IR2104`, `D_BOOT1`, `C_BOOT1`, `R_PU1`)**
   - Receives `PWM_MPPT` and `EN_MPPT` control signals from the ESP32.
   - Uses bootstrap diode `D_BOOT1` (`1N4148`) and bootstrap capacitor `C_BOOT1` to generate the floating high-side drive voltage above `SW`, with internal dead-time protection to prevent shoot-through between `Q_HS1` and `Q_LS1`.

4. **Output Filtering, Kelvin Current Sensing & Battery Output (`C_OUT1`, `C_OUT2`, `C_BULK_OUT1`, `R5`, `U2` — `INA180A1`, `BAT_OUT1`)**
   - Output capacitors (`C_OUT1`, `C_OUT2`, `C_BULK_OUT1`) filter inductor ripple on `BUCK_OUT`.
   - Current passes through 4-terminal Kelvin shunt resistor `R5` (`R_Shunt`) to `BAT_OUT1` (`BAT+`, feeding the external 3S BMS).
   - Differential sense lines (`CS+` and `CS-`) tap the inner Kelvin terminals of `R5` and feed `U2` (`INA180A1`) to produce `I_BAT_ADC`.

5. **Voltage Sensing & Low-Pass Filtering (`R1`/`R2` + `C_F1`, `R3`/`R4` + `C_F2`)**
   - Resistive voltage dividers scale solar voltage (`V_PV_ADC`) and battery voltage (`V_BAT_ADC`) so signals stay safely within the ESP32's 3.3 V ADC limit.
   - Filter capacitors `C_F1` and `C_F2` attenuate high-frequency switching noise before the ADC inputs.

6. **Microcontroller, Programming & Auxiliary Power (`U3` — `ESP32-WROOM-32`, `SW1`, `SW2`, `J_PROG1`, `J_3V3`, `J_12V`)**
   - `ESP32-WROOM-32` runs MPPT/CC/CV logic and handles wireless telemetry.
   - Includes `C_ESP1` and `C_ESP2` decoupling near `3V3`, `R_EN1` / `C_EN1` / `SW1` for enable and reset, `SW2` (`IO0`) for bootloader mode, and `J_PROG1` for UART flashing and serial logs.
   - Uses dedicated 1x2 connectors `J_3V3` (`+3.3V` and `AGND`) and `J_12V` (`+12V_DRV` and `PGND`).

---

## 3. Technical Details & Control Logic

### Key Electrical & Control Equations (Plain Text)

- **Buck Voltage Conversion:**
  `V_out = D * V_in`
- **Nominal Duty Cycle Estimate (18 V PV to 12.6 V 3S Battery):**
  `D ≈ V_out / V_in` (approximately `0.70` at `12.6 V` output and `18.0 V` input)
- **Instantaneous Solar Power:**
  `P(k) = V_PV(k) * I_PV(k)`
- **Perturb and Observe (P&O) MPPT Deltas:**
  `delta_P = P(k) - P(k - 1)`
  `delta_V = V_PV(k) - V_PV(k - 1)`
  - If `delta_P > 0`, continue adjusting duty cycle `D` in the same direction.
  - If `delta_P < 0`, reverse the duty cycle step direction.
- **Current Sense Shunt Relation:**
  `V_shunt = I_BAT * R_shunt`
  `I_BAT = V_shunt / R_shunt`

### Key Firmware & Hardware Design Choices
- **ADC1 Pin Selection:** Analog sense lines (`V_PV_ADC`, `V_BAT_ADC`, `I_BAT_ADC`) are assigned to ESP32 `ADC1` pins (`IO34`, `IO35`, `IO32`) rather than `ADC2` pins, avoiding conflicts with Wi-Fi operation.
- **3.3 V ADC Ceiling:** Divider ratios (`R1`/`R2` and `R3`/`R4`) and `INA180A1` output scaling must keep all ADC inputs at or below `3.3 V` under worst-case panel open-circuit voltage (`V_OC`) and peak current.
- **3S Li-Ion Charging & BMS Safety:** Firmware regulates charging toward `12.6 V` (`4.20 V/cell` nominal full charge for 3S Li-ion) and disables gate driving (`EN_MPPT` low) when charge current tapers or fault conditions occur. The output connects through an external 3S BMS for cell-level protection.

---

## 4. PCB Design & Layout Practices

- **2-Layer Routing Strategy (`F.Cu` and `B.Cu`):** High-current power tracks (`PV_IN1` -> `F1` -> `1N5822` -> `Q_HS1`/`Q_LS1` -> `L1` -> `R5` -> `BAT_OUT1`) use wide traces/pours primarily on `F.Cu`, while crossing control and sense nets route on `B.Cu` via vias.
- **Split Grounding with Net Tie (`NT1`):** Power ground (`PGND`) and analog ground (`AGND`) are kept separate in the schematic/layout and bridged at a single controlled point via `NT1` (`NetTie_2`) to reduce switching noise coupling into voltage dividers and `INA180A1` measurements.
- **Kelvin Current-Sense Routing:** Sense traces (`CS+` and `CS-`) connect directly to the inner pins of 4-terminal shunt `R5` and route away from the high-switching `SW` node and inductor `L1`.
- **ESP32 Antenna Keep-Out Zone:** A dedicated keep-out zone is maintained on `F.Cu` and `B.Cu` around and beneath the `ESP32-WROOM-32` antenna region with no copper pours or traces inside it, preserving RF performance.
- **Silkscreen & Fabrication Checks:** Polarity markings (`+` and `-`) on `F.Silkscreen` identify `PV_IN1`, `12V1`, `3.3V1`, and `BAT_OUT1`, and `J_PROG1` pins (`3.3V`, `GND`, `TX`, `RX`) are labeled. The board includes a closed `Edge.Cuts` outline, filled copper zones, and verified DRC/Gerber/drill outputs.

---

## 5. Repository Structure

- `hardware/` — KiCad project files (`.kicad_pro`, `.kicad_sch`, `.kicad_pcb`) and any custom symbol/footprint libraries.
- `fabrication/` — Exported Gerber + drill `.zip` archive and Bill of Materials (`.csv`).
- `media/` — Exported renders, layout plots, schematic exports, and demo files.
- `README.md` — Project documentation.

---

## 6. Bench Bring-Up & Safety Checklist

1. **Unpowered Continuity Check:** Verify no shorts between `PV_BUS`/`BAT_BUS` and `PGND`, or between `+3.3V` and `AGND`, before applying power.
2. **3.3 V Logic Test:** Power `J_3V3` from a current-limited supply first; verify ESP32 boot, ADC readings, and UART communication via `J_PROG1`.
3. **12 V Gate Driver Test:** Apply `12 V` to `J_12V` with solar and battery disconnected; verify `PWM_MPPT` and `EN_MPPT` drive clean gate signals and dead time without shoot-through.
4. **Current-Limited Source & Dummy Load Test:** Test buck regulation and current sensing with a current-limited DC supply and resistive load before connecting a 3S Li-ion pack (via BMS) and live solar panel.
