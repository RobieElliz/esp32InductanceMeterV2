<p align="center">
  <img src="logo.png" alt="Logo" width="150" />
</p>

# Portable ESP32 Inductance Meter V2

A dual-capacitor, auto-ranging **LC ringdown inductance meter** built on the **ESP32-WROOM-32U** with an **80 MHz hardware MCPWM capture** engine, **Dual-Core FreeRTOS** firmware, **USB-C Li-Ion charging**, and a **2.4-inch SSD1309 OLED** benchtop UI.

Designed for Electronics & Communications Engineering (ECE) students, researchers, and hardware builders.

<p align="center">
  <img src="docs/ui_screenshots/ui_main_cont_100n.png" alt="V2 Main Screen" width="32%" />
  <img src="docs/ui_screenshots/ui_stats_good.png" alt="V2 Analyzer Screen" width="32%" />
  <img src="docs/ui_screenshots/ui_main_dual_rel_hold.png" alt="V2 Dual-Cap Fusion & REL Mode" width="32%" />
</p>

> **Full Operator Manual & ECE Technical Datasheet (18-Page A4 PDF):**
> [Inductance_Meter_V2_Manual_Datasheet_ECE_Edition.pdf](docs/Inductance_Meter_V2_Manual_Datasheet_ECE_Edition.pdf)

---

## Key Features (V2.0 RTOS Firmware)

- **80 MHz Hardware Edge Capture (`12.5 ns` resolution):** Replaces blocking `pulseIn()` polling with ESP-IDF `MCPWM_UNIT_0 CAP0` hardware timestamps and an automatic **8× high-frequency prescaler (Gear 2)** above `333 kHz` (`T < 3.0 µs`).
- **Dual-Capacitor Auto-Ranging & Confidence Fusion:**
  - **`100.0 nF` MMKP Film (`C_low`, relay OFF):** Covers **~100 nH to 2.5 mH** (high `Z₀`, fast small-coil ringdown).
  - **`4.925 µF` Vishay MKP Film (`C_high`, relay ON):** Covers **1.0 mH to ~300 mH** (up to `~645 mH` max capture window), with a `Z₀ ≥ 2.5 Ω` overdamping guard.
  - **`[DUAL]` 1-SHOT Confidence Fusion:** In the `400 µH – 8.0 mH` overlap zone, **1-SHOT** mode sweeps both capacitor banks and fuses readings weighted by ring count, duty symmetry, and period jitter.
- **64-Bit DSP Ringdown Solver:** `3 µs` `D5` reverse-recovery blanking, Edge-0 transient skip, `38%–62%` duty gate, `82%` chord-shrinkage tail filter, `20%` trimmed mean, and damped-frequency `Q` compensation `L = L₀ · (1 - 1/(4Q²))`.
- **Dual-Core FreeRTOS Architecture:**
  - **Core 1 (Real-Time):** `MeasurementTask` (Priority 4, MCPWM ISR + DSP) and `InputTask` (Priority 3, 50 Hz capacitive touch + `IO26` button).
  - **Core 0 (UI & System):** `DisplayTask` (Priority 2, 400 kHz I²C OLED) and `PowerCliTask` (Priority 1, 16× eFuse ADC battery LUT, NVS calibration, 115200 baud UART CLI).
- **3-Softkey Benchtop UI & Persistent `REL` Zeroing:** `Main`, `Analyzer` (`Rings`, relative `Q`, tank `Z₀`, `Duty`, `Jit`), and `System & Calibration` screens, plus NVS-stored test-lead zero offset.

---

## Verified Specifications

| Parameter | Specification | Notes / Basis |
| :--- | :--- | :--- |
| **Practical Inductance Range** | **~100 nH – ~300 mH** | Lower bound: lead inductance & `3 µs` blanking. Upper bound: `2 ms` edge-decay step & `28 ms` capture window (`~645 mH` abs max). |
| **Reference Capacitor Banks** | `C_low = 100.0 nF` · `C_high = 4.925 µF` | Polypropylene film (`MMKP` / `MKP`) switched via Omron `G5V-1-DC3` relay (`15 ms` settle). |
| **Auto-Range Crossover** | Up `> 2.5 mH` (or `< 3.2 kHz`) · Down `< 1.0 mH` | `400 µH – 8 mH` overlap zone fused in `1-SHOT` mode. |
| **Timebase & Capture** | **12.5 ns/tick** (`80 MHz` APB `MCPWM_CAP0`) | Gear 1: both edges (`1×`). Gear 2: rising edges (`8×` prescale) when `T < 3.0 µs`. |
| **Excitation Stage** | Peak `~17.3 mA` via `R20 (150 Ω)` + `D5 (1N4007)` | Adaptive pulse ladder: `150 µs → 1000 µs → 4500 µs` (`100 nF`) / `1200 µs → 4500 µs` (`5 µF`). |
| **Display & Power** | `2.4"` SSD1309 OLED (`128×64`, `400 kHz` I²C) · `18650` Li-Ion | `IP2312` USB-C charger + `DW01A`/`FS8205A` protection + `TPS631000` `3.3 V` buck-boost. |

---

## Hardware Architecture

<p align="center">
  <img src="Photos/Overall%20Photos/IMG_5031.jpg" alt="Rear PCB Components" width="80%" />
</p>

- **MCU:** `ESP32-WROOM-32U` (`U1`)
- **Comparator:** `TLV3202AIDR` (`U4`, 40 ns) with `R24 (100 Ω)` current limiting (`D1 BAT54` is `DNP` on PCB Rev V2-0)
- **Test Ports:** BNC (`RF1`), 2-pin `INDUCTOR IN` (`J1`), and SMD measurement pads (`L3`)
- **Controls:** 3 capacitive touch pads (`J2/IO4`, `J3/IO33`, `J4/IO32`) + tactile `ON/OFF` button (`SW3/IO26`)
- **Files:** KiCad 8 project & Gerbers in [`Inductance Meter V2-0 - KiCAD/`](Inductance%20Meter%20V2-0%20-%20KiCAD/), schematic in [`Schematic-Inductance Meter V2-0.pdf`](Schematic-Inductance%20Meter%20V2-0.pdf), and BOM in [`docs/Simplified_BOM.csv`](docs/Simplified_BOM.csv).

---

## Touch Softkeys & Controls

| Control | Short Tap | 1-Second Hold |
| :--- | :--- | :--- |
| **◀ Left Pad (`J2 / IO4`)** | **VIEW**: Cycle `Main → Analyzer → System/Cal` | **ZERO / REL**: Null shorted leads (or clear if open) |
| **▶ Right Pad (`J3 / IO33`)** | **MODE**: Toggle `CONT` ↔ `1-SHOT` | **HOME**: Return to Main Screen |
| **EXEC Pad (`J4 / IO32`)** | **HOLD / TRIG**: Freeze reading (`CONT`) or trigger (`1-SHOT`) | **ZERO / REL**: Same as holding Left Pad |
| **Side ON/OFF (`SW3 / IO26`)** | Sleep / Wake (or exit About screen) | `≥ 2.5 s`: Open About screen (hold again to reboot) |

---

## Building & Flashing Firmware (PlatformIO)

The V2.0 firmware lives in [`InductanceMeterV2_Firmware/`](InductanceMeterV2_Firmware/) (the legacy single-file Arduino sketch is archived in [`InductanceMeterV2_Firmware/legacy/`](InductanceMeterV2_Firmware/legacy/)).

```bash
cd InductanceMeterV2_Firmware
pio run
pio run -t upload
pio device monitor -b 115200
```

### UART Serial CLI (`U7`, `115200 8N1`)

| Command | Description |
| :--- | :--- |
| `help` / `status` | Print command list or full system, calibration, and battery status |
| `stream on` / `stream off` | Toggle 5 Hz CSV output (`ms,mode,range,freq_hz,L_uH,rings,q_est,jitter_ppm,vbat_v,batt_pct`) |
| `zero` / `zero clear` | Null current lead inductance (`< 1 mH`) or clear stored NVS offset |
| `cal low <nF>` / `cal high <uF>` / `cal reset` | Calibrate and persist reference capacitor values in NVS (`"ind_meter"`) |
| `mode cont\|single` / `page` | Switch measurement mode or advance OLED screen |
| `sleep` / `reboot` | Enter deep sleep or reboot the ESP32 |

---

## Repository Structure

```text
├── InductanceMeterV2_Firmware/       # V2.0 PlatformIO + FreeRTOS + MCPWM firmware
│   ├── include/                      # Pinout, types, XBM bitmaps
│   ├── src/                          # HAL capture, 64-bit DSP, FreeRTOS tasks
│   ├── legacy/                       # Original V1.0 .ino sketch
│   └── platformio.ini
├── Inductance Meter V2-0 - KiCAD/    # KiCad 8 schematic, PCB, 3D models, Gerbers
│   └── Pos files/                    # SMT pick-and-place (top/bottom .pos)
├── New Case/                         # 3D-printed enclosure (STL + A1 Mini 3MF)
├── docs/
│   ├── Inductance_Meter_V2_Manual_Datasheet_ECE_Edition.pdf
│   ├── Simplified_BOM.csv
│   └── ui_screenshots/               # Rendered V2 OLED screens
├── Photos/                           # Hardware & test photos
└── Schematic-Inductance Meter V2-0.pdf
```

---

## License & Authors

Open source under the [LICENSE](LICENSE) file.

**Hardware Team (BSECE 3-4, Polytechnic University of the Philippines, Jan 2025):**
Johanna Abareta, Ken Louise Aycardo, Katrina Dianne Fernandez, Vince Morales, and Robie Elliz Tizon.

**V2.0 RTOS Firmware & ECE Manual:**
Robie Elliz Tizon
