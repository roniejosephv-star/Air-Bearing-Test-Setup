# Spec Card — BOM-05: Untethered HPA Pneumatic Supply & Sensors

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-05 |
| **Subsystem** | Pneumatics (Untethered HPA) |
| **Included COTS SKUs** | (1) `0.35 L` 300-bar Carbon-Wrapped HPA Cylinder (Tuxing/Acecare class), (2) Dual-Stage HPA Regulator (`300 bar -> 4.5 bar`), (3) Festo `MS4-LF-1/4-CRM` (P/N `529395`) 5 µm Filter, (4) 3-Way Anodized Aluminum Manifold (G1/4 -> 3× M3/4 mm push-in), (5) DFRobot `SEN0257` (0–16 bar, 0.5–4.5 V) / Honeywell `PX3` Analog Pressure Transducer |
| **Official URLs** | Festo `529395`: https://www.festo.com/us/en/a/529395/ *(HTTP 403 automated fetch — not bypassed)* <br> DFRobot `SEN0257`: https://wiki.dfrobot.com/Gravity__Water_Pressure_Sensor_SKU__SEN0257 *(SSL chain error in sandbox urllib — not bypassed)* <br> Tuxing 0.35L ref: https://www.tuxingcn.com/ |

## 1. `0.35 L` 300-Bar Carbon-Wrapped HPA Cylinder (Tuxing / Acecare Class)
| Parameter | Value |
| :--- | :--- |
| **Water Capacity** | `0.35 L` (`350 cc` / `~21.4 cu in`) |
| **Working Pressure** | `300 bar` (`30 MPa` / `4,350 psi`) |
| **Hydrostatic Test / Min Burst** | `450–500 bar` test / `~1,020 bar` burst |
| **Construction** | 6061 aluminum liner wrapped in carbon fiber (EN 12245 / ISO 11119-3, CE) |
| **Neck Thread** | `M18 × 1.5 - 6H` |
| **Outer Diameter × Length (bare)** | `Ø55–60 mm × 230–240 mm` |
| **Dry Mass** | `0.45–0.60 kg` cylinder only; `0.80–1.10 kg` w/ HPA regulator/valve |
| **Stored Free Air (300 bar)** | `~105 NL` (at 3× S102501 @ 0.56–0.69 NLPM = `1.68–2.07 NLPM` -> >45 min theoretical, easily clears >=15 min PRD req) |

## 2. Dual-Stage Regulator (`300 bar -> 4.5 ± 0.3 bar`)
| Parameter | Value |
| :--- | :--- |
| **First Stage** | Adjustable HPA bonnet regulator (`M18×1.5` inlet, `300 bar -> 10–16 bar` intermediate) |
| **Second Stage** | Precision diaphragm pneumatic regulator (`16 bar max -> 4.5 bar / 65 psi` regulated output, droop `< 0.08 bar`) |
| **Nominal Operating Point** | `4.5 bar` (`65.3 psi`) — inside New Way S102501 optimal `60–80 psi` (`4.14–5.52 bar`) window |

## 3. Festo `MS4-LF-1/4-CRM` (P/N `529395`) — 5 µm Sintered Air Filter
| Parameter | Value |
| :--- | :--- |
| **Filtration Grade** | **`5 µm`** sintered filter w/ centrifugal separator |
| **Ports** | `G1/4` inlet & outlet |
| **Operating Pressure Range** | `0–14 bar` (`0–1.4 MPa`) |
| **Standard Nominal Flow Rate** | `1,300 L/min` |
| **Output Air Purity Class** | ISO 8573-1:2010 `[6:8:4]` *(pair with upstream oil-free HPA compressor / coalescing stage for Class 1.4.1)* |
| **Materials** | Die-cast aluminum housing, Makrolon® PC bowl w/ guard, NBR seals |
| **Temperature Range** | `-10 °C to +60 °C` |
| **Mass** | **`0.189 kg`** (`189 g`) |

## 4. 3-Way Pneumatic Manifold & Tubing
- Anodized 6061-T6 distribution block (`G1/4` inlet, `3× M5 / Ø4 mm` push-in outlets feeding 3× New Way S102501 `M3×0.5` ports via micro-barbed/threaded adapters & Ø4 mm OD polyurethane tubing).
- Mass estimate: `~0.080 kg` manifold + fittings.

## 5. Analog Pressure Transducer — DFRobot `SEN0257` (ESP32-S3 Watchdog Input)
| Parameter | Value |
| :--- | :--- |
| **Measurement Range** | `0–1.6 MPa` (`0–16 bar`; covers `0–10 bar` testbed span cleanly) |
| **Supply Voltage** | `+5 VDC` |
| **Output Signal** | `0.5–4.5 V` linear analog *(use resistor divider for 3.3 V ESP32-S3 ADC input)* |
| **Accuracy** | `±0.5% to ±1.0% FS` |
| **Thread** | `G1/4` (includes `G1/2` to `G1/4` adapter) |
| **Alternate Industrial SKU** | Honeywell `PX3` / `PX2` Series Heavy Duty Transducer (0–10 bar ratiometric `0.5–4.5 V`, M12/Packard connector) |
