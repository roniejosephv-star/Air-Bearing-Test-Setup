# Spec Card — BOM-04: CNC 6061-T6 Baseplates & C36000 Brass Ballast Slugs

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-04 |
| **Subsystem** | Sled Structures & Ballast |
| **Part Type** | Custom CNC-machined plates & ballast from standard COTS wrought alloys |
| **Alloys** | Aluminum `6061-T6` (AMS 4027 / ASTM B209) & Free-Cutting Brass `C36000` (ASTM B16) |
| **Material Data Ref** | AZoM / MatWeb / ASM Aerospace Material Specifications |

## 1. Material Properties (Verified Alloy Datasheets)
| Alloy | Density (`kg/m³`) | Elastic Modulus (`GPa`) | Yield Strength (`MPa`) | Standard |
| :--- | :--- | :--- | :--- | :--- |
| **6061-T6 Aluminum** | **`2700`** (`2.70 g/cm³`) | `68.9` | `276` | ASTM B209 / AMS 4027 |
| **C36000 Free-Cutting Brass** | **`8500`** (`8.49–8.50 g/cm³`) | `97.0` | `310` (half-hard) | ASTM B16 |

## 2. Machined Component Envelopes & Mass Budgets
| Part | Dimensions (`mm`) | Material | Bare Plate Mass (approx.) | Target Assembly Mass |
| :--- | :--- | :--- | :--- | :--- |
| **Robot Base Sled Plate** | `300 × 220 × 8` + CNC Pad A ear to `y = +145 mm` (`+15 mm` past plate, `7.5 mm` rim margin around Ø25 mm S102501 @ `y = +125 mm`) | 6061-T6 | `~1.43 kg` (net ~1.35 kg w/ M4/M5 grid) | **`4.00 kg` dry** (`Z_CoG <= 52 mm`; spec `<= 55 mm`) |
| **Target Sled Plate** | `340 × 140 × 8` | 6061-T6 | `~1.03 kg` (net ~0.95 kg w/ M4/M5 grid) | **`2.50 kg` bare sled + `0.25 kg` rail = `2.75 kg`** (tunable to `5.0 kg`) |
| **Brass Ballast Slugs** | Modular stepped cylinders/blocks (e.g., Ø40 × 20 mm = `~214 g` each) | C36000 | `8.50 g/cm³` (`3.15×` denser than 6061-T6) | Tune Robot XY CoM to `(0, 0)` w/ Pad B/C counterweight lugs & Target mass up to `5.0 kg` |

## 3. Critical Interface Notes for Digital Twin
- Robot Base Sled `R_tripod = 125 mm` equilateral tripod:
  - Pad A: `(0.00, +125.00) mm` (requires CNC ear extending to `y = +145 mm`)
  - Pad B: `(-108.25, -62.50) mm`
  - Pad C: `(+108.25, -62.50) mm`
- Target Sled asymmetric tripod (fits inside `340 × 140 mm` plate):
  - Pad A: `(0.00, +50.00) mm`
  - Pad B: `(-130.00, -50.00) mm`
  - Pad C: `(+130.00, -50.00) mm`
- **Phase 2 Alert:** Real SO-101 arm moving mass is `0.485 kg` (vs. `0.350 kg` synthetic placeholder) and real max horizontal reach is `440.81 mm` (vs. `370 mm`). Re-verify Pad B/C counterweight mass & `Z_CoG` margin against real SO-101 URDF in MuJoCo!
