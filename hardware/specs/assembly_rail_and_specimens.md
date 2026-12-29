# Spec Card — BOM-07: 340 mm Assembly Rail & Modular Specimens

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-07 |
| **Subsystem** | Rail & Specimens |
| **Included Items** | (1) 340 mm Anodized 6061-T6 4-Slot Rail (45° V-groove), (2) K&J Magnetics `D41` N42 Neodymium Disc Magnets (`5.29 N` pull), (3) TI `DRV5053` / Allegro `A3144` Hall Sensors (4×), (4) 2× PLA-CF Trusses (`120×120×140 mm`), (5) 2× Solar Panels (`250×120×8 mm`), (6) Steel-Slug Calibration Cube (`60×60×60 mm`, `100–400 g`) |
| **Downloaded Official Docs** | `hardware/datasheets/kj_magnetics_d41_datasheet.pdf` <br> `hardware/datasheets/ti_drv5053_datasheet.pdf` <br> `hardware/datasheets/allegro_a3144_datasheet.pdf` *(note: A3144 discontinued; A1104 recommended modern drop-in)* |
| **Downloaded Official Images** | `hardware/images/kj_magnetics_d41_n42.jpg` |

## 1. 340 mm Anodized 6061-T6 Assembly Rail
| Parameter | Specification |
| :--- | :--- |
| **Length × Cross-Section** | `340 mm (L) × 24 mm (W) × 30 mm (H)` (matches MuJoCo `size="0.170 0.012 0.015"`) |
| **Slots & Pitch** | `4` indexed docking slots (`-120, -40, +40, +120 mm`), **`80 mm` pitch** |
| **Alignment Geometry** | `45°` chamfered self-centering V-grooves |
| **Material / Finish** | CNC 6061-T6 (`2700 kg/m³`), hard-coat clear/black anodized |
| **Target Mass** | **`0.250 kg`** |

## 2. Capture Magnets & Hall Sensors
| Component | SKU | Key Verified Specs |
| :--- | :--- | :--- |
| **Capture Magnet** | K&J Magnetics **`D41`** (N42) | `Ø6.35 × 1.59 mm` (`1/4" × 1/16"`), Case 1 pull force **`1.19 lb` (`5.29 N`)** — meets 3–5 N latch target (tune air gap `0.1–0.3 mm` for exact 3–5 N breakaway) |
| **Hall Sensor (Active)** | Texas Instruments **`DRV5053`** | Analog bipolar linear Hall effect, TO-92/SOT-23, `2.5–38 V` supply, works cleanly w/ 3.3 V ESP32-S3 ADC |
| **Hall Sensor (Legacy)** | Allegro **`A3144`** (use `A1104` for new builds) | Digital unipolar switch, open-collector output, 3-pin SIP *(official datasheet archived; Allegro recommends A1104 replacement)* |

## 3. Modular Assembly Specimens (AprilTag `tag36h11` IDs 30–34)
| Specimen | Qty | Outer Dims (`mm`) | Nominal Mass (`kg`) | Material / Construction | AprilTag IDs |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Truss Module** | 2 | `120 × 120 × 140` | `0.120` | 3D-printed PLA-CF (carbon-fiber reinforced PLA) w/ docking foot & steel strike plate | `30`, `31` |
| **Solar Panel Module** | 2 | `250 × 120 × 8` | `0.140` | Rigid framed PCB / composite panel w/ docking lug & strike plate | `32`, `33` |
| **Calibration Cube** | 1 | `60 × 60 × 60` | `0.400` *(tunable `0.100–0.400`)* | PLA-CF shell + removable internal steel slug ballast (`7850 kg/m³`) | `34` |

## 4. Payload-Aware Reach Warning
- Per `config/staride_agent_manifest.json`, with the `12.0 kg·cm` firmware torque ceiling, `400 g` calibration cube must be constrained to `<= 211–228 mm` reach OR tested via static dead-weight fixture. Phase 2 MUST re-run this exact tipping + joint-torque calculation with the **real SO-101 URDF masses (`0.485 kg` moving vs. `0.350 kg` placeholder) and real link offsets (`L1=116, L2=135, wrist-to-TCP=160.47 mm`)**!
