# Spec Card — BOM-08: Overhead Metrology Gantry, Camera, Lens & Lighting

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-08 |
| **Subsystem** | Overhead Metrology |
| **Included COTS SKUs** | (1) Bosch Rexroth `40×40L` Extrusion Gantry (decoupled, 1200 mm camera height), (2) Teledyne FLIR Blackfly S **`BFS-U3-13Y3M-C`** (1280×1024 @ 170 fps) *[alt: Basler `acA1300-200um` @ 203 fps]*, (3) Edmund Optics **`#67-709`** 6 mm f/1.4 C-Mount Lens, (4) CCS **`LDL2`** Linear LED Bar (`5000K` white) + **`PL-LDL2`** Polarizing Plate, (5) Matte `tag36h11` AprilTags |
| **Official URLs** | FLIR Blackfly S: https://www.teledynevisionsolutions.com/products/blackfly-s-usb3/?model=BFS-U3-13Y3M-C *(image HTTP 403 — not bypassed)* <br> Basler `acA1300-200um`: https://www.baslerweb.com/en/shop/aca1300-200um/ *(HTTP 403 — not bypassed)* <br> Edmund Optics `#67-709`: https://www.edmundoptics.com/p/6mm-c-series-fixed-focal-length-lens/22932/ <br> CCS LDL2: https://www.ccsamerica.com/ldl2-series-bar-lights |

## 1. Bosch Rexroth `40×40L` Aluminum Extrusion Gantry (10 mm slot)
| Parameter | Value |
| :--- | :--- |
| **Cross-Section** | `40 × 40 mm` |
| **Linear Mass** | **`1.5 kg/m`** |
| **Area Moments of Inertia** | `I_x = I_y = 9.1 cm⁴` |
| **Mounting Height** | `1,200 mm` above granite guide surface (`Z = 1.20 m`) |
| **Isolation Requirement** | Floor-standing **decoupled** portal frame — zero mechanical contact with granite plate |

## 2. Global-Shutter USB3 Camera — Teledyne FLIR Blackfly S `BFS-U3-13Y3M-C`
| Parameter | Primary: FLIR `BFS-U3-13Y3M-C` | Alternate: Basler `acA1300-200um` |
| :--- | :--- | :--- |
| **Sensor** | onsemi `PYTHON 1300` (1/2", Global Shutter, Mono) | onsemi `PYTHON 1300` (1/2", Global Shutter, Mono) |
| **Resolution** | **`1280 × 1024`** (1.3 MP) | **`1280 × 1024`** (1.3 MP) |
| **Max Frame Rate** | **`170 fps`** (exceeds 120 Hz PRD req) | **`203 fps`** fast / `169 fps` normal |
| **Pixel Size** | `4.8 × 4.8 µm` | `4.8 × 4.8 µm` |
| **Interface** | USB 3.1 Gen 1 (Micro-B locking) | USB 3.0 (Micro-B locking) |
| **Mount** | C-mount | C-mount |
| **Body Dimensions (mm)** | **`29.0 × 29.0 × 30.0 mm`** (excl. mount/conn) | **`29.3 × 29.0 × 29.0 mm`** (excl. mount/conn) |
| **Mass** | **`0.036 kg`** (`36 g`) | **`~0.080 kg`** (`80 g`) |
| **Power** | `3 W` max via USB3 | `~3 W` typical via USB3 |
| **Image Buffer** | `240 MB` | Hardware ring buffer |
| **Compliance** | GenICam / USB3 Vision | GenICam / USB3 Vision (pylon SDK) |

*(Note: Budget alternative Arducam/Waveshare `OV9281` USB module runs `1280×800 @ 120 fps`, 1/4" global shutter, 3 µm pixel, ~$50–150 vs. ~$480–585 for industrial units.)*

## 3. 6 mm C-Mount Lens — Edmund Optics `#67-709` (TECHSPEC® C Series)
| Parameter | Value |
| :--- | :--- |
| **Focal Length** | **`6.0 mm`** |
| **Max Sensor Format** | `1/1.8"` (image circle Ø9 mm — fully covers 1/2" PYTHON 1300 Ø7.9 mm diagonal) |
| **Aperture** | `f/1.4 – f/16` (manual locking iris & focus) |
| **HFOV on 1/2" Sensor** | **`55.9°`** *(covers `~1270 mm` width at `1200 mm` working distance — full `1000 × 800 mm` granite plate visible with margin!)* |
| **Min Object Distance** | `80 mm` |
| **Geometric Distortion** | `-6.84%` (max `< 7.5%`; calibrate via OpenCV pinhole/radtan + 4-corner homography) |
| **Dimensions** | `Ø36.0 × 48.9 mm` (filter thread `M43 × 0.75` w/ adapter) |
| **Mass** | **`0.102 kg`** (`102 g`) |

## 4. Lighting & Fiducials
- **LED Bar:** CCS `LDL2` series direct illumination bar light (white `5000K` SW/SW2, 24 VDC) + snap-on **`PL-LDL2`** linear polarizing plate (cross-polarized with lens polarizer to eliminate specular glare on anodized aluminum/granite/solar panels). *Datasheets require CCS account login — not bypassed.*
- **AprilTags:** Matte non-reflective `tag36h11` stickers — Corner IDs `0–3`, Robot Sled `10–12`, Target Sled `20–22`, Specimens `30–34`.
