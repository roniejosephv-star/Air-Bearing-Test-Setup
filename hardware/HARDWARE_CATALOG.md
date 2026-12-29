# Staride SO-101 Testbed — Real-World COTS Hardware Catalog & Kinematics Audit

| Field | Value |
| :--- | :--- |
| **Document ID** | STR-SO101-HW-CAT-001 |
| **PRD Reference** | [STR-SO101-PRD-SPEC-001.md](file:///R:/Star_Ride/staride-so101-testbed/docs/STR-SO101-PRD-SPEC-001.md) |
| **Machine-Readable Catalog** | [hardware_catalog.json](file:///R:/Star_Ride/staride-so101-testbed/hardware/hardware_catalog.json) |
| **Upstream SO-101 Repo** | `https://github.com/TheRobotStudio/SO-ARM100.git` (`commit 141aea7bcac2744d92998e30268c413202a56f96`) |
| **Phase** | Phase 1 — Sim-to-Real Digital Twin Grounding |

---

## 1. Executive Summary of Verified Findings

- **Upstream LeRobot SO-101 CAD/URDF Cloned:** Official `SO-ARM100` cloned into `hardware/upstream/SO-ARM100/` (`Simulation/SO101/so101_new_calib.urdf`, `so101_new_calib.xml`, `joints_properties.xml`, **18 STL meshes**).
- **Verified Asset Downloads (Zero Bot-Check/CAPTCHA Bypassing):**
  - **10 valid PDF datasheets/drawings** in `hardware/datasheets/` (all verified `%PDF-` magic bytes).
  - **6 valid official product images/drawings** in `hardware/images/` (JPEG/WEBP magic bytes verified; logo/favicon files discarded).
  - **8 dimensioned Markdown spec cards** in `hardware/specs/` for gated/403/SSL-blocked/custom items.
- **Critical Discrepancies Uncovered vs. Synthetic Placeholder:**
  1. **Arm Moving Mass `+38.6%` heavier:** Real `0.485 kg` (total `0.632 kg`) vs. synthetic `0.350 kg`. Pitching arm mass `+48.1%` (`0.385 kg` vs. `0.260 kg`).
  2. **Max Horizontal Reach `+70.8 mm` (`+19.1%`) longer:** Real **`440.81 mm`** from `shoulder_pan` axis to `gripper_frame_link` TCP vs. synthetic **`370.0 mm`** — driven by non-coaxial `shoulder_lift` forward offset (`30.40 mm`) and much longer `wrist_flex -> TCP` (`160.47 mm` vs. `80.0 mm`).
  3. **Non-Coaxial Link Offsets & Gripper Architecture:** Real arm has asymmetric lateral/forward joint jogs (`28.0 mm` Y offset on upper arm, `5.2 mm` on forearm, `38.84 mm` base-to-pan X offset) and a **revolute single moving jaw** (`-10°..+100°`) rather than the synthetic parallel-jaw slide (`0..25 mm`).
  4. **Motor Torque Ceiling Mismatch:** Upstream `so101_new_calib.xml` uses `±2.94 N·m` (class) / `±3.35 N·m` (actuator); Feetech `ST-3215-C047` datasheet lists **`10 kg·cm` rated / `30 kg·cm` stall**; PRD locks **`12.0 kg·cm` (`1.177 N·m`)** firmware ceiling.
  5. **Upstream STL Unit Bug:** `wrist_camera_mount_so101_v1.stl` is exported in **millimeters** (`[66093.34, 42592.96, 35000.0]` when read as meters) — must scale by `0.001` before MuJoCo import.

---

## 2. Master Real-World COTS Hardware Catalog (BOM-01 to BOM-09, 24 SKUs)

| ID | BOM | Component | Vendor / Brand | Exact SKU / Ref | Dims (mm) | Mass (kg) | Key Verified Spec | Evidence |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| HW-01 | BOM-01 | Grade 0 Black Granite Surface Plate | INSIZE (ref.) | `6900`-series (custom 100 mm) | `1000×800×100` | `240.0` | DIN 876 Gr. 0, `2900–3050 kg/m³`, `Rq<=0.4 µm`, flat `<=0.015 mm` | Spec card + WEBP |
| HW-02 | BOM-02 | `45×90` T-Slot Extrusion | Bosch Rexroth | `3842990300` | `45×90`, slot `10` | `4.2 kg/m` | `A=15.4 cm²`, `I_x=124.6 cm⁴`, `I_y=32.8 cm⁴`, M12/M16 tap | Spec card |
| HW-03 | BOM-02 | M16×1.0 Leveling Feet (3×) | Elesa / Mädler | M16×1.0 Ø70 mm swivel | `M16×1.0`, Ø70 | `0.45` | `10–28 kN`/foot, kinematic 3-pt, `<=0.005 mm/m` | Spec card |
| HW-04 | BOM-02 | EPDM Closed-Cell Foam Bumper | Armacell / ref. | ASTM D1056 `2A2` `20×25` | `20×25×3600` | `0.30` | `100–288 kg/m³`, 25% CD `34.5–62.1 kPa`, `>=414 kPa` tensile | Spec card |
| HW-05 | BOM-02 | Precision Spirit Block Level | INSIZE | `4903-150A` | `150×45×48` | `1.10` | `0.02 mm/m` (`0.001°`), V-groove Ø15–68 mm | Spec card |
| HW-06 | BOM-03 | Ø25 mm Porous Carbon Air Bearing (6×) | New Way | **`S102501`** | `Ø25×13` (Ø23 face) | `0.014` ea | `80 N` @ `60 psi`, `18 N/µm`, `5 µm` gap, `M3×0.5`, Ø13 socket | **4 PDFs + 2 JPGs** |
| HW-07 | BOM-03 | 13 mm Ball-Joint Tooling Stud (6×) | New Way / Prec. | Grade 25 SS Ø13 ball | `Ø13`, M6 stud | `0.025` ea | Self-leveling spherical mount (sold separately from S102501) | PDF (`S102501-C`) |
| HW-08 | BOM-04 | CNC 6061-T6 Baseplates (2×) | Local CNC | ASTM B209 `6061-T6` | `300×220×8` (+ear), `340×140×8` | `1.43 + 1.03` | `2700 kg/m³`, `E=68.9 GPa`, `σ_y=276 MPa`, Pad A `y=+145 mm` | Spec card |
| HW-09 | BOM-04 | C36000 Brass Ballast Slugs | Standard Bar | ASTM B16 `C36000` | e.g. `Ø40×20` | `0.214` ea | `8500 kg/m³`, `E=97 GPa`, `σ_y=310 MPa` | Spec card |
| HW-10 | BOM-05 | 0.35 L 300-bar HPA Cylinder (2×) | Tuxing / Acecare | `TX-0.35L-300BAR` | `Ø58×235` | `0.52` (dry) | `300 bar` WP, `M18×1.5-6H`, EN 12245 / ISO 11119-3, `~105 NL` | Spec card |
| HW-11 | BOM-05 | Dual-Stage Regulator (2×) | Industrial HPA | `300 -> 4.5 bar` | `M18×1.5 -> G1/4` | `0.35` | 1st stage `10–16 bar`; 2nd stage `4.5 bar` (`<0.08 bar` droop) | Spec card |
| HW-12 | BOM-05 | 5 µm Sintered Air Filter (2×) | Festo | **`MS4-LF-1/4-CRM`** (`529395`) | `40×146×40`, `G1/4` | `0.189` | `5 µm`, `0–14 bar`, `1300 L/min`, ISO 8573-1 `[6:8:4]` | Spec card (403) |
| HW-13 | BOM-05 | 3-Way Aluminum Manifold (2×) | SMC / Festo class | `G1/4 -> 3× M5/4mm` | Block | `0.080` | Anodized 6061, `<=10 bar` | Spec card |
| HW-14 | BOM-05 | Analog Pressure Transducer (2×) | DFRobot (alt Honeywell PX3) | **`SEN0257`** | `G1/4`, `Ø22×55` | `0.080` | `0–16 bar`, `5 VDC`, `0.5–4.5 V` analog, `±0.5–1% FS` | Spec card (SSL) |
| HW-15 | BOM-06 | LeRobot SO-101 6-DOF Follower Arm | TheRobotStudio | `so101_new_calib` | Reach `440.8 mm` | `0.632` | Total `632 g`, moving `485 g`, pitching `385 g`, 18 STLs | **Git + URDF + WEBP** |
| HW-16 | BOM-06 | Serial Bus Servo (6×) | Feetech / Seeed | **`ST-3215-C047`** (`108090003`) | `45.2×24.7×35.0` | `0.055` ea | `12V`, `30 kg·cm` stall / `10 kg·cm` rated, `1:345`, 12-bit mag enc | **PDF + JPG** |
| HW-17 | BOM-06 | 12.8V 5Ah LiFePO4 Battery | Drop-In 4S (alt Bioenno) | `LFP-12.8V-5Ah` | `90×70×100` | `0.88` | `64 Wh`, BMS (alt `BLF-12045W` 4.5Ah `0.45 kg`) | Spec card |
| HW-18 | BOM-07 | N42 Neodymium Disc Magnet (4×) | K&J Magnetics | **`D41`** | `Ø6.35×1.59` | `0.0004` | Grade N42, Case 1 pull **`5.29 N` (`1.19 lb`)** | **PDF + JPG** |
| HW-19 | BOM-07 | Hall-Effect Lock Sensor (4×) | Texas Instruments | **`DRV5053`** *(alt A3144->A1104)* | TO-92 / SOT-23 | `0.0005` | Analog bipolar linear, `2.5–38 V` | **2 PDFs** |
| HW-20 | BOM-07 | 340 mm Rail + Specimens | Custom CNC / PLA-CF | `RAIL-340` + 5 specimens | See PRD | `1.17` tot | 4 slots @ `80 mm` pitch, `45°` V-groove, AprilTags 30–34 | Spec card |
| HW-21 | BOM-08 | `40×40L` Extrusion Gantry | Bosch Rexroth | `40×40L` (10 mm slot) | `40×40`, `Z=1200` | `1.5 kg/m` | `I_x=I_y=9.1 cm⁴`, decoupled floor-standing frame | Spec card |
| HW-22 | BOM-08 | 120+ Hz Global-Shutter USB3 Cam | Teledyne FLIR *(alt Basler)* | **`BFS-U3-13Y3M-C`** *(alt `acA1300-200um`)* | `30×29×29` | `0.036` | PYTHON 1300, `1280×1024 @ 170 fps`, USB3.1, C-mount | Spec card (403) |
| HW-23 | BOM-08 | 6 mm C-Mount Lens + Polarized LED | Edmund Optics + CCS | **`#67-709`** + `LDL2`/`PL-LDL2` | `Ø36×48.9` | `0.102` | `f/1.4`, `55.9°` HFOV (1/2"), `-6.84%` dist., 5000K polarized | Spec card |
| HW-24 | BOM-09 | Mini-PC + 2× ESP32-S3 + E-Stop | ASUS/Intel + Espressif + Schneider | `NUC13ANHi5` + `ESP32-S3-DevKitC-1` + `XB4BS8442` | `117×112×54` / `62.7×25.4` / `Ø22` | `0.502` (NUC) | i5-1340P 12C/16T, Dual LX7 240 MHz, 1NC IP66/69K E-stop | **2 PDFs** + Spec card |

---

## 3. Synthetic vs. Real SO-101 Kinematics, Mass & Reach Delta

All real values computed directly from `hardware/upstream/SO-ARM100/Simulation/SO101/so101_new_calib.urdf` and **cross-verified against MuJoCo `MjModel` FK** on `so101_new_calib.xml` (exact parity to 0.01 mm).

| Parameter | Synthetic Placeholder (`manifest` / `xml`) | Real `so101_new_calib.urdf` | Delta (Real − Synth) | Impact / Action for Phase 2 |
| :--- | :--- | :--- | :--- | :--- |
| **`base -> shoulder_pan` Z** | `65.00 mm` | `62.40 mm` (XYZ `[+38.84, 0, +62.40]`, 3D `73.50 mm`) | `-2.60 mm` Z (`+38.84 mm` X offset!) | Base turret is NOT coaxial w/ mounting origin |
| **`shoulder_pan -> shoulder_lift`** | `0.00 mm` (coaxial) | local `[-30.40, -18.28, -54.20] mm` (`3D 64.78 mm`) | **`+51.60 mm`** total Z (`116.60 mm` above base!) | Higher shoulder pivot shifts CoG & reach upward |
| **`L1` (shoulder_lift → elbow_flex)** | `145.00 mm` | **`116.00 mm`** (`x=-112.57, y=-28.00`) | **`-29.00 mm` (`-20.0%`)** | Shorter upper arm w/ `28 mm` offset |
| **`L2` (elbow_flex → wrist_flex)** | `145.00 mm` | **`135.00 mm`** (`x=-134.90, y=+5.20`) | **`-10.00 mm` (`-6.9%`)** | Slightly shorter forearm w/ `5.2 mm` offset |
| **`wrist_flex -> wrist_roll`** | *(lumped w/ wrist)* | `63.73 mm` (`y=-61.10, z=+18.10`) | — | Separate roll pivot |
| **`wrist_roll -> TCP (gripper_frame)`** | *(lumped w/ wrist)* | `98.45 mm` (`x=-7.90, y=-0.22, z=-98.13`) | — | Long follower jaw offset |
| **`wrist_flex -> TCP` total** | `80.00 mm` | **`160.47 mm`** (3D at `roll=0`) | **`+80.47 mm` (`+100.6%`)** | Double placeholder wrist length! |
| **Sum `L1 + L2 + L3`** | `370.00 mm` | **`411.47 mm`** | **`+41.47 mm` (`+11.2%`)** | — |
| **Max Horiz Reach (`shoulder_pan -> TCP`)** | `370.00 mm` | **`440.81 mm`** (`z=114.8 mm`) | **`+70.81 mm` (`+19.1%`)** | Larger overturning lever arm — re-run TC-02 tipping! |
| **Max Horiz Reach (`base_link -> TCP`)** | `370.00 mm` | **`479.65 mm`** (`z=114.8 mm`) | **`+109.65 mm` (`+29.6%`)** | Mount `base_link` offset carefully on sled plate |
| **Max 3D Reach (`shoulder_lift -> TCP`)** | `370.00 mm` | **`410.83 mm`** | **`+40.83 mm` (`+11.0%`)** | — |
| **Max Z Height above `base_link` (TCP)** | `435.00 mm` | **`527.02 mm`** (`r=32.2 mm`) | **`+92.02 mm` (`+21.2%`)** | Well clear of 1200 mm overhead camera |
| **Total Arm Mass (incl. base)** | *(not separated)* | **`0.6320 kg`** (`base=147.0 g`) | — | All 6× STS3215 = `330 g` alone |
| **Arm Moving Mass (excl. base)** | `0.350 kg` | **`0.4850 kg`** | **`+0.135 kg` (`+38.6%`)** | Update sled ballast & torque budgets! |
| **Turret Mass (`shoulder_link`)** | `0.090 kg` | **`0.1000 kg`** | **`+0.010 kg` (`+11.1%`)** | — |
| **Pitching Arm Mass (`upper..jaw`)** | `0.260 kg` | **`0.3850 kg`** | **`+0.125 kg` (`+48.1%`)** | Major impact on `shoulder_lift` gravity torque & tipping! |
| **Gripper Joint Architecture** | Parallel slide `0..25 mm` | Revolute single jaw **`-10°..+100°`** | Architecture mismatch | Replace synthetic jaws w/ real URDF/STL gripper |
| **`shoulder_pan` Limits** | `±148.97°` (`±2.60 rad`) | **`±110.00°`** (`±1.920 rad`) | `-38.97°` each side | Constrain IK & staging bays |
| **`shoulder_lift` Limits** | `±103.13°` (`±1.80 rad`) | **`±100.00°`** (`±1.745 rad`) | `-3.13°` each side | — |
| **`elbow_flex` Limits** | `±126.05°` (`±2.20 rad`) | **`±96.83°`** (`±1.690 rad`) | `-29.22°` each side | — |
| **`wrist_flex` Limits** | `±114.59°` (`±2.00 rad`) | **`±95.00°`** (`±1.658 rad`) | `-19.59°` each side | — |
| **`wrist_roll` Limits** | `±180.00°` (`±3.14 rad`) | **`[-157.21°, +162.79°]`** | Asymmetric | Match real calibration |
| **Actuator Force Range (`N·m`)** | PRD `1.177 N·m` (`12 kg·cm`) | Upstream XML `2.94` / `3.35 N·m` | Must clamp to `1.177` | Keep PRD firmware ceiling enforced in Phase 2 |

---

## 4. Upstream `SO-ARM100` STL Mesh Inventory (18 Files)

Source: `hardware/upstream/SO-ARM100/Simulation/SO101/assets/`

| STL File | Size (KB) | Triangles | Bounding Box Extent (mm, assuming m units) |
| :--- | ---: | ---: | :--- |
| `base_motor_holder_so101_v1.stl` | 1,833.1 | 37,540 | `[47.65, 31.40, 80.20]` |
| `base_so101_v2.stl` | 460.5 | 9,430 | `[110.92, 72.00, 87.00]` |
| `Handle_SO101.stl` *(leader only)* | 461.6 | 9,452 | `[88.12, 25.00, 60.07]` |
| `motor_holder_so101_base_v1.stl` | 1,102.9 | 22,586 | `[28.00, 38.10, 55.08]` |
| `motor_holder_so101_wrist_v1.stl` | 1,027.5 | 21,042 | `[28.00, 36.90, 56.39]` |
| `moving_jaw_so101_v1.stl` | 1,380.5 | 28,270 | `[22.30, 91.99, 48.00]` |
| `rotation_pitch_so101_v1.stl` | 863.0 | 17,672 | `[59.80, 84.20, 46.00]` |
| `sts3215_03a_no_horn_v1.stl` | 845.6 | 17,316 | `[45.40, 24.80, 39.60]` |
| `sts3215_03a_v1.stl` | 931.7 | 19,080 | `[45.40, 24.80, 39.60]` |
| `Trigger_SO101.stl` *(leader only)* | 1,378.7 | 28,234 | `[41.99, 61.00, 32.00]` |
| `under_arm_so101_v1.stl` | 1,929.6 | 39,516 | `[130.70, 24.00, 64.40]` |
| `upper_arm_so101_v1.stl` | 1,272.9 | 26,068 | `[142.17, 24.50, 67.30]` |
| `waveshare_mounting_plate_so101_v2.stl` | 61.3 | 1,254 | `[51.00, 42.00, 7.60]` |
| **`wrist_camera_mount_so101_v1.stl`** | 169.8 | 3,476 | **`[66093.34, 42592.96, 35000.00]`** *(exported in **mm**, scale ×0.001!)* |
| `wrist_camera_so101_v1.stl` | 125.9 | 2,577 | `[32.00, 32.00, 32.90]` |
| `wrist_roll_follower_so101_v1.stl` | 1,406.1 | 28,796 | `[65.20, 52.00, 105.43]` |
| `wrist_roll_pitch_so101_v2.stl` | 2,636.5 | 53,994 | `[62.30, 35.66, 77.83]` |
| `Wrist_Roll_SO101.stl` *(leader only)* | 679.6 | 13,916 | `[65.20, 52.00, 42.85]` |

---

## 5. Verified Downloaded Assets Inventory

### 5.1 Official PDF Datasheets & Drawings (`hardware/datasheets/`, **10 valid `%PDF-` files**)
| File | Size (bytes) | Magic |
| :--- | ---: | :---: |
| `allegro_a3144_datasheet.pdf` | 752,862 | `PDF` |
| `espressif_esp32_s3_datasheet.pdf` | 1,098,115 | `PDF` |
| `espressif_esp32_s3_wroom_1_datasheet.pdf` | 1,280,501 | `PDF` |
| `feetech_sts3215_datasheet.pdf` | 681,228 | `PDF` |
| `kj_magnetics_d41_datasheet.pdf` | 51,530 | `PDF` |
| `newway_flat_round_brochure_v2.pdf` | 9,285,217 | `PDF` |
| `newway_s102501_drawing.pdf` | 208,360 | `PDF` |
| `newway_s102501_lift_load_curve.pdf` | 304,036 | `PDF` |
| `newway_s102501_specs_60psi.pdf` | 713,282 | `PDF` |
| `ti_drv5053_datasheet.pdf` | 1,241,199 | `PDF` |

### 5.2 Official Product Images & Drawings (`hardware/images/`, **6 valid raster images**)
| File | Size (bytes) | Magic | Source |
| :--- | ---: | :---: | :--- |
| `feetech_sts3215.jpg` | 159,576 | `JPEG` | Seeed Studio / Feetech C047 |
| `insize_6900_granite_plate.webp` | 48,436 | `WEBP` | INSIZE official |
| `kj_magnetics_d41_n42.jpg` | 12,495 | `JPEG` | K&J Magnetics D41 |
| `newway_s102501.jpg` | 6,473 | `JPEG` | New Way Air Bearings |
| `newway_s102501_drawing_1024.jpg` | 83,036 | `JPEG` | New Way S102501 drawing |
| `so101_follower.webp` | 133,522 | `WEBP` | `TheRobotStudio/SO-ARM100` |

### 5.3 Dimensioned Markdown Spec Cards (`hardware/specs/`, **8 files**)
- `granite_surface_plate_insize_6900.md`
- `bosch_rexroth_4590_stand_and_level.md`
- `cnc_6061_t6_plates_and_c36000_brass.md`
- `hpa_035l_cylinder_regulator_festo_filter.md`
- `lifepo4_12v_5ah_battery.md`
- `assembly_rail_and_specimens.md`
- `vision_gantry_camera_lens_led.md`
- `edge_compute_and_estop.md`

---

## 6. Blocked / Gated URLs Log (No Bypassing Attempted)

| URL | Status / Reason | Mitigation |
| :--- | :--- | :--- |
| `https://www.insize.com/upload/pdf/6900.pdf` | HTTP 200 returned HTML gate instead of `%PDF-` | Spec card + verified WEBP |
| `https://www.insize.com/upload/pdf/4903.pdf` | HTTP 200 returned HTML gate instead of `%PDF-` | Spec card created |
| `https://www.festo.com/us/en/a/529395/` | HTTP 403 Forbidden | Spec card created |
| `https://www.baslerweb.com/en/shop/aca1300-200um/` | HTTP 403 Forbidden | Spec card created |
| `https://www.teledynevisionsolutions.com/.../blackfly_csmount_frontback_usb3_rhomboid_600px.png` | HTTP 403 Forbidden | Spec card created |
| `https://www.se.com/us/en/product/XB4BS8442/` | HTTP 403 Forbidden | Spec card created |
| `https://wiki.dfrobot.com/Gravity__Water_Pressure_Sensor_SKU__SEN0257` | SSL cert chain error in urllib | Spec card created |
| `https://prod-edam.honeywell.com/.../px3-series/...` | HTTP 404 Not Found | Referenced as alternate in spec card |
| `https://dl.espressif.com/dl/schematics/PDF/ESP32-S3-DevKitC-1_V1.1_Dimensions.pdf` | HTTP 404 Not Found | Downloaded official SoC + WROOM-1 PDFs |
