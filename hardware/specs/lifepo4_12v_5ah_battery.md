# Spec Card — BOM-06: 12.8V 5Ah LiFePO4 Battery Pack & SO-101 Arm Reference

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-06 |
| **Subsystem** | Manipulator & Onboard Power |
| **Included Items** | (1) LeRobot SO-101 Follower 6-DOF Arm Kit (`TheRobotStudio/SO-ARM100`), (2) 6× Feetech `STS3215` (`ST-3215-C047` 12V, 30 kg·cm) serial bus servos, (3) `12.8V 5Ah` LiFePO4 Battery Pack (64 Wh) |
| **Downloaded Official Docs** | `hardware/datasheets/feetech_sts3215_datasheet.pdf` <br> `hardware/upstream/SO-ARM100/Simulation/SO101/so101_new_calib.urdf` <br> `hardware/upstream/SO-ARM100/Simulation/SO101/so101_new_calib.xml` |
| **Downloaded Official Images** | `hardware/images/so101_follower.webp` <br> `hardware/images/feetech_sts3215.jpg` |

## 1. Feetech `STS3215` (`ST-3215-C047`, 12V 30 kg·cm) — Key Verified Specs
| Parameter | Verified Spec |
| :--- | :--- |
| **Dimensions (L × W × H)** | **`45.2 × 24.7 × 35.0 mm`** *(STL bbox `45.4 × 24.8 × 39.6 mm` incl. horn)* |
| **Mass** | **`0.055 kg` (`55 g ± 1 g`)** |
| **Operating Voltage** | `12 V` nominal (usable range ~6–12.6 V / up to 14 V per vendor) |
| **Stall Torque @ 12V** | **`30 kg·cm` (`2.94 N·m`)** |
| **Rated / Continuous Torque @ 12V** | `10 kg·cm` datasheet rated (`15 kg·cm` PRD working reference; firmware ceiling `12.0 kg·cm = 1.177 N·m`) |
| **Gear Ratio** | **`1:345`** precision metal gears |
| **No-Load Speed @ 12V** | `0.222 s/60°` (~45 RPM) |
| **Encoder** | 12-bit magnetic absolute (4096 steps / 360°, `~0.088°/step`), backlash `<= 0.5°` |
| **Bus Protocol** | Half-duplex TTL asynchronous serial (1 Mbps, daisy-chain up to 253 servos) |
| **Telemetry Feedback** | Position, speed, load/torque, voltage, current, temperature |

## 2. `12.8V 5Ah` LiFePO4 Battery Pack (Drop-In SLA Footprint Class)
| Parameter | Typical Datasheet Spec |
| :--- | :--- |
| **Chemistry / Nominal Voltage** | LiFePO4 (4S), **`12.8 V`** nominal (charge `14.4–14.6 V`, cutoff `10.0 V`) |
| **Capacity / Energy** | **`5.0 Ah` (`64 Wh`)** |
| **Standard Footprint (L × W × H)** | **`90 × 70 × 100 mm`** (matches PS-1250 SLA form factor; alternate compact PVC pack `~76 × 71 × 58 mm` e.g., Bioenno `BLF-12045W` 4.5Ah) |
| **Mass** | **`0.85–0.90 kg`** (ABS hard-case); `~0.45 kg` for compact 4.5Ah PVC pack (`BLF-12045W`) |
| **Integrated BMS** | Over-charge, over-discharge, over-current, short-circuit protection |
| **Runtime Note** | At ~15–25 W average SO-101 arm + ESP32-S3 load, provides >2.5 hours continuous untethered operation |

## 3. Verification Note
- Note torque discrepancy between Feetech datasheet **rated** torque (`10 kg·cm`), PRD spec (`15 kg·cm` continuous, `12.0 kg·cm` firmware ceiling), and upstream `so101_new_calib.xml` (`forcerange = -3.35..+3.35 N·m` actuator vs `-2.94..+2.94 N·m` default class). Phase 2 digital twin MUST enforce the `1.177 N·m` (`12.0 kg·cm`) firmware ceiling in torque-limited control checks!
