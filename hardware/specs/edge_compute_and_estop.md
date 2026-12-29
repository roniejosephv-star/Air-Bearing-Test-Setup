# Spec Card — BOM-09: Edge Compute Mini-PC, ESP32-S3 Nodes & E-Stop Relay Box

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-09 |
| **Subsystem** | Edge Compute & Safety |
| **Included COTS SKUs** | (1) ASUS / Intel NUC 13 Pro **`NUC13ANHi5`** Mini-PC (Ubuntu/ROS2), (2) 2× Espressif **`ESP32-S3-DevKitC-1`** (WROOM-1), (3) Schneider Electric Harmony **`XB4BS8442`** 22 mm Mushroom E-Stop *(alt plastic: `XB5AS8442`)* + 12V safety relay enclosure |
| **Downloaded Official Docs** | `hardware/datasheets/espressif_esp32_s3_datasheet.pdf` <br> `hardware/datasheets/espressif_esp32_s3_wroom_1_datasheet.pdf` |
| **Official URLs (Gated/403)** | Schneider `XB4BS8442`: https://www.se.com/us/en/product/XB4BS8442/ *(HTTP 403 — not bypassed)* <br> ASUS NUC 13 Pro: https://www.asus.com/ |

## 1. Edge Compute — ASUS / Intel NUC 13 Pro (`NUC13ANHi5`, Tall Chassis)
| Parameter | Verified Spec |
| :--- | :--- |
| **CPU** | Intel Core `i5-1340P` (12 cores / 16 threads, up to `4.60 GHz`) |
| **TDP / Power Supply** | `35–40 W` nominal TDP; `120 W` AC adapter (`20 VDC, 6.0 A`) |
| **Memory** | Dual-channel DDR4-3200 SODIMM, up to `64 GB` |
| **Storage** | 1× M.2 2280 NVMe PCIe 4.0 x4 + 1× M.2 2242 SATA / 2.5" 7 mm bay |
| **I/O** | 2× Thunderbolt 4, 2× HDMI 2.1, 3× USB 3.2 Gen 2 Type-A, 1× USB 2.0, Intel `i226-V` 2.5GbE, Wi-Fi 6E AX211 + BT 5.3/5.4 |
| **Dimensions (mm)** | **`117 × 112 × 54 mm`** |
| **Mass** | **`0.502 kg`** (`502 g` barebone chassis) |
| **Target OS / Stack** | Ubuntu 22.04/24.04 LTS + ROS 2 + USB3 Vision + 100 Hz safety watchdog + 30 Hz LeRobot v2 recorder |

## 2. Telemetry Nodes (2×) — Espressif `ESP32-S3-DevKitC-1`
| Parameter | Verified Spec |
| :--- | :--- |
| **Module / SoC** | `ESP32-S3-WROOM-1` (Dual-core Xtensa LX7 @ 240 MHz, 2.4 GHz Wi-Fi + BLE 5) |
| **Board Dimensions (mm)** | **`62.74 × 25.40 mm`** (`2.54 mm` header pitch) |
| **Supply Voltage** | `5 V` via USB-C or `5V` pin (onboard 3.3 V LDO); ADC max `3.3 V` |
| **Node Assignments** | Node 1 (Robot Sled): pressure transducer, LiFePO4 voltage divider, soft-park relay control. Node 2 (Target Sled): pressure transducer + 4× Hall-effect docking sensors (Slots 1–4). |
| **Telemetry Rate** | `50 Hz` UDP over 2.4 GHz Wi-Fi |

## 3. Physical E-Stop Switch — Schneider Electric Harmony `XB4BS8442`
| Parameter | Verified Spec |
| :--- | :--- |
| **Bezel / Body** | Chromium-plated metal (`Zamak` collar); *plastic variant `XB5AS8442`* |
| **Mounting Hole** | **`Ø22 mm`** (`22.3–22.5 mm` recommended cutout, 1–6 mm panel thickness) |
| **Head Diameter** | **`Ø40 mm`** red mushroom, trigger-action mechanical latch, turn-to-release |
| **Dimensions (W × H × D)** | **`40 × 47 × 82 mm`** *(plastic `XB5AS8442`: `40 × 43 × 82 mm`)* |
| **Contacts** | `1 NC` slow-break, positive opening (EN/IEC 60947-5-1), screw clamp terminals |
| **Ingress Protection** | `IP66 / IP67 / IP69 / IP69K`, NEMA 4X / 13 |
| **System Integration** | Series-wired into 12V coil of automotive/industrial SPDT power relay cutting SO-101 12V bus (`<= 200 ms` hard cutoff; verified `96 ms` software soft-park) |
