# Stage 02 Report — Closed-Loop BOM Optimization & Procurement Lock

* **Status:** `PASS` (Physics-Locked, INR/USD Reconciled, CSV Regenerated)
* **Timestamp:** `2026-12-29 08:50`
* **Agent Mode:** Autonomous

## 1. What Was Executed
- Updated `config/staride_agent_manifest.json` (`v1.1.0`) with Stage 1 MuJoCo-verified ground truth (`370 mm` max reach, `0.26 kg` pitching arm / `0.09 kg` turret, `2.75 kg` target sled total, `Z_CoG = 52 mm`, CNC mounting ear note, `0.005 mm/m` fine-leveling target, payload-aware reach envelope, and `TC-01`–`TC-07` verified results).
- Locked `bom/bom_procurement.json` (`v1.1.0`) on **Grade 0 Black Granite + Untethered HPA + Stock STS3215 SO-101** (**₹0 servo upgrade delta**).
- Reconciled every item's `unit_price_usd = round(unit_price_inr / 84.0)` and regenerated `bom/bom_procurement.csv` programmatically.
- Ran cross-file parity assertions between JSON, CSV, manifest, and `sim/staride_so101_mujoco.xml`.

## 2. Locked BOM Cost & Lead-Time Summary
| Item | Subsystem | Qty | Unit (₹) | Line (₹) | Unit ($) | Line ($) | Lead (d) | Critical |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| **BOM-01** | Guide Surface (Grade 0 Granite) | 1 | ₹65,000 | ₹65,000 | $774 | $774 | 14 | Yes |
| **BOM-02** | Stand & M16×1.0 Leveling | 1 | ₹28,000 | ₹28,000 | $333 | $333 | 10 | Yes |
| **BOM-03** | Ø25 mm Porous Carbon Air Bearings | 6 | ₹14,500 | ₹87,000 | $173 | $1,038 | **21** | Yes (Critical Path) |
| **BOM-04** | CNC 6061-T6 Sleds + Pad A Ear + Ballast | 2 | ₹12,000 | ₹24,000 | $143 | $286 | 7 | Yes |
| **BOM-05** | Pneumatics (Untethered 0.35L HPA) | 2 | ₹18,500 | ₹37,000 | $220 | $440 | 10 | Yes |
| **BOM-06** | LeRobot SO-101 (Stock STS3215) + LiFePO4 | 1 | ₹26,000 | ₹26,000 | $310 | $310 | 10 | Yes |
| **BOM-07** | 340 mm Rail + Specimens + Static Fixture | 1 | ₹11,000 | ₹11,000 | $131 | $131 | 5 | No |
| **BOM-08** | 4040 Gantry + 120 Hz Global-Shutter Cam | 1 | ₹42,000 | ₹42,000 | $500 | $500 | 12 | Yes |
| **BOM-09** | Mini-PC + 2× ESP32-S3 + E-Stop Box | 1 | ₹38,000 | ₹38,000 | $452 | $452 | 5 | No |
| **TOTAL** | **Locked Baseline Build** | — | — | **₹358,000** | — | **$4,264** | **21 d** | (`₹358k / 84 = $4,261.90`) |

## 3. Physics-Driven BOM Diff (Baseline → Locked)
| Item | Baseline State | Locked Change | Engineering Reason | Cost Delta |
| :--- | :--- | :--- | :--- | ---: |
| **BOM-02** | `0.02 mm/m` spirit level | Require `<= 0.005 mm/m` fine-leveling procedure with M16×1.0 jacks | `TC-01`: `0.02 mm/m` drifted `14.55 mm` in 30 s; `0.005 mm/m` achieves `3.64 mm` | ₹0 |
| **BOM-04** | Rectangular `300×220 mm` plate | Add **CNC Pad A mounting ear (+15 mm)** + B/C counterweight lugs; specify `2.75 kg` target sled w/ rail | Eliminated `15 mm` overhang of `robot_pad_A` (`R_tripod = 125 mm`); preserves `3.29 N` min pad load | ₹0 |
| **BOM-06** | Flagged `TORQUE FAIL` (`16.39 kg·cm`) | Retain stock Feetech STS3215 + enforce `12.0 kg·cm` firmware ceiling & payload reach envelope | `120–140 g` specimens stay `<= 11.4 kg·cm` across full `370 mm` reach | ₹0 |
| **BOM-07** | Unconstrained 400 g cube test | Add static dead-weight tipping fixture / `<= 211 mm` robot pickup rule | Keeps arm inside `80%` torque ceiling while validating `TC-02` tipping at `370 mm` | ₹0 |
| **All USD** | Hardcoded sum `$4,290` (`0.65%` drift) | Reconciled `unit_price_usd = round(INR / 84.0)` → `$4,264` | Eliminated currency rounding drift between JSON and CSV | `-$26` |

## 4. Critical-Path & Sourcing Split
- **Order Day 1 (Critical Path, 21 days):** `BOM-03` (New Way S102501 / equivalent Ø25 mm porous carbon air bearings — global distributor).
- **Order Week 1 (India/Local Precision, 10–14 days):** `BOM-01` granite plate (Bangalore/Pune metrology vendor, request flatness map), `BOM-08` 120 Hz global-shutter camera + 4040 extrusion, `BOM-02` stand, `BOM-05` HPA + Festo/SMC fittings, `BOM-06` SO-101 arm kit.
- **Fabricate Week 2 (5–7 days):** `BOM-04` CNC plates w/ Pad A mounting ear (Peenya/Bommasandra), `BOM-07` rail/specimens (3D print + anodize), `BOM-09` Mini-PC/ESP32-S3/E-stop.

## 5. Files Created / Updated
- `config/staride_agent_manifest.json` — Synchronized to `v1.1.0` (`PASS`).
- `bom/bom_procurement.json` — Locked baseline with physics notes & reconciled USD.
- `bom/bom_procurement.csv` — Regenerated cleanly from JSON.
- `reports/stages/STAGE_02_BOM_AND_COSTING.md` — This Stage 2 report.

## 6. Human Review Checkpoint
- Total locked BOM is **₹358,000 ($4,264)** with zero unbudgeted servo upgrades. Release the RFQ for **`BOM-03`** first to lock the 21-day critical path.
