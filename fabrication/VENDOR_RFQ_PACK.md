# Staride 1-G Air-Bearing POC Test Bench — Vendor RFQ & Drawing Package

* **Drawing Bundle:** [Staride_1G_POC_Shop_Drawings.pdf](file:///R:/Star_Ride/staride-so101-testbed/fabrication/drawings/Staride_1G_POC_Shop_Drawings.pdf) (4 A3-ratio 300 DPI orthographic sheets)
* **RFQ Line Items CSV:** [vendor_rfq_lineitems.csv](file:///R:/Star_Ride/staride-so101-testbed/fabrication/vendor_rfq_lineitems.csv)
* **Shop STLs (1:1 mm, watertight):** `fabrication/stls/*.stl` ([README_SHOP_SPEC.md](file:///R:/Star_Ride/staride-so101-testbed/fabrication/README_SHOP_SPEC.md))
* **Total Locked Budget:** **₹3,58,000 (\$4,264)** (`bom/bom_procurement.json`)

---

## RFQ Email 1 — New Way Air Bearings (Day 1 Critical Path, 21-day lead)
> **Subject:** RFQ: 6× `S102501` Flat Round Air Bearings + Mounting Hardware (`S8013B06` & `S8013H03`)
>
> Please quote price, lead time, and shipping to India for:
> - **6× `S102501`** — 25 mm Flat Round Porous Carbon Air Bearing (`M3×0.5` port)
> - **6× `S8013B06`** — 13 mm Round-End Ball Mounting Screw (`M10×0.75 × 54 mm`, w/ `16 mm` hex jam nut & `2.3 mm` washer)
> - **6× `S8013H03`** — Nut Housing Assembly (`M10×0.75` I.D. / `M16×2.0` O.D.)
> - *(Optional spare: +1 set of each.)* Please confirm individual certificates and exact shipping lead time.

## RFQ Email 2 — SMC / Festo Pneumatics (7–10 day lead)
- **8× SMC `KQ2L04-M3G`** (`M3×0.5` male w/ gasket → `Ø4 mm` OD PU elbow, 6 active + 2 spares)
- **2× Festo `MS4-LF-1/4-CRM`** (P/N `529395`, `5 µm` filter) + `Ø4 mm` OD blue polyurethane tubing (`5 m`)

## RFQ Email 3 — Local CNC Shop (6061-T6 + C36000 Brass, Peenya / Bommasandra, 7-day lead)
- Attach **`robot_sled_plate_6061_mm.stl`**, **`target_sled_plate_6061_mm.stl`**, and **Sheets 1–2** of `Staride_1G_POC_Shop_Drawings.pdf`.
- Explicitly highlight: **`3× M16×2.0-6H` tapped through-bores** (`Ø14.0 mm` tap drill for `S8013H03` nut housings — **NO** blind `Ø26 mm` pockets!), **`<= 0.05 mm` bottom flatness**, **2× C36000 brass ballast slugs** (`~1.0 kg` pair for optional `5.0 kg` sled upgrade).

## RFQ Email 4 — Metrology & Granite Vendor (`BOM-01` / `BOM-02`, 14-day lead)
- **1× Grade 0 Black Granite Surface Plate**, `1000 × 800 × 100 mm`, `DIN 876` — **require serialized flatness map certificate** (`local ≤ 0.005 mm`, `overall ≤ 0.015 mm`).
- **1× `INSIZE 4903-150A`** precision block level (`0.02 mm/m`).
