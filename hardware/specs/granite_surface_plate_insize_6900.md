# Spec Card — BOM-01: Grade 0 Black Granite Surface Plate (1000 × 800 × 100 mm)

| Field | Value |
| :--- | :--- |
| **BOM ID** | BOM-01 |
| **Subsystem** | Guide Surface |
| **Reference Series / SKU** | INSIZE Code `6900` Series (Grade 0 workshop/inspection DIN 876) — custom thickness 100 mm (note: standard catalog `6900-0128` is 1200 × 800 × 160 mm) |
| **Standard** | DIN 876 / ISO 8512-2 Grade 0 |
| **Official URL** | https://www.insize.com/product/6900.html |
| **Direct PDF URL (Blocked/HTML Gate)** | https://www.insize.com/upload/pdf/6900.pdf *(returned HTML instead of `%PDF-` during automated fetch; not bypassed)* |
| **Local Reference Image** | `hardware/images/insize_6900_granite_plate.webp` |

## Verified Dimensions & Mass

| Parameter | Specification | Notes |
| :--- | :--- | :--- |
| **Usable Work Surface (W × D)** | `1000 × 800 mm` | Locked testbed baseline |
| **Plate Thickness (H)** | `100 mm` | PRD range 100–150 mm; custom-lapped order to hit 100 mm |
| **Volume** | `0.080 m³` | `1.00 × 0.80 × 0.10 m` |
| **Material** | Fine-grain black diabase / gabbro granite (Indian black granite) | Mohs 6–7, Vickers 850–900 HV |
| **Density** | `2900–3050 kg/m³` (nominal `3000 kg/m³`) | Typical Indian black granite metrology stock |
| **Estimated Mass** | **`232–244 kg`** (nominal **`240 kg`** @ 3000 kg/m³) | Note: standard 150 mm plate would be ~360 kg |

## Flatness, Finish & Material Properties

| Property | Value | Standard / Testbed Req |
| :--- | :--- | :--- |
| **Overall Flatness (DIN 876 Grade 0, L = 1000 mm)** | `<= 0.008–0.015 mm` | DIN 876 Gr. 0 formula `4 × (1 + L/1000) µm = 8 µm` for 1000 mm; testbed max `0.015 mm` |
| **Local Flatness (100 × 100 mm)** | `<= 0.005 mm` | Required for zero-drift air-bearing film stability |
| **Surface Finish (`Rq` RMS)** | `<= 0.4 µm RMS` | Exceeds New Way S102501 recommended `<= 16 µin RMS` (0.4 µm) |
| **Compressive Strength** | `250–280 N/mm²` | Typical black granite |
| **Flexural Strength** | `13–22 N/mm²` | Typical black granite |
| **Linear CTE** | `(5.0–7.5) × 10⁻⁶ K⁻¹` | Low thermal drift |

## Procurement Verification Notes
- Standard catalog sizes near 1000 × 800 mm typically ship at 120–160 mm thickness (e.g., INSIZE `6900-0128` 1200×800×160 mm, 461 kg).
- Specify **flatness contour map certificate** and **3-point kinematic support pad markings** (0.22L / 0.22W Airy/Bessel points) on PO.
- Never mount gantry frame directly onto granite plate; decouple gantry onto floor stand.
