# Stage 10 Report — Vendor RFQ / 2D Shop Drawings, `G10` Free-Float AOCS, `511bee3` Sweep & GitHub Sync Prep

* **Date:** `2026-12-30`
* **Status:** **`G0`–`G11` COMPLETE (`8/8` automated gates · `4/4` `G10` unconstrained free-float · `9/10` `511bee3` sweep · 4-sheet 2D PDF + Vendor RFQ ready)**

---

## 1. Item 1 — Vendor RFQ & 2D Shop Drawings Pack (`G11`)
- **Combined 4-Sheet Blueprint PDF:** [Staride_1G_POC_Shop_Drawings.pdf](file:///R:/Star_Ride/staride-so101-testbed/fabrication/drawings/Staride_1G_POC_Shop_Drawings.pdf) (`1.27 MB`, 300 DPI)
  - Sheet 1: `robot_sled_plate_6061_mm.stl` (`300×258×8 mm`, `46 mm` `Pad A` ear, `3× M16×2.0` thru-bores for `S8013H03`, twin `88×46×3 mm` ballast pockets, full Rev F `S102501 + S8013B06 + S8013H03 + SMC KQ2L04-M3G` stackup section showing `Z=27.0 mm`)
  - Sheet 2: `target_sled_plate_6061_mm.stl` (`340×140×8 mm`) + `35°` chamfered `±6 mm` dock funnel shroud section (`125.0 mm` throat, `145.6 mm` top capture)
  - Sheet 3: `cassette_solar_wing_mm.stl` (`42.0 mm` inner gap / `5.0 mm/side`) + universal T-handle (`Ø16 mm` stem, `46 mm` total height)
  - Sheet 4: Full `1000×800 mm` granite layout, raised `EPDM` bumper (`+15.5..+40.5 mm`), `3-point` kinematic legs (`FL/FR/RC`), locked **₹3,58,000 (\$4,264)** BOM summary
- **RFQ Templates & Line Items:** [VENDOR_RFQ_PACK.md](file:///R:/Star_Ride/staride-so101-testbed/fabrication/VENDOR_RFQ_PACK.md) · [vendor_rfq_lineitems.csv](file:///R:/Star_Ride/staride-so101-testbed/fabrication/vendor_rfq_lineitems.csv)

---

## 2. Item 2 — `G10`: Unconstrained Free-Float (`tether_k = 0.0`) Dual-Float Assembly
Built in [run_g10_freefloat_aocs.py](file:///R:/Star_Ride/staride-so101-testbed/sim/run_g10_freefloat_aocs.py) using `mujoco.MjSpec` (leaving the passive `1-G` bench `staride_bench_1g.xml` strictly untouched!):
- **Physical Reaction Wheel (`rw_flywheel`):** steel disk `Ø120×10 mm`, `Izz = 0.0016 kg·m²`, `±0.12 N·m` torque cap, `±600 rad/s` max speed (true angular-momentum exchange hinge joint!).
- **Cold-Gas HPA Micro-Thrusters:** `±0.40 N` cap (`Isp = 65 s`) drawing from the onboard `0.35 L` 300-bar HPA tank (`105 NL`).

| Metric | Passive `S3_untethered_0` (`tether_k=0.0`) | **`G10` (`tether_k=0.0` + RW & Cold-Gas AOCS)** |
|---|---:|---:|
| Picked / Docked | `3/4 · 0/4` (`FAIL`) | **`4/4 · 4/4` (`PASS`)** |
| Max Robot Recoil / Yaw | `287.4 mm / 160.6°` | **`15.4 mm / 5.09°`** |
| Max Target Recoil | `151.9 mm` | **`20.7 mm`** |
| Dock Tilts (`S1`–`S4`) | `0°–87.2°` | **`0.00°` on ALL 4 modules!** |
| RW Peak Torque / Speed | — | **`0.120 N·m / 39.7 rad/s`** (`6.6%` of cap!) |
| Total Cold-Gas Impulse / Air | — | **`6.87 N·s / 8.80 NL`** (**`8.4%`** of `0.35 L` tank!) |
| `MinPadFz` | `8.31 N` | **`10.62 N`** |

- Video inspected: [g10_freefloat_aocs_4mod.mp4](file:///R:/Star_Ride/staride-so101-testbed/reports/renders/g10_freefloat_aocs_4mod.mp4) (`00:46`–`01:02`) · Report: [g10_freefloat_aocs_report.json](file:///R:/Star_Ride/staride-so101-testbed/reports/g10_freefloat_aocs_report.json)

---

## 3. Item 3 — Refreshed Proof MP4s & Perturbation Sweep on Commit `511bee3`
- **Refreshed MP4s (exact COTS `+9.0 mm` stackup + raised `EPDM` bumper):**
  - `reports/renders/bench_stage1_4mod.mp4` (`4/4 · 4/4`, `rms τ₂=5.00 kg·cm`, `MinPadFz=10.65 N`, `0.00°` tilt)
  - `reports/renders/bench_stage2_4mod.mp4` (`4/4 · 4/4`, `rms τ₂=5.03 kg·cm`, `recoil=19.93 mm/4.78°`, `MinPadFz=10.64 N`, `0.00°` tilt)
  - `reports/renders/bench_stage3_4mod.mp4` (`4/4 · 4/4`, `rms τ₂=5.04 kg·cm`, `recoil R=16.52 mm / T=16.57 mm`, `MinPadFz=10.64 N`, `0.00°` tilt)
- **Perturbation Sweep ([perturbation_sweep_report.json](file:///R:/Star_Ride/staride-so101-testbed/reports/perturbation_sweep_report.json), `353.9 s`):** **`9/10 PASS`** (every stabilized case hit `4/4`, `0.00°` tilt, `18.5–18.6 N` `truss_right` grip, `10.62–13.90 N` `MinPadFz`; only unstabilized `S3_untethered_0` failed as expected — now solved by `G10`!).

---

## 4. Item 4 — GitHub Sync Readiness
- Authenticated account confirmed: **`roniejosephv-star`** (`repo, read:org, gist, workflow` scopes). No remote created or pushed yet.
- Exact submodule conversion + repo creation + push commands ready in [GITHUB_SYNC_GUIDE.md](file:///R:/Star_Ride/staride-so101-testbed/docs/GITHUB_SYNC_GUIDE.md).
