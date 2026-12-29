# Pinned Upstream Open-Source Dependencies (`third_party/LOCK.md`)

All upstream packages adopted for the Staride Air-Bearing POC Test Bench (zero reinvention):

| Package / Repo | Source URL | Pinned Commit / Version | License | How Used |
|---|---|---|---|---|
| `TheRobotStudio/SO-ARM100` | https://github.com/TheRobotStudio/SO-ARM100 | *(existing clone in `assets/external/SO-ARM100`)* | Apache-2.0 | Ground-truth `so101_new_calib.urdf` & CAD meshes |
| `Aron0709/so101-sim2real` | https://github.com/Aron0709/so101-sim2real | `86c646eb6f28f59ea7b9bc5b09c69f0f3f47eb61` | MIT (+ Apache-2.0 Menagerie SO-101 XML) | Editable install (`--no-deps`) in `.venv`: ST-3215 servo model (`servo.py`), SysID (`sysid.py`), Feetech backend (`feetech.py`), `kinematics.py`, `calibration.py` |
| `ashBabu/SMASHe` | https://github.com/ashBabu/SMASHe | `7efc4631a7c283201de74b3b252da44201d5987f` | Upstream reference (no LICENSE file — read-only math reference, do NOT copy source verbatim!) | Reference equations for planar GJM & RNS |
| `opencv-python` (`cv2.aruco`) | PyPI | `5.1.0.95` | Apache-2.0 | Native Windows Py3.13 `DICT_APRILTAG_36h11` overhead camera tag detector |
| `mujoco` / `mujoco-core` | PyPI | `4.2.0` | Apache-2.0 | Authoritative 1-G air-bearing physics engine |
| `usd-core` | PyPI | `26.11` | TOST-1.0 | OpenUSD `.usda` generation & validation |
| `gkjohnson/urdf-loaders` | https://github.com/gkjohnson/urdf-loaders | `0.13.1` (ESM CDN / local) | Apache-2.0 | Reference Three.js `up="+Z"` URDF/GLB frame contract for Gate `G7` |

## Packaging Finding (Windows Py3.13)
- `urdf-usd-converter` / `mujoco-usd-converter` require `mujoco-core==4.1.0` and `usd-exchange==3.1.0`, which conflict with our pinned `mujoco==4.2.0` and `usd-core==26.11` (and `tinyobjloader` wheel lacks `ObjReader`). Therefore they are **NOT** installed into `.venv`; our `scripts/generate_from_ssot.py` uses `pxr` (`usd-core 26.11`) cleanly and stays compatible with MuJoCo `4.2.0`.
- `ashBabu/SMASHe` has no explicit `LICENSE` file in the repo root, so we treat it strictly as a **read-only analytical reference** and implement our planar `SE(2)` GJM/RNS module directly from Umetani & Yoshida (1989) + MuJoCo `mj_fullM`.
