---
name: actuator-sysid-st3215
description: >-
  Models and verifies the physical Feetech ST-3215-C047 serial bus servo
  using upstream Aron0709/so101-sim2real patterns: datasheet damping,
  torque-speed back-EMF droop, 4096-tick magnetic encoder quantization,
  integer-step serial latency, optional split-hinge backlash (<=0.5 deg),
  thermal duty budget, and MuJoCo implicit vs implicitfast A/B drift check.
---

# ST-3215 Servo Twin & Solver Parity Skill (Gate G2)

## Datasheet Anchor (`hardware/datasheets/feetech_sts3215_datasheet.pdf`)
- `V_nom = 12 V`, gear ratio `1:345`, `no_load_speed = 4.717 rad/s` (`0.222 s/60°`).
- `rated_continuous = 10.0 kg·cm` (`0.981 N·m` @ `0.9 A`), `PRD_cap = 12.0 kg·cm` (`1.177 N·m`), `stall = 30.0 kg·cm` (`2.942 N·m` @ `2.7 A`).
- `R = 1.0 Ω`, `Kt = 11.0 kg·cm/A`, `encoder = 4096 ticks/rev` (`0.0879°/tick`), `backlash <= 0.5°`.

## Mandatory Rules
1. Never inherit `damping = 0.60 N·m·s/rad` blindly (creates `12.54 kg·cm` passive drag @ `2.05 rad/s`!). Keep passive drag `@ 2.0 rad/s < 1.5 kg·cm`.
2. Reuse `third_party/so101-sim2real` torque-motor, quantization, deadband, and latency patterns; clamp available torque by `tau_stall * clamp(1 - |omega|/omega_noload, 0, 1)`.
3. Always benchmark `implicitfast` vs `implicit` (`mj_step`) on free-floating slew maneuvers because `implicitfast` drops coupled multi-link Coriolis velocity derivatives.
4. Report both **peak** and **RMS** joint torques against `10.0 kg·cm` rated continuous.
