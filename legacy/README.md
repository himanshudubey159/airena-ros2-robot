# Legacy Firmware Snapshots

This folder preserves the original single-file ESP32 Arduino prototypes exactly as they were built and tested during iteration. They are kept for traceability and comparison with the restructured PlatformIO firmware under [`firmware/`](../firmware/).

| File | Description | Key Behavior |
|---|---|---|
| [`og_line_follower_3am.ino`](og_line_follower_3am.ino) | Original pure PID line follower | 3-sensor PID, cornering speed adaptation, edge-correction ramp, single-stage 3 s line-lost search |
| [`v4_finalir.ino`](v4_finalir.ino) | Final IR line follower | Adds early junction latching (left-hand priority) and two-stage recovery (360° sweep → forward creep → halt) |
| [`v3_uv.ino`](v3_uv.ino) | Ultrasonic obstacle avoider (v3) | No-servo chassis tank-turn scanner, 30 cm threshold, **Left → Center → Right** priority |
| [`v4_finaluv.ino`](v4_finaluv.ino) | Final ultrasonic obstacle avoider (v4) | 20 cm threshold, **Right → Center → Left** priority, optional **270° rear recovery check** |

> For new development and flashing, use the modular firmware in [`firmware/`](../firmware/) — see [`docs/firmware-evolution.md`](../docs/firmware-evolution.md) for what changed and why.
