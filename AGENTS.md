# Smart Punching Bag repository guidance

Read `PROJECT_HANDOFF_FOR_CODEX.md` for technical background and user requirements. Treat the **current Raspberry Pi checkout** as the source of truth; bundled Python copies may be older snapshots.

- Main deliverables: reliable synchronized four-sensor data capture, punch detection robust to swinging, six-zone punch localization and geophone-only vs geophone+IMU evaluation.
- Canonical collector: `bag_dataset_gui.py` (`README_bag_dataset_gui.txt`). All 36 STILL trials first, then 36 SWING, 144 DOUBLE ordered pairs including repeats, then 80 negatives. All 296 trials / 360 punches. 212 train / 84 test whole-trial split.
- Six zones: `middle_top`, `middle_bottom`, `left_top`, `left_bottom`, `right_top`, `right_bottom`. Jab/cross/hook NOT labeled separately. Do not add punch-type requirements without user request.
- `--trial-run` is exactly 3 trials, 4 punches: middle_top STILL, middle_top SWING, then middle_top->middle_right DOUBLE; middle_right is trial-run-only.
- Space ends recording and defines the sample-level cutoff. Include late MQTT packets only when corrected timestamps fall inside the original interval. After swing, user stops motion, then 1 s IMU stillness gating before advancing.
- Geophones 500 Hz (G1 top-right, G2 top-left, G3 lower-center); IMU ~100 Hz below G3. MQTT broker on Pi; time-sync CSV `~/geomcu-timesync.csv`. Require real `SYNC` for multi-sensor timing; report `RX_FALLBACK` honestly.
- Warn only when >2% ADC samples near rails; retain exact clipped percentage. Gain reportedly 1x minimum; don't recommend turning it below 1 without verifying analog circuit.
- Avoid training/test leakage across double-punch sequences. Cue time is **not** verified fist-contact ground truth. Keep raw data. Model performance not yet established.
- Run syntax/unit checks; label simulated vs hardware-verified testing. Protect hardware from direct punches. Don't claim it is physically tested based on synthetic packets alone.
