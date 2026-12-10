SMART PUNCHING BAG — SPACEBAR GUI DATASET COLLECTOR
==================================================

FILES
  bag_dataset_gui.py is STANDALONE. It replaces the earlier terminal-driven
  workflow for new recordings. You do not need bag_dataset_collector.py.

RUN ON THE RASPBERRY PI DESKTOP
  cd ~/geoscope-gateway
  source .venv/bin/activate
  python bag_dataset_gui.py --dry-run
  python bag_dataset_gui.py --pilot
  python bag_dataset_gui.py --trial-run
  python bag_dataset_gui.py

  Start timesync_server.py in another terminal and confirm MQTT is connected.
  This script needs a graphical desktop. If SSH says "no display," open a
  terminal on the Pi via Raspberry Pi Connect (desktop), or configure X11.
  Python dependency: paho-mqtt; system Tk: sudo apt install python3-tk.

QUICK THREE-TRIAL LIVE CHECK (--trial-run)
  Records exactly these three trials, in this order:
    1. STILL: middle_top, SOFT, bag held steady
    2. SWING: middle_top, SOFT, bag initially still, free to swing after punch
    3. DOUBLE: middle_top -> middle_right, SOFT, first from still,
       then the second hit ~1.1 s later during swinging
  All three together are 4 actual punches, 3 recorded trials.

  IMPORTANT: "middle_right" is the literal location requested for this
  quick test; it is NOT one of the six zones in the full training set.
  The full training plan stays unchanged.

  Each recording begins after the countdown. End it with SPACE. For trials
  2 and 3, stop the bag after SPACE; the GUI requires a full second of
  IMU-confirmed stillness before the next trial.

  After accepting all three recordings, a separate data plot window opens.
  It shows three columns (one per trial) and three rows:
    - Raw geophone waveforms G1/G2/G3, with each channel's baseline removed
    - IMU acceleration magnitude relative to gravity
    - IMU gyroscope magnitude
  Dashed time markers indicate *cues*, NOT verified fist-bag contact times.
  Figures and metadata saved under ~/bag_training/trialrun_YYYYMMDD_HHMMSS/:
      trial_run_overview.png
      trial_run_overview.svg
      trial_run_data_summary.txt
  The original trial_data/T0001_a1/... CSVs are retained. If plot display
  fails, the raw sensor CSVs are still saved. To enable plotting:
      pip install matplotlib

PREREQUISITES
  - Mosquitto MQTT broker running on the Pi (usually managed by systemd)
  - All three geophones and ESP32 IMU powered, on the broker Wi-Fi network,
    and publishing data to the expected MQTT topics
  - timesync_server.py running in ANOTHER terminal, and an updated
    ~/geomcu-timesync.csv containing fresh clock measurements
  - Raspberry Pi desktop GUI session (e.g. Raspberry Pi Connect)
  - Python virtual environment containing paho-mqtt and matplotlib
  To verify broker service:
      sudo systemctl status mosquitto
  In terminal 1:
      cd ~/geoscope-gateway && source .venv/bin/activate
      python timesync_server.py
  In terminal 2 (Pi graphical desktop):
      cd ~/geoscope-gateway && source .venv/bin/activate
      python bag_dataset_gui.py --trial-run

RESUME
  python bag_dataset_gui.py --resume ~/bag_training/dataset_YYYYMMDD_HHMMSS

  --block single_steady | single_release | double | negative  (optional)
  --pilot starts a separate 10-trial session; does not alter the full plan.

SCHEDULE: 296 TRIALS, 360 TOTAL PUNCHES
  1. STILL     36 single-punch trials, bag held steady
  2. SWING     36 single-punch trials, initially still, then released after hit
  3. DOUBLE   144 ordered pairs (including identical zones), first from rest,
              second on cue about 1.1 seconds later while moving
  4. NO PUNCH 80 negative recordings, organized by condition

  6 zones: middle_top, middle_bottom, left_top, left_bottom,
           right_top, right_bottom.
  Single: each of 6 zones x 2 intensities has 3 repetitions per bag state.
  Double: each of 6x6 ordered zone pairs x 2 intensities has 2 repetitions.
  Two-punch pair counts as ONE trial in the total-progress counter.
  Train/test split: 212 / 84 complete trials (~72% / 28%).

GUI OPERATION
  ENTER or BEGIN: start the experiment after setup (and at block changes).
  Large text: TYPE, PUNCH 1, PUNCH 2 (or None), INTENSITY,
              COMPLETED x / 3 (singles), x / 2 (doubles),
              or x / condition count (no-punch), TOTAL x / 296 at top-right.
  The countdown starts the recording automatically for punch trials.
  Audible + visible punch cues are approximate timestamps: first cue at 0.8s,
  second cue at 1.9s for doubles. Punch at each cue.
  SPACE: stop the current recording immediately. This defines the end of its
  timestamp interval; only sample timestamps BEFORE Space go into that trial.
  Continue for ~2s after the final punch before Space; otherwise the trial
  is flagged as too short.
  The program collects delayed GeoMCU MQTT batches for 2.7s, then exports.

  If bag was free to swing, STOP THE BAG after pressing Space. The GUI checks
  the last ~0.45s of fresh IMU samples for small gyro and acceleration
  variation. It requires 1.0s continuous stillness before advancing.
  The UI shows measured gyro and acceleration variation during this wait.
  Adjust STILL_GYRO_RMS_MAX and STILL_ACCEL_STD_MAX near the top if necessary.
  These thresholds are heuristics, not a physical guarantee of zero motion.

  After successful saves, the next punch trial starts with a countdown.
  At block changes, ENTER is required so you can alter the restraint/setup.
  P toggles pause outside an active recording.

  For NO-PUNCH trials, the GUI requires ENTER for EACH recording so you can
  arrange the specified motion, RELEASE the bag and immediately press ENTER
  to capture free swing with no further contact. SPACE ends the recording.
  The program still waits for stillness between moving negative trials.
  Creating motion by hitting/striking the bag is NOT a no-punch negative.

  If QC flags missing samples, clipping, short captures or timestamp fallback,
  you see a REVIEW screen. Press R to reject/retry, or ENTER to accept the
  flagged example anyway. Failed exports cannot be accepted.

DATA OUTPUTS (UNDER ~/bag_training/dataset_YYYYMMDD_HHMMSS/)
  trial_plan.json/csv: planned sequence, labels, train/test split
  trials.csv: actual start/Space-stop Pi monotonic times, quality flags
  events.csv: expected punch cue times and location labels (NOT actual impact!)
  operator_actions.jsonl: exact Space times and start/cue/stop/save events
  trial_data/T0001_a1/g1.csv, g2.csv, g3.csv, imu.csv:
       raw geophone ADC values / IMU xyz samples, MCU timestamps, reconstructed
       Pi-monotonic timestamps and trial-relative timestamps
  raw_packets.jsonl: uninterrupted received MQTT messages (not just trials)
  protocol.json, session_notes.txt, timesync_snapshot.csv

IMPORTANT CAVEATS
  1. Space stops the trial, but it is NOT a verified punch-contact timestamp.
     On-screen/audio cues are approximate. Use external video or independently
     annotate punch onsets before evaluating detection timing accurately.
  2. UDP time-sync mapping is used for sample-level timing. A sensor with
     missing/bad sync uses reception fallback and gets a quality warning.
     Check quality warnings before using a trial for training/testing.
  3. The no-punch negatives are particularly important for false-positive
     evaluation, including natural swings and swing reversal without contact.
  4. Train/test split in ONE session tests same-session performance. For a
     credible generalization claim, collect a different-day held-out session.
  5. Never punch sensor boards, loose wires or battery hardware.
  6. Held-steady punches may differ because of the restraint itself; label this
     as a separate condition and don't mistake it for a clean isolated waveform.
