# Smart bag: first gym visit

## Goal
Collect labeled raw geophone waveforms, measure dropout/clipping, and learn whether bag sensor mounting is mechanically repeatable. **Do not claim calibrated force or 2D localization yet.**

## Required
- Existing two working GeoMCU+geophone units at 500 Hz with unique MQTT IDs and current UDP time-sync firmware
- Raspberry Pi 4 with `GeoMCU-Net`, Mosquitto and `timesync_server.py`
- Safe 12.0 V regulated power for both GeoMCUs, branch protection/strain relief, and 5 V adequate Pi supply
- Two *secure, non-strike-zone* mounts; protective enclosures for PCBs; no exposed conductive parts
- Laptop able to join Pi hotspot and SSH; charged, backup USB/serial cable as needed
- Permission from gym owner and anyone in video; phone/video optional but recommended

## Mounting pilot
Start with G1 near upper quarter and G2 near lower quarter, at same circumferential angle, on the side away from direct punches. Mark exact distance from top, angle around circumference, and sensor axis. Use the same orientation and a repeatable strap tension; mechanically retain housings and wires. Avoid hard or protruding objects in strike zones. Record bag type, mass if known, padding/water fill, strap location and condition. If coupling is poor, try a different removable mount and record a separate session.

## On Raspberry Pi (separate terminals)
```
source ~/geoscope-gateway/.venv/bin/activate
python ~/geoscope-gateway/timesync_server.py
```
Run `run_gateway.py` separately if you want its original JSON data archive. The gym capture utility is a separate MQTT subscriber and does not require the gateway.

```
source ~/geoscope-gateway/.venv/bin/activate
python ~/geoscope-gateway/gym_capture.py --bag-type fabric-heavy-bag
```

For a live waveform, launch your existing visualizer in another terminal or desktop session:
```
python ~/geoscope-gateway/visualizer.py --no-gateway
```
The `--no-gateway` option only prevents an extra gateway process; live plots still subscribe directly to MQTT.

## CLI recorder commands
- `status` — both sensors connected, packet counts and near-rail samples
- `run rest none none none still 15` — quiet control, after countdown
- `run swing none none none swinging 15` — bag motion without strikes
- `run jab left upper light still 20` — 20s block, one kind of punch only
- `run cross right upper medium still 20`
- `run hook left lower light still 20`
- `run uppercut right lower medium still 20`
- `mark sensor_repositioned` — free-text marker; for meaningful modifications start a new recording session
- `quit` — write trials/notes/metrics and copy the UDP sync CSV

`run` performs a countdown then starts the timed block so one person can operate it. Every packet is stored continuously even outside labeled blocks. Do **not** treat the packet receipt time as the true ADC sampling instant.

## Test plan (pilot, not a complete ML training set)
1. 15s silent/background control.
2. 15s bag swung without punching; gentle swings first.
3. 10 gentle taps at the marked upper striking zone, then 10 at lower zone; different `run` blocks.
4. Jab, cross, hook, uppercut: approx. 10 isolated punches per type at light intensity, one type per 20–30s block; keep strike zone constant in these type comparisons.
5. Repeat selected types at medium intensity; keep zones consistent.
6. Repeat 1–2 blocks while bag is already swinging.
7. Optional: repeat one block after remounting sensors to measure mount sensitivity (new session).
8. At end, repeat 15s quiet and 15s swing controls.

Keep punches comfortably controlled; stop if any mounting loosens. Allow separation between punches so one waveform decays before the next. Take a photo of each mounting location/axis and record dimensions, gain settings and conditions. A phone video showing only the bag can help correct labels if recording is permitted. Record which participants/sessions each trial came from so a future ML model can be evaluated on held-out sessions/people.

## Verify data before leaving the gym
Run `status`; both geophones must be LIVE, sample counts increasing, and near-rail fraction preferably near zero. Watch the plots for clipped flat-topped transients. Check `~/bag_sessions/<session>/packets.jsonl` is increasing. On quit, also get `trials.csv`, `notes.csv`, `session.json`, `timesync_snapshot.csv` and `capture_stats.json`.

Analyze:
```
python ~/geoscope-gateway/check_capture.py ~/bag_sessions/YYYYMMDD_HHMMSS
```
`timesync_snapshot.csv` contains **estimated** UDP clock corrections; it does not establish ground-truth sub-millisecond synchronization. For location modeling, independently measure sync error and confirm the firmware's packet `sendTime` refers to the correct ADC buffer. 

## Next stages
- Extract punch-centered windows offline, retain both raw signals and sensor time stamps; check sample continuity and sync reliability.
- Train a punch/no-punch baseline (RMS and spectral features, threshold or random forest).
- Train high/low impact-zone classifier from the two sensors, using held-out sessions.
- Add bag-mounted 6-axis IMU for swing/rotation and more informative relative strength/direction scores.
- Only estimate absolute force with suitable calibration to a reference instrument, not from arbitrary ADC peaks.

## Inspect one labeled block
After stopping the recorder, preview a block (rough timing using packet receipt, for data-quality checks, NOT TDOA):
```
python ~/geoscope-gateway/review_trial.py ~/bag_sessions/YYYYMMDD_HHMMSS T003 --save
```
Open the generated `T003_preview.png`. Use `--demean` to remove the DC baseline visually. For a desktop window omit `--save`.
