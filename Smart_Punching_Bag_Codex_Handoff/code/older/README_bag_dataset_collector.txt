SMART PUNCHING BAG — GUIDED DATASET COLLECTOR
==============================================

Copy bag_dataset_collector.py to ~/geoscope-gateway/ on the Raspberry Pi.
The program works with the current MQTT topics:
  geoscope/node1/geophone-1
  geoscope/node1/geophone-2
  geoscope/node1/geophone-3
  geoscope/imu/bag-1

REQUIREMENTS
  cd ~/geoscope-gateway
  source .venv/bin/activate
  pip install paho-mqtt
  Keep timesync_server.py running in a separate terminal.

TEST THE PROTOCOL WITHOUT CONNECTING HARDWARE
  python bag_dataset_collector.py --dry-run

START WITH A SEPARATE 10-TRIAL PILOT
  python bag_dataset_collector.py --pilot

START THE FULL COLLECTION
  python bag_dataset_collector.py
  Files appear under ~/bag_training/dataset_YYYYMMDD_HHMMSS/

RESUME A PARTLY COMPLETED COLLECTION
  python bag_dataset_collector.py --resume ~/bag_training/dataset_YYYYMMDD_HHMMSS
  Optional: --block negative | single_steady | single_release | double

CONFIGURE AT THE TOP OF THE FILE
  ZONES = middle_top, middle_bottom, left_top, left_bottom, right_top, right_bottom
  Each is a physically marked and SAFE target on the bag; keep clear of electronics.
  INCLUDE_SAME_ZONE_DOUBLES = True (all 36 ordered pairs, including same-zone repeats)
  FIRST_CUE_SECONDS = 1.5, SECOND_CUE_SECONDS = 2.6
  ASK_PUNCH_TYPES = False (zone-based grouping only)

COUNTS — INCLUDING SAME-ZONE DOUBLES
  Single, bag held steady: 6 zones x 3 soft x 1 + 6 zones x 3 hard = 36 trials
  Single, bag initially still then free: same = 36 trials
  Doubles, all ordered pairs: 6x6 ordered pairs x 2 soft x 2 hard = 144 trials
  No-punch negatives: 80 trials
  TOTAL 296 trial clips, 360 impacts (since doubles have two impacts).
  Planned train/test split: 212 training trials, 84 test trials (~72/28).
  Trial split is preassigned. Two punches in a pair are NEVER split into different sets.

NO-PUNCH CLIPS (80 TOTAL)
  Stationary, no contact: 10
  Forward/back gentle swing: 15
  Forward/back strong swing: 15
  Side-to-side gentle swing: 10
  Side-to-side strong swing: 10
  Twist: 10
  Swing decelerating / naturally reversing: 10

PROTOCOL
  1) Mark six zones on a safe striking surface, including two heights and sides.
  2) At each prompt, position the bag as instructed. Press Enter to start countdown.
  3) Singles: punch on PUNCH 1 NOW. Held: bag stays restrained. Free: bag swings.
  4) Doubles: first punch starts from a still bag. The second cue follows 1.1 s later.
     The pair's soft/hard strength applies to BOTH punches.
     Same-zone pairs are included (e.g., middle_top -> middle_top).
     Jab-jab and jab-cross to middle_top are the SAME zone combination; technique is not distinguished.
  5) Negative: start the bag swinging BEFORE recording; do not touch it DURING capture.
  6) After 6.5 s recording and 2.4 s for delayed MQTT batches, review warnings.
  7) Enter to accept; r to retry; q to quit. Only strike zones and strength are labeled.

WHAT IS SAVED
  trial_plan.csv/json     All scheduled conditions and preassigned train/test groups.
  trials.csv              Every accepted/rejected attempt, zone labels and sensor QC.
  events.csv              Expected punch cues, target zone and strength per strike.
                          Punch-type columns are "unknown" by design; they are NOT model targets.
  trial_data/T0001_a1/   g1.csv, g2.csv, g3.csv, imu.csv with raw ADC and IMU samples,
                          Pi monotonic timestamps, trial-relative timestamps, sync modes.
  raw_packets.jsonl       Every received raw MQTT message, even between trials.
  protocol.json           Sample rates, configuration, timing, sensor geometry, warnings.
  timesync_snapshot.csv   Time-sync log copied on session exit.
  session_notes.txt       Record your mounting, gain settings and session conditions.

DATA QUALITY
  Warnings are printed if a sensor has <80% expected samples, uses receive-time
  timestamp fallback often, or has ADC near-rail clipping. Repeat affected trials.
  Strong punches may saturate a GeoMCU analog gain setting; pilot FIRST.
  Clip-to-clip time alignment is experimental; maintain time-sync server throughout.

GROUND TRUTH / RESEARCH INTEGRITY
  Terminal cues are NOT verified times when fists actually touch the bag.
  For evaluation, record independent video and annotate impact times, or manually
  review true impact onsets. Do not train/test on cue times as exact contact labels.
  The script does not train a model, filter geophone data, or invent any readings.
  Holding the same bag with same person/mounting in a single session produces a
  SAME-SESSION estimate of model accuracy. For a stronger test, record additional
  entirely held-out sessions/days/people and never tune on their test clips.
