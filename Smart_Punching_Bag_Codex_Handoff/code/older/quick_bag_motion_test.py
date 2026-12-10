#!/usr/bin/env python3
"""Three-condition geophone/IMU pilot for a real presentation results slide.

Run ON Raspberry Pi with Mosquitto, GeoMCU G3 and ESP32 bag IMU online:
    cd ~/geoscope-gateway
    source .venv/bin/activate
    python quick_bag_motion_test.py

The code collects and saves ACTUAL incoming MQTT samples, not generated data.
Three conditions are tested in this order, repeated N_REPEATS times:
    1) SWING ONLY: Push/release bag without impact.
    2) TAP FROM REST: Keep bag steady, tap once at TAP NOW.
    3) TAP WHILE SWINGING: Push bag at RECORDING START, tap at TAP NOW.

Data plotted on a common Raspberry Pi monotonic timebase using the current
UDP time-sync CSV. If the synchronization is unavailable or invalid, a labeled
receive-time fallback is used, with less reliable inter-device alignment.

Outputs in ~/bag_training/motion_test_YYYYMMDD_HHMMSS:
  - presentation_results.png / .svg (3 columns x 2 rows)
  - comparison_metrics.png / .svg
  - metrics.csv (measured per-trial statistics)
  - g3_<condition>_rep<N>.csv and imu_<condition>_rep<N>.csv
  - raw_packets.jsonl, protocol.json, sync_snapshot.csv

Requirements: pip install paho-mqtt numpy matplotlib
"""

import csv
import io
import json
import queue
import shutil
import threading
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

import matplotlib
matplotlib.use('Agg')  # works over SSH; no graphical desktop necessary
import matplotlib.pyplot as plt
import numpy as np
import paho.mqtt.client as mqtt

# ---------------- SETTINGS ----------------
BROKER = '127.0.0.1'
PORT = 1883
G3_TOPIC = 'geoscope/node1/geophone-3'
IMU_TOPIC = 'geoscope/imu/bag-1'
G3_NAME = 'geophone-3'
IMU_NAME = 'bag-imu-1'
G3_HZ = 500.0
IMU_HZ = 100.0
N_REPEATS = 2  # one repeat works too; two helps check repeatability
RECORD_SECONDS = 6.0
TAP_CUE_SECONDS = 2.0
COUNTDOWN_SECONDS = 3
DRAIN_SECONDS = 2.3  # allow GeoMCU's ~1-s MQTT batches to finish arriving
SYNC_CSV = Path.home() / 'geomcu-timesync.csv'
OUTPUT_ROOT = Path.home() / 'bag_training'
MAX_RTT_US = 10000
MAX_SYNC_AGE_SECONDS = 40.0
# ------------------------------------------

CONDITIONS = [
    ('swing_only', 'Swing only (no tap)',
     'Push the bag at RECORDING START. Release it; do NOT tap or touch it again.'),
    ('tap_still', 'Tap from rest',
     'Keep bag held steady; TAP ONCE when you see TAP NOW, around 2 seconds.'),
    ('tap_swinging', 'Tap while swinging',
     'Push/release bag at RECORDING START; TAP ONCE at TAP NOW, while swinging.'),
]


def get_clock_offsets(csv_path):
    """Recent lower-RTT Pi-minus-MCU offsets, in microseconds, per device."""
    result = {}
    if not csv_path.is_file():
        return result
    now_us = time.monotonic_ns() / 1000
    try:
        with csv_path.open('rb') as f:
            f.seek(0, 2)
            end = f.tell()
            f.seek(max(0, end - 120_000))
            if end > 120_000:
                f.readline()
            tail = f.read().decode('utf-8', 'replace')
        entries = defaultdict(list)
        for row in csv.reader(io.StringIO(tail)):
            if len(row) != 9 or row[0] not in (G3_NAME, IMU_NAME):
                continue
            try:
                pi_us = float(row[2])
                rtt = float(row[4])
                t1, t2, t3, t4 = [float(v) for v in row[5:9]]
            except ValueError:
                continue
            if not (0 <= now_us - pi_us <= MAX_SYNC_AGE_SECONDS * 1e6):
                continue
            if not (0 < rtt <= MAX_RTT_US):
                continue
            offset = ((t2 - t1) + (t3 - t4)) / 2
            if np.isfinite(offset):
                entries[row[0]].append((pi_us, offset, rtt, t1))
        for sensor, samples in entries.items():
            latest = max(p[0] for p in samples)
            # Reject entries before an MCU reset, based on its monotonic timestamp.
            latest_local = max(samples, key=lambda p: p[0])[3]
            recent = [r for r in samples if latest - r[0] <= 25e6
                      and r[3] <= latest_local + 15e6]
            recent.sort(key=lambda r: r[2])
            best = recent[:max(1, min(12, len(recent)))]
            result[sensor] = float(np.median([r[1] for r in best]))
    except (OSError, ValueError):
        pass
    return result


def extract_samples(topic, rx, payload, offsets):
    """Return (kind, np.ndarray with columns t_pi_seconds, sensor values, sync mode)."""
    if topic == G3_TOPIC:
        try:
            v = np.asarray(payload['data'], dtype=float)
            local_end = float(payload['sendTime'])
            if v.ndim != 1 or len(v) == 0 or not np.isfinite(v).all():
                return None
        except (KeyError, TypeError, ValueError):
            return None
        local = local_end - np.arange(len(v) - 1, -1, -1) * 1e6 / G3_HZ
        offset = offsets.get(G3_NAME)
        mapped = (local + offset) / 1e6 if offset is not None else None
        valid = (mapped is not None and rx - 4.0 <= mapped[-1] <= rx + 0.25)
        t = mapped if valid else rx - np.arange(len(v)-1, -1, -1) / G3_HZ
        return 'g3', np.column_stack((t, v)), 'SYNC' if valid else 'RX FALLBACK'
    if topic == IMU_TOPIC:
        try:
            v = np.asarray(payload['samples'], dtype=float)
            if v.ndim != 2 or v.shape[1] < 7 or len(v) < 1 or not np.isfinite(v).all():
                return None
        except (KeyError, TypeError, ValueError):
            return None
        local = v[:, 0]
        offset = offsets.get(IMU_NAME)
        mapped = (local + offset) / 1e6 if offset is not None else None
        valid = (mapped is not None and rx - 3.0 <= mapped[-1] <= rx + 0.25)
        t = mapped if valid else rx + (local - local[-1]) / 1e6
        # t, ax,ay,az, gx,gy,gz, mx,my,mz if available
        return 'imu', np.column_stack((t, v[:, 1:])), 'SYNC' if valid else 'RX FALLBACK'
    return None


def save_csv(path, arr, headers):
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(headers)
        for row in arr:
            w.writerow([f'{float(x):.8f}' for x in row])


def save_trial(run, key, rep, packets, t0, t1):
    offsets = get_clock_offsets(SYNC_CSV)
    pieces = defaultdict(list)
    modes = defaultdict(list)
    for topic, rx, payload in packets:
        parsed = extract_samples(topic, rx, payload, offsets)
        if parsed is None:
            continue
        kind, array, mode = parsed
        inside = (array[:, 0] >= t0) & (array[:, 0] < t1)
        if np.any(inside):
            pieces[kind].append(array[inside])
            modes[kind].append(mode)
    out = {'key': key, 'rep': rep, 'start_pi_s': t0, 'end_pi_s': t1}
    for kind in ('g3', 'imu'):
        if not pieces[kind]:
            out[kind] = np.empty((0, 2 if kind == 'g3' else 7))
            out[kind + '_mode'] = 'MISSING'
            continue
        data = np.concatenate(pieces[kind], axis=0)
        data = data[np.argsort(data[:, 0])]
        # Identical time stamps, when packets were duplicated, must not double count.
        _, unique_ix = np.unique(np.round(data[:, 0] * 1e6).astype('int64'), return_index=True)
        data = data[np.sort(unique_ix)]
        data[:, 0] -= t0
        out[kind] = data
        out[kind + '_mode'] = 'SYNC' if set(modes[kind]) == {'SYNC'} else 'RX FALLBACK'
        if kind == 'g3':
            save_csv(run / f'g3_{key}_rep{rep}.csv', data, ['seconds_since_trial_start','adc_raw'])
        else:
            fields = ['seconds_since_trial_start','ax_m_s2','ay_m_s2','az_m_s2',
                      'gx_rad_s','gy_rad_s','gz_rad_s']
            fields += [f'mag_{axis}_uT' for axis in 'xyz'] if data.shape[1] >= 10 else []
            save_csv(run / f'imu_{key}_rep{rep}.csv', data, fields)
    g3 = out['g3']
    imu = out['imu']
    summary = {'condition': key, 'repeat': rep,
               'g3_samples': len(g3), 'imu_samples': len(imu),
               'g3_sync': out['g3_mode'], 'imu_sync': out['imu_mode']}
    if len(g3):
        raw = g3[:, 1]
        # Only subtract a constant for computing RMS; no low-pass or high-pass filtering.
        baseline = float(np.median(raw))
        y = raw - baseline
        summary.update(g3_rms_adc=float(np.sqrt(np.mean(y*y))),
                       g3_peak_abs_adc=float(np.max(np.abs(y))),
                       g3_adc_near_rail_pct=float(np.mean((raw < 10) | (raw > 4085)) * 100),
                       g3_median_adc=baseline)
    if len(imu):
        gyro = np.linalg.norm(imu[:, 4:7], axis=1)
        accel = np.linalg.norm(imu[:, 1:4], axis=1)
        summary.update(imu_gyro_rms_rad_s=float(np.sqrt(np.mean(gyro*gyro))),
                       imu_gyro_peak_rad_s=float(np.max(gyro)),
                       imu_accel_peak_m_s2=float(np.max(accel)))
    return out, summary


def plot_results(run, records, summaries):
    reps = sorted({v['rep'] for v in records})
    if not reps:
        return
    rep = reps[0]
    by_key = {v['key']: v for v in records if v['rep'] == rep}
    color_geo = '#1778AC'
    color_imu = '#8860AB'
    fig, ax = plt.subplots(2, 3, figsize=(15.5, 8.4), sharex=True,
                           gridspec_kw={'height_ratios':[1.3,1]})
    fig.patch.set_facecolor('white')
    ymax = 50.0
    gmax = 0.2
    for obj in by_key.values():
        if len(obj['g3']):
            y = obj['g3'][:,1] - np.median(obj['g3'][:,1])
            ymax = max(ymax, float(np.max(np.abs(y))) * 1.08)
        if len(obj['imu']):
            gmax = max(gmax, float(np.max(np.linalg.norm(obj['imu'][:,4:7], axis=1))) * 1.1)
    for c, (key, label, _) in enumerate(CONDITIONS):
        top, bot = ax[0,c], ax[1,c]
        obj = by_key.get(key)
        top.set_title(f'{chr(65+c)}  {label}', fontsize=15, fontweight='bold', loc='left', pad=13)
        if obj is not None and len(obj['g3']):
            g3 = obj['g3']
            top.plot(g3[:,0], g3[:,1]-np.median(g3[:,1]), color=color_geo, lw=0.9)
        else:
            top.text(.5,.5,'No G3 data', ha='center',va='center',transform=top.transAxes)
        if obj is not None and len(obj['imu']):
            imu = obj['imu']
            gyro = np.linalg.norm(imu[:,4:7],axis=1)
            bot.plot(imu[:,0],gyro,color=color_imu,lw=1.5)
        else:
            bot.text(.5,.5,'No IMU data',ha='center',va='center',transform=bot.transAxes)
        top.set_ylim(-ymax,ymax)
        bot.set_ylim(0,gmax)
        top.set_xlim(0,RECORD_SECONDS)
        if key != 'swing_only':
            for a in (top,bot):
                a.axvline(TAP_CUE_SECONDS,color='#a86036',ls='--',lw=1.0,alpha=.7)
            top.text(TAP_CUE_SECONDS+.07, .89*ymax, 'Tap cue (~2 s)',
                     fontsize=8.5,color='#a86036',va='top')
        for a in (top,bot):
            a.grid(color='#d5dce0',alpha=.5,lw=.7)
            a.spines[['top','right']].set_visible(False)
            a.tick_params(labelsize=10)
        bot.set_xlabel('Time since recording began (s)',fontsize=10)
        if obj is not None and (obj.get('g3_mode')!='SYNC' or obj.get('imu_mode')!='SYNC'):
            bot.text(.98,.95,'Receive-time fallback',ha='right',va='top',
                     color='#9A6218',fontsize=9,transform=bot.transAxes)
    ax[0,0].set_ylabel('G3 signal (ADC counts)\nconstant baseline removed',fontsize=11)
    ax[1,0].set_ylabel('IMU angular speed\n(rad/s)',fontsize=11)
    fig.suptitle('Geophone vibration and IMU motion under three controlled conditions',
                 fontweight='bold',fontsize=19,y=.99)
    fig.text(.5,.025,'Measured sensor data  •  500 Hz geophone / 100 Hz IMU  •  ' +
             f'Example: repeat {rep}  •  Swing-only condition contains no intentional tap',
             ha='center',fontsize=10,color='#404b52')
    fig.tight_layout(rect=(0,.055,1,.94),h_pad=2.7,w_pad=2.5)
    for ext in ('png','svg'):
        fig.savefig(run/f'presentation_results.{ext}',dpi=220,bbox_inches='tight',facecolor='white')
    plt.close(fig)

    # Summary bar chart: actual measured RMS across repeats, not fitted predictions.
    labels = [c[1] for c in CONDITIONS]
    fig, axes = plt.subplots(1,2,figsize=(12,4.2))
    cols = ['#4F8BAB','#AF8050','#638E7A']
    for j,(field,ylab) in enumerate([('g3_rms_adc','Geophone-3 RMS (ADC counts)'),
                                     ('imu_gyro_rms_rad_s','IMU angular speed RMS (rad/s)')]):
        vals = [[r[field] for r in summaries if r['condition']==cond[0] and field in r]
                for cond in CONDITIONS]
        x = np.arange(3)
        avg = [np.mean(v) if v else np.nan for v in vals]
        axes[j].bar(x,avg,color=cols,width=.6,alpha=.9)
        for ix, samples in enumerate(vals):
            if samples:
                delta = np.linspace(-.1,.1,len(samples))
                axes[j].plot(ix+delta,samples,'ko',markersize=5,zorder=3)
        axes[j].set_xticks(x,[s.replace(' ','\n') for s in labels],fontsize=10)
        axes[j].set_ylabel(ylab)
        axes[j].grid(axis='y',alpha=.2)
        axes[j].set_axisbelow(True)
        axes[j].spines[['top','right']].set_visible(False)
    fig.suptitle('Measured responses by test condition',fontsize=16,fontweight='bold')
    fig.text(.5,.01,'Bars show means across repeats; black dots are individual measured trials.',
             ha='center',fontsize=10,color='#53616b')
    fig.tight_layout(rect=(0,.07,1,.92))
    for ext in ('png','svg'):
        fig.savefig(run/f'comparison_metrics.{ext}',dpi=220,bbox_inches='tight',facecolor='white')
    plt.close(fig)


def main():
    run = OUTPUT_ROOT/('motion_test_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    run.mkdir(parents=True,exist_ok=True)
    (run/'protocol.json').write_text(json.dumps({
        'conditions': [dict(key=k,label=l,instruction=ins) for k,l,ins in CONDITIONS],
        'n_repeats': N_REPEATS, 'duration_s': RECORD_SECONDS,
        'sampling_hz': {'geophone3':G3_HZ,'imu':IMU_HZ},
        'note':'Ground-truth condition labels are manually instructed; sensor waveforms are real.',
    },indent=2))
    print('\nOUTPUT:',run,flush=True)
    print('Make sure timesync_server.py is running (for trustworthy cross-device alignment).',flush=True)
    inbox = queue.Queue(maxsize=4000)
    msg_drops = 0
    last_rx = {G3_TOPIC:0.0,IMU_TOPIC:0.0}
    client = mqtt.Client(client_id='bag-motion-slides-'+str(time.time_ns()%10000000))

    def on_connect(c, userdata, flags, reason_code, *args):
        if reason_code == 0:
            c.subscribe([(G3_TOPIC,0),(IMU_TOPIC,0)])
            print('MQTT connected; G3 and IMU subscribed.',flush=True)
        else:
            print('MQTT error:',reason_code,flush=True)

    def on_message(c, userdata, msg):
        nonlocal msg_drops
        rx = time.monotonic()
        try:
            p = json.loads(msg.payload)
            if isinstance(p,dict):
                inbox.put_nowait((msg.topic,rx,p))
        except (ValueError,TypeError,queue.Full):
            msg_drops += 1

    client.on_connect = on_connect
    client.on_message = on_message
    try:
        client.connect(BROKER,PORT,keepalive=60)
    except OSError as e:
        print('ERROR connecting to MQTT:',e,flush=True)
        return
    client.loop_start()
    records = []
    summaries = []
    archive = (run/'raw_packets.jsonl').open('w')

    def drain(active=None):
        while True:
            try:
                topic,rx,payload = inbox.get_nowait()
            except queue.Empty:
                break
            last_rx[topic]=rx
            archive.write(json.dumps({'topic':topic,'rx_pi_s':rx,'payload':payload})+'\n')
            if active is not None:
                active.append((topic,rx,payload))
        archive.flush()

    try:
        print('Waiting for both devices to publish data...',flush=True)
        wait_end = time.monotonic()+22
        while time.monotonic()<wait_end:
            drain()
            if all(time.monotonic()-last_rx[t] < 2.5 for t in (G3_TOPIC,IMU_TOPIC)):
                break
            time.sleep(.1)
        if not all(time.monotonic()-last_rx[t] < 3 for t in (G3_TOPIC,IMU_TOPIC)):
            print('ERROR: no recent packets from both sensors. Verify broker/topic/network.',flush=True)
            print('G3 seen:',last_rx[G3_TOPIC]>0,'IMU seen:',last_rx[IMU_TOPIC]>0,flush=True)
            return
        offsets = get_clock_offsets(SYNC_CSV)
        print('Timestamp models:', ' | '.join(f'{k}: '+('SYNC' if k in offsets else 'RX FALLBACK')
                                              for k in (G3_NAME,IMU_NAME)),flush=True)
        for rep in range(1,N_REPEATS+1):
            for key,label,instruction in CONDITIONS:
                print('\n'+'='*65,flush=True)
                print(f'REPEAT {rep}/{N_REPEATS} — {label.upper()}',flush=True)
                print(instruction,flush=True)
                print('Press Enter when you are ready to prepare for this recording.',flush=True)
                input('>>> ')
                for s in range(COUNTDOWN_SECONDS,0,-1):
                    print(f'Starting in {s}...',flush=True)
                    end=time.monotonic()+1
                    while time.monotonic()<end:
                        drain()
                        time.sleep(.04)
                drain()
                print('RECORDING START — '+label.upper(),flush=True)
                t0=time.monotonic()
                t1=t0+RECORD_SECONDS
                messages=[]
                showed_cue=False
                last_print=-1
                while time.monotonic()<t1:
                    drain(messages)
                    elapsed=time.monotonic()-t0
                    if key!='swing_only' and not showed_cue and elapsed>=TAP_CUE_SECONDS:
                        print('>>> TAP NOW! <<<',flush=True)
                        showed_cue=True
                    tick=int(elapsed)
                    if tick!=last_print and tick>0:
                        print(f'Recording {tick}/{RECORD_SECONDS:g}s',flush=True)
                        last_print=tick
                    time.sleep(.02)
                print('CAPTURE DONE — allow packets to arrive...',flush=True)
                until=time.monotonic()+DRAIN_SECONDS
                while time.monotonic()<until:
                    drain(messages)
                    time.sleep(.04)
                out, metrics=save_trial(run,key,rep,messages,t0,t1)
                records.append(out)
                summaries.append(metrics)
                with (run/'metrics.csv').open('w',newline='') as mf:
                    w=csv.DictWriter(mf,fieldnames=list(dict.fromkeys(k for s in summaries for k in s)))
                    w.writeheader()
                    w.writerows(summaries)
                plot_results(run,records,summaries)
                print('SAVED:',label,
                      '| G3 samples:',metrics['g3_samples'],
                      '| IMU samples:',metrics['imu_samples'],
                      '| timing:',metrics['g3_sync'],'/',metrics['imu_sync'],flush=True)
                if metrics['g3_samples']<2000 or metrics['imu_samples']<400:
                    print('WARNING: low sample count; check wireless connectivity and MQTT.',flush=True)
                if metrics.get('g3_adc_near_rail_pct',0)>0:
                    print('WARNING: ADC clipping near rails; reduce gain for quantitative trials.',flush=True)
        if SYNC_CSV.exists():
            shutil.copy2(SYNC_CSV,run/'sync_snapshot.csv')
        print('\nALL TESTS COMPLETE. REAL DATA ONLY.',flush=True)
        print('Presentation figure:',run/'presentation_results.png',flush=True)
        print('Metrics figure:',run/'comparison_metrics.png',flush=True)
        print('Per-trial CSVs and raw MQTT packets preserved.',flush=True)
    except KeyboardInterrupt:
        print('\nInterrupted; completed trial CSV and figures are preserved.',flush=True)
    except EOFError:
        print('\nInput not available. Use a terminal with keyboard input.',flush=True)
    finally:
        drain()
        archive.close()
        client.loop_stop()
        client.disconnect()


if __name__=='__main__':
    main()
