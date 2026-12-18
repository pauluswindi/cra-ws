#!/usr/bin/env python3
"""Summarize CRA camera and Vision events from a launch log or standard input."""

import argparse
from collections import Counter
from datetime import datetime
from pathlib import Path
import re
import sys
from zoneinfo import ZoneInfo


STAMP = re.compile(r'\[(\d{9,}\.\d+)\]')
VISION = re.compile(r'Human Vision: (\w+) \(([^)]+)\)')
FAULT = re.compile(
    r'capture.*(?:timeout|timed out|failed)|K4A initialization.*failure|'
    r'failed to start cameras|usb.*disconnect', re.IGNORECASE)
FIELDS = (
    ('depth_rx_age_ms', 'depth'),
    ('body_index_rx_age_ms', 'body index'),
    ('skeleton_rx_age_ms', 'skeleton'),
    ('zone_rx_age_ms', 'zona'),
    ('last_success_age_ms', 'hasil valid terakhir'),
    ('depth_body_sync_ms', 'selisih depth–body index'),
)


def summarize(lines, zone, output, heartbeat=False):
    counts = Counter()
    vision = None
    unknown_since = None
    motion = None
    last_stamp = None
    last_capture = None
    fps = []
    launch_exited = False
    skips = []

    def show(stamp, message):
        label = datetime.fromtimestamp(stamp, zone).strftime('%H:%M:%S.%f')[:-3]
        print(f'{label}  {message}', file=output, flush=True)

    for line in lines:
        if line.startswith('# CRA latest log started'):
            print(line.rstrip(), file=output, flush=True)
        if re.search(r'\[launch\].*exited code=', line):
            launch_exited = True
        timestamp = STAMP.search(line)
        if not timestamp:
            continue
        stamp = float(timestamp.group(1))
        last_stamp = max(last_stamp or stamp, stamp)
        snapshot = re.search(r'Planning snapshot: status=(\w+), motion=(\w+)', line)
        if snapshot:
            motion = snapshot.group(2)
        if 'Tracker admission profile:' in line:
            if reading := re.search(r'sdk_busy_skips=(\d+)', line):
                skips.append(int(reading[1]))
        if 'Capture profile:' in line:
            reading = re.search(r'capture_fps=([0-9.]+)', line)
            if reading:
                fps.append(float(reading[1]))
                if last_capture is None:
                    show(stamp, f'CAPTURE  Laporan pertama, {fps[-1]:.2f} FPS')
                elif stamp - last_capture > 12.:
                    show(stamp, f'CAPTURE  Jeda laporan {stamp - last_capture:.1f} dtk')
                elif heartbeat:
                    show(stamp, f'CAPTURE  {fps[-1]:.2f} FPS')
                last_capture = stamp
        elif 'Reconstruction invalid:' in line:
            fields = dict(re.findall(r'([\w_]+)=([^\s]+)', line))
            reason = fields.get('last_block', '?')
            counts[f'Reconstruction {reason}'] += 1
            ages = ', '.join(f'{label} {fields[key]} ms' for key, label in FIELDS if key in fields)
            show(stamp, f'RECONSTRUCTION  blok terakhir={reason} | {ages}'
                 f" | tubuh aktif={fields.get('active_bodies', '?')}")
        elif match := VISION.search(line):
            state, reason = match.groups()
            counts[f'Vision {state}/{reason}'] += 1
            recovery = ''
            if state == 'UNKNOWN' and vision != 'UNKNOWN':
                unknown_since = stamp
            elif state != 'UNKNOWN' and unknown_since is not None:
                recovery = f' | pulih setelah {max(0., stamp - unknown_since):.2f} dtk UNKNOWN'
                unknown_since = None
            vision = state
            capture = (f' | capture terakhir {fps[-1]:.2f} FPS'
                       f' ({max(0., stamp - last_capture):.1f} dtk lalu)' if fps else '')
            motion_label = f' | snapshot Motion terakhir={motion}' if motion else ''
            show(stamp, f'VISION  {state}/{reason}{recovery}{capture}{motion_label}')
        elif FAULT.search(line):
            counts['Driver/USB error'] += 1
            show(stamp, 'DRIVER  ' + line.strip().split(timestamp[0], 1)[1].strip())

    print('\nRingkasan rekaman', file=output)
    for label, total in counts.items():
        print(f'  {total:>3}  {label}', file=output)
    if fps:
        print(f'  Capture FPS {min(fps):.2f}–{max(fps):.2f} ({len(fps)} laporan)', file=output)
        show(last_capture, 'CAPTURE  Laporan terakhir di rekaman')
    else:
        print('  Rekaman tidak memuat laporan Capture profile.', file=output)
    if skips:
        print(f'  Tracker busy skips per laporan: {min(skips)}–{max(skips)}', file=output)
    if unknown_since is not None and last_stamp is not None:
        print(f'  UNKNOWN belum pulih pada akhir rekaman '
              f'({max(0., last_stamp - unknown_since):.2f} dtk teramati).', file=output)
    if launch_exited:
        print('  Rekaman memuat proses launch yang keluar. Cek apakah waktu uji tercakup.',
              file=output)
    print('  Umur input -1 ms berarti belum tercatat. Blok terakhir dapat berasal '
          'dari percobaan rekonstruksi sebelumnya.', file=output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', nargs='?', type=Path, help='omit to read standard input')
    parser.add_argument('--timezone', default='Asia/Jakarta')
    parser.add_argument('--heartbeat', action='store_true',
                        help='show every capture report for live monitoring')
    args = parser.parse_args()
    zone = ZoneInfo(args.timezone)
    print(f'Waktu lokal: {args.timezone}', flush=True)
    try:
        if args.log:
            with args.log.open(encoding='utf-8', errors='replace') as lines:
                summarize(lines, zone, sys.stdout, args.heartbeat)
        else:
            summarize(sys.stdin, zone, sys.stdout, args.heartbeat)
    except KeyboardInterrupt:
        pass
    except OSError as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
