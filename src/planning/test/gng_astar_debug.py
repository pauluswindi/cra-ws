#!/usr/bin/env python3
"""Show focused GNG/A* and human-avoidance diagnostics from CRA launch output."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import re
import sys
from threading import Lock, Thread
from zoneinfo import ZoneInfo


STAMP = re.compile(r'\[(\d{9,}\.\d+)\]')
FIELD = re.compile(r'(\w+)=(\[[^\]]*\]|[^,]+)')
ASTAR = ('Start candidates:', 'Nearest start node:', 'First search expanded:',
         'Local search expanded:', 'Candidate paths tested:', 'PATH_FOUND:', 'NO_PATH:')
VIDEO_STATUSES = {
    'ASTAR_REPLANNING', 'DIJKSTRA_REPLANNING', 'DIJKSTRA_FALLBACK',
    'GOAL_UNREACHABLE', 'NO_PATH', 'PATH_READY', 'RRT_PATH_READY', 'RRT_FAILED',
    'HUMAN_RETREAT_BLOCKED', 'HUMAN_RETREAT_UNSAFE', 'MOTION_ERROR', 'COMPLETED',
}
VIDEO_RRT_EVENTS = {
    'SEARCH_SUBMITTED', 'SESSION_REPAIR_SUBMITTED', 'FALLBACK_REJECTED',
    'FALLBACK_VALIDATED', 'CANDIDATE_REVALIDATION_REQUIRED',
}


def fields(row, *keys):
    return ' '.join(f'{key}={format_value(row[key])}' for key in keys
                    if row.get(key) not in (None, 'None'))


def format_value(value):
    return f'{value:.4f}' if isinstance(value, float) else str(value)


def rrt_text(row):
    detail = row.get('validation_detail') or {}
    evidence = fields(detail, 'reason', 'check', 'point_index', 'edge_index', 'robot_geom')
    event = fields(row, 'event', 'trigger', 'attempt', 'disposition', 'reason', 'points', 'detail')
    return f'{event} | validasi {evidence}' if evidence else event


def profile_text(row, verbose=False, video=False):
    search = row.get('astar_search') or {}
    goal = row.get('goal_selection') or {}
    cycle = () if video else ('cycle',)
    parts = [fields(row, *cycle, 'status', 'action', 'planner_source',
                    'path_validation', 'retreat_reason', 'rrt_trigger')]
    if row.get('rrt_result') not in (None, 'NONE', 'NOT_TRIED'):
        parts.append(fields(row, 'rrt_result'))
    validation = row.get('rrt_handoff_validation') or {}
    if validation.get('reason') == 'INVALID_WORKER_PATH':
        parts.append(fields(validation, 'detail'))
    if verbose:
        parts.append(fields(row, 'human_status', 'human_reason', 'capture_age_start_ms'))
    goal_failed = search.get('search_failure') == 'GOAL_UNREACHABLE'
    if goal and (verbose or (goal_failed and (not video or row.get('status') in (
        'GOAL_UNREACHABLE', 'ASTAR_REPLANNING', 'DIJKSTRA_REPLANNING', 'DIJKSTRA_FALLBACK',
    )))):
        parts.append('goal ' + fields(goal, 'source', 'reason', 'window_candidates',
                                      'checked', 'rejected'))
    if search and (verbose or row.get('status') in (
        'PATH_READY', 'DIJKSTRA_FALLBACK', 'RRT_SEARCHING', 'RRT_FAILED',
        'ASTAR_REPLANNING', 'DIJKSTRA_REPLANNING',
    )):
        counters = () if video else ('work_ms', 'slices')
        parts.append('Search ' + fields(search, 'algorithm', 'reason', 'search_failure',
                                        'elapsed_ms', *counters))
    return ' | '.join(filter(None, parts))


def failure_text(row, video=False):
    check = row.get('failure') or {}
    detail = check.get('failure') or {}
    state = detail.get('state') or detail
    human = state.get('human') or {}
    current = row.get('current_state_report') or {}
    parts = [
        '' if video else fields(row, 'id', 'cycle', 'stage', 'path_source', 'motion'),
        fields(check, 'check', 'point_index', 'edge_index'),
        fields(state, 'reason') or fields(check, 'reason') or fields(detail, 'reason'),
    ]
    for label, evidence, keys in (
        ('pose sekarang', current, ('status', 'robot_geom', 'clearance')),
        ('sampel jalur', human, ('robot_geom', 'segment_id', 'clearance', 'safety_margin')),
        ('kontak', state.get('contact') or {}, ('geom1', 'geom2', 'distance', 'safety_margin')),
    ):
        summary = fields(evidence, *keys)
        if summary:
            parts.append(f'{label} {summary}')
    return ' | '.join(filter(None, parts))


def summarize(lines, zone, verbose=False, video=False):
    last_stamp = '--:--:--.---'
    last_snapshot = None
    last_plan = None
    shown_in_video = set()
    pose = ''
    for line in lines:
        if line.startswith(('# CRA latest log started', '# CRA case recording started')):
            last_stamp = '--:--:--.---'
            last_snapshot = None
            last_plan = None
            shown_in_video.clear()
            pose = ''
            yield line.strip()
            continue
        stamp = STAMP.search(line)
        if stamp:
            instant = datetime.fromtimestamp(float(stamp[1]), zone)
            last_stamp = instant.strftime('%H:%M:%S.%f')[:-3]
        for marker, label, formatter in (
            ('Planning profile: ', 'PLAN', lambda row: profile_text(row, verbose, video)),
            ('Path validation failure: ', 'PATH BLOCK', lambda row: failure_text(row, video)),
            ('RRT fallback: ', 'RRT', rrt_text),
        ):
            if marker in line:
                try:
                    row = json.loads(line.partition(marker)[2])
                    if video and label == 'PLAN':
                        status, action = row.get('status'), row.get('action')
                        if status not in VIDEO_STATUSES and action not in ('STOP', 'EXECUTE'):
                            break
                        search = row.get('astar_search') or {}
                        key = (status, row.get('planner_source'), row.get('retreat_reason'),
                               search.get('reason'), row.get('rrt_trigger'), row.get('rrt_result'))
                        if action not in ('STOP', 'EXECUTE'):
                            if key in shown_in_video:
                                break
                            shown_in_video.add(key)
                    if video and label == 'RRT' and row.get('event') not in VIDEO_RRT_EVENTS:
                        break
                    if label == 'PLAN' and not verbose:
                        key = fields(row, 'status', 'planner_source', 'path_validation',
                                     'retreat_reason', 'rrt_trigger', 'rrt_result')
                        if key == last_plan and row.get('action') in (None, 'NONE'):
                            break
                        last_plan = key
                    message = formatter(row)
                    if video and label == 'PLAN' and row.get('status') == 'HUMAN_TOO_CLOSE' and pose:
                        message += f' | pose {pose}'
                except json.JSONDecodeError:
                    message = 'baris JSON terpotong'
                yield f'{last_stamp} {label:<10} {message}'
                break
        else:
            if video and 'Human collision: ' in line:
                values = dict(FIELD.findall(line.partition('Human collision: ')[2].strip()))
                pose = fields(values, 'clearance', 'safety_margin', 'robot_geom')
            elif video and 'Execution failure: ' not in line:
                continue
            elif 'Planning snapshot: ' in line:
                values = dict(FIELD.findall(line.partition('Planning snapshot: ')[2].strip()))
                summary = fields(values, 'status', 'motion', 'planner_mode', 'failure_reason',
                                 'feedback_ready', 'obstacles_ready', 'plan_failure', 'target')
                if summary != last_snapshot:
                    yield f'{last_stamp} MOTION     {summary}'
                    last_snapshot = summary
            elif 'Human collision: ' in line:
                values = dict(FIELD.findall(line.partition('Human collision: ')[2].strip()))
                summary = fields(values, 'status', 'reason', 'clearance', 'safety_margin',
                                 'robot_geom', 'segment_id', 'retreat_reason')
                yield f'{last_stamp} POSE       {summary}'
            elif 'Human Vision: ' in line:
                yield f"{last_stamp} VISION     {line.partition('Human Vision: ')[2].strip()}"
            elif 'Execution failure: ' in line:
                yield f"{last_stamp} MOTION     {line.partition('Execution failure: ')[2].strip()}"
            elif '[A*] ' in line or '[Dijkstra] ' in line:
                label = 'Dijkstra' if '[Dijkstra] ' in line else 'A*'
                message = line.partition(f'[{label}] ')[2].strip()
                if message.startswith(ASTAR if verbose else ('PATH_FOUND:', 'NO_PATH:')):
                    yield f'~{last_stamp} {label:<10} {message}'
            elif 'PlanningNode initialized;' in line or (
                '[ERROR]' in line and '[planning_node]' in line
            ):
                yield f'{last_stamp} PLANNING   {line.strip()}'


class CaseRecording:
    """Gate the raw launch stream independently of the filtered display."""

    def __init__(self, directory, zone):
        self.directory = directory
        self.zone = zone
        self.lock = Lock()
        self.output = None

    def keyboard(self, terminal):
        for line in terminal:
            key = line.strip()
            with self.lock:
                if key == '1' and self.output is None:
                    now = datetime.now(self.zone)
                    path = self.directory / f'case_{now:%Y%m%d_%H%M%S_%f}.log'
                    try:
                        self.output = path.open('x', encoding='utf-8')
                    except OSError as error:
                        print(f'REKAM · gagal membuka file: {error}', flush=True)
                        continue
                    self.output.write(f'# CRA case recording started {now.isoformat()}\n')
                    self.output.flush()
                    print(f'REKAM MULAI · {path}', flush=True)
                elif key == '2':
                    if not self.stop():
                        print('REKAM · belum aktif. Ketik 1 lalu Enter.', flush=True)

    def stop(self):
        """Finish the current recording while holding the lock."""
        if self.output is None:
            return False
        self.output.write(f'# Recording ended {datetime.now(self.zone).isoformat()}\n')
        self.output.close()
        print(f'REKAM SELESAI · {self.output.name}', flush=True)
        self.output = None
        return True

    def record(self, lines, active_only=False):
        case = None
        for line in lines:
            with self.lock:
                active = self.output is not None
                if active:
                    self.output.write(line)
                    self.output.flush()
                    name = self.output.name
            if active_only and active and name != case:
                case = name
                yield '# CRA case recording started\n'
            if active or not active_only:
                yield line


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', nargs='?', type=argparse.FileType('r'), default=sys.stdin)
    parser.add_argument('--timezone', default='Asia/Jakarta')
    parser.add_argument('--verbose', action='store_true', help='Show full profiles and graph counters')
    parser.add_argument('--scenario', choices=('rrt', 'retreat'), default='rrt',
                        help='Choose the test instructions displayed at startup')
    parser.add_argument('--record-dir', type=Path,
                        help='Use 1 + Enter to record raw logs and 2 + Enter to save')
    parser.add_argument('--live-output', action='store_true',
                        help='Also show the live summary during keyboard recording')
    parser.add_argument('--quiet', action='store_true',
                        help='Hide terminal events during keyboard recording')
    parser.add_argument('--video', action='store_true',
                        help='Show only key events when viewing an existing log')
    args = parser.parse_args()
    zone = ZoneInfo(args.timezone)
    print(f'CRA Planning · {args.timezone} · ~ memakai timestamp log terakhir', flush=True)
    if args.scenario == 'rrt':
        print('UJI RRT · MuJoCo, pose awal dan goal aman. Halangi segmen langsung dan tahan posisi obstacle.\n'
              'BUKTI · SEARCH_SUBMITTED → RRT_PATH_READY → EXECUTE dengan RRT_CONNECT.\n'
              'Jika HUMAN_TOO_CLOSE muncul, catat sebagai uji pemulihan jarak.', flush=True)
    else:
        print('UJI RETREAT · MuJoCo, amati clearance saat pose sekarang masuk margin.\n'
              'BUKTI · HUMAN_TOO_CLOSE → STOP → HUMAN_RETREAT_SENT atau HUMAN_RETREAT_BLOCKED.', flush=True)
    if args.record_dir is None:
        for row in summarize(args.log, zone, args.verbose, video=args.video):
            print(row, flush=True)
        return
    try:
        terminal = open('/dev/tty', encoding='utf-8')
        args.record_dir.mkdir(parents=True, exist_ok=True)
    except OSError as error:
        parser.error(f'keyboard recording needs an interactive terminal and writable directory: {error}')
    recording = CaseRecording(args.record_dir, zone)
    print('REKAM · 1 + Enter mulai, 2 + Enter simpan. Ulangi untuk kasus berikutnya.', flush=True)
    if args.quiet:
        print('MODE TENANG · log robot disimpan ke file selama perekaman.', flush=True)
    elif not args.live_output:
        print('MODE VIDEO · hanya kejadian penting tampil setelah REKAM MULAI.', flush=True)
    Thread(target=recording.keyboard, args=(terminal,), daemon=True).start()
    try:
        lines = recording.record(args.log, active_only=not args.live_output and not args.quiet)
        if not args.quiet:
            for row in summarize(lines, zone, args.verbose, video=not args.live_output):
                print(row, flush=True)
        else:
            for _ in lines:
                pass
    except KeyboardInterrupt:
        pass
    finally:
        with recording.lock:
            recording.stop()


if __name__ == '__main__':
    main()
