"""Introduce a simulated barrier ahead of a moving robot and verify the store run."""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from build_scenario import obstacle_xml
from check_obstacle import corners, polygon_gap, separated, ROBOT_BOX, PAD
from check_unified import verify

OBSTACLE = (0.15, -0.10)


def boxes(robot):
    x, y, yaw = robot
    rb = corners(x, y, yaw, (ROBOT_BOX[0] - PAD, ROBOT_BOX[1] + PAD,
                             ROBOT_BOX[2] - PAD, ROBOT_BOX[3] + PAD))
    ob = corners(*OBSTACLE, 0.0, (-.275 - PAD, .275 + PAD,
                                  -.30 - PAD, .30 + PAD))
    return rb, ob


def main(log_dir, operator, guest):
    log_dir = Path(log_dir)
    partition = (log_dir / 'gz-partition.txt').read_text().strip()
    env = os.environ.copy()
    env['GZ_PARTITION'] = partition
    env['GZ_IP'] = '127.0.0.1'
    injected = False
    spawn_time = None
    spawn_gap = None

    def introduce(state, elapsed):
        nonlocal injected, spawn_time, spawn_gap
        if injected or not state.get('task') or state['task']['phase'] != 'nav_staging':
            return
        robot = state.get('robot')
        if robot is None or robot[0] > -1.40 or abs(robot[2]) > .20:
            return
        rb, ob = boxes(robot)
        if not separated(rb, ob) or polygon_gap(rb, ob) < .20:
            raise RuntimeError('Unsafe dynamic barrier insertion pose; robot is too close.')
        spawn_gap = polygon_gap(rb, ob)
        xml = '<sdf version="1.10">' + obstacle_xml(*OBSTACLE).replace('test_barrier', 'introduced_barrier') + '</sdf>'
        request = 'sdf: ' + json.dumps(xml)
        result = subprocess.run([
            'gz', 'service', '-s', '/world/stacker_warehouse/create',
            '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', request],
            env=env, capture_output=True, text=True, timeout=10)
        if result.returncode or 'data: true' not in result.stdout.lower():
            raise RuntimeError(f'Gazebo rejected barrier creation: {result.stdout} {result.stderr}')
        injected = True
        spawn_time = elapsed
        (log_dir / 'insertion.json').write_text(json.dumps({
            'barrier_pose': OBSTACLE, 'robot_pose': robot,
            'wall_s': round(elapsed, 2), 'initial_buffered_gap_m': round(spawn_gap, 3),
            'service_reply': result.stdout.strip()}, indent=2) + '\n')
        print(f'Introduced barrier at t={elapsed:.1f}s with {spawn_gap:.3f}m initial buffered gap.', flush=True)

    trace = log_dir / 'unified-trace.csv'
    mission_error = None
    try:
        verify(operator, guest, trace, observer=introduce)
    except RuntimeError as error:
        mission_error = str(error)
    if not injected:
        raise RuntimeError(f'Barrier was never introduced: {mission_error}')
    if not trace.exists():
        raise RuntimeError(f'No telemetry trace: {mission_error}')

    samples = list(csv.DictReader(trace.open()))
    gaps = []
    for row in samples:
        if float(row['wall_s']) < spawn_time:
            continue
        rb, ob = boxes((float(row['robot_x']), float(row['robot_y']),
                        float(row['robot_yaw'])))
        if not separated(rb, ob):
            raise RuntimeError(f'Buffered footprint overlapped introduced barrier at t={row["wall_s"]}s')
        gaps.append(polygon_gap(rb, ob))
    if not gaps:
        raise RuntimeError('No robot poses recorded after barrier introduction.')
    print(f'PASS: {len(gaps)} post-insertion samples clear the buffered barrier; minimum gap {min(gaps):.3f}m.', flush=True)
    shelf_rows = [row for row in samples if row['phase'] in ('place_shelf', 'withdraw_shelf')]
    if not shelf_rows:
        raise RuntimeError('No shelf placement/withdrawal telemetry for wheel contact check.')
    front_gap = max(float(row['front_wheel_gap_max']) for row in shelf_rows)
    if front_gap > .03:
        raise RuntimeError(f'Front tire lifted during shelf placement: maximum bottom height {front_gap:.4f}m')
    print(f'PASS: front tire remained near floor during placement/withdrawal; maximum bottom height {front_gap:.4f}m.', flush=True)
    if mission_error:
        raise RuntimeError(f'Integrated mission did not complete: {mission_error}')


if __name__ == '__main__':
    args = sys.argv[1:]
    main(args[0] if args else '/tmp/stage10-introduced',
         args[1] if len(args) > 1 else 'http://127.0.0.1:8765',
         args[2] if len(args) > 2 else 'http://127.0.0.1:8766')
