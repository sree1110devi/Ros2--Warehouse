"""Store and retrieve one pallet in the same running warehouse simulation."""
import csv
import json
from pathlib import Path
import sys

from check_introduced import boxes, main as store_mission
from check_obstacle import polygon_gap, separated
from check_retrieve import request, require, verify as retrieve_mission


def main(log_dir, operator, guest):
    log_dir = Path(log_dir)
    store_mission(log_dir, operator, guest)
    stored = json.loads(request(f'{guest}/api/state')[1])
    require(stored['bays'] == {'A': 'Empty', 'R2': 'Occupied'},
            f'Store occupancy before retrieval is wrong: {stored["bays"]}')
    print('Store phase complete. Starting retrieval without restarting Gazebo.', flush=True)

    retrieve_mission(log_dir, operator, guest, allow_completed_previous=True)
    rows = list(csv.DictReader((log_dir / 'retrieve-trace.csv').open()))
    gaps = []
    for row in rows:
        rb, ob = boxes((float(row['robot_x']), float(row['robot_y']),
                        float(row['robot_yaw'])))
        if not separated(rb, ob):
            raise RuntimeError(f'Retrieval footprint overlapped barrier at t={row["wall_s"]}s')
        gaps.append(polygon_gap(rb, ob))
    require(gaps, 'No retrieval telemetry for obstacle clearance.')
    active = [r for r in rows if r['phase'] in (
        'approach_shelf', 'lift_shelf', 'carry_floor', 'lower_floor', 'withdraw_floor')]
    require(active, 'No retrieval rack-handling telemetry for tire-height check.')
    front_gap = max(float(r['front_wheel_gap_max']) for r in active)
    require(front_gap <= .03,
            f'Front tire lifted during retrieval: maximum bottom height {front_gap:.4f}m')
    final = json.loads(request(f'{guest}/api/state')[1])
    require(final['bays'] == {'A': 'Occupied', 'R2': 'Empty'},
            f'Final occupancy did not return to Receiving A: {final["bays"]}')
    (log_dir / 'round-trip-summary.json').write_text(json.dumps({
        'store_final_bays': stored['bays'], 'retrieve_final_bays': final['bays'],
        'retrieve_samples': len(rows), 'retrieve_min_barrier_gap_m': round(min(gaps), 4),
        'retrieve_max_front_tire_bottom_m': round(front_gap, 4),
        'final_robot': final['robot'], 'final_pallet': final['pallet'],
    }, indent=2) + '\n')
    print(f'PASS: same-world store → retrieve cycle; {len(rows)} retrieval poses clear the barrier, '
          f'minimum gap {min(gaps):.3f}m; front tire maximum {front_gap:.4f}m.', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    main(args[0] if args else '/tmp/stage12-round-trip',
         args[1] if len(args) > 1 else 'http://127.0.0.1:8765',
         args[2] if len(args) > 2 else 'http://127.0.0.1:8766')
