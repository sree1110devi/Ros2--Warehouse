"""Verify multi-bay WMS dispatch, guest restrictions, and multi-pallet rack storage."""
import csv
import json
from pathlib import Path
import re
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


def request(url, payload=None, token=None):
    headers = {}
    data = None
    if payload is not None:
        data = json.dumps(payload).encode()
        headers['Content-Type'] = 'application/json'
    if token is not None:
        headers['X-Stacker-Operator'] = token
    try:
        with urlopen(Request(url, data, headers), timeout=3) as response:
            return response.status, response.read().decode()
    except HTTPError as error:
        return error.code, error.read().decode()


def require(condition, text):
    if not condition:
        raise RuntimeError(text)


def run_mission(operator, guest, token, source, destination, trace_path):
    payload = {'source': source, 'destination': destination}
    status, msg = request(f'{operator}/api/tasks', payload, token)
    require(status == 202, f'Dispatch {source}->{destination} failed ({status}): {msg}')
    require(request(f'{operator}/api/tasks', payload, token)[0] == 409, 'Duplicate dispatch was allowed.')
    print(f'Dispatched {source} -> {destination}.', flush=True)

    seen_phases = []
    max_tire = -1.0
    start = time.monotonic()
    last_id = None
    with trace_path.open('w', newline='') as trace:
        writer = csv.writer(trace)
        writer.writerow(['wall_s', 'status', 'phase', 'robot_x', 'robot_y', 'p1_z', 'p2_z', 'max_front_tire_m'])
        while time.monotonic() - start < 420:
            _, raw = request(f'{guest}/api/state')
            state = json.loads(raw)
            task = state['task']
            robot = state.get('robot') or [0, 0, 0]
            p1 = state['pallets'].get('1') or [0, 0, 0]
            p2 = state['pallets'].get('2') or [0, 0, 0]
            gaps = state.get('wheel_ground_gaps') or [0, 0]
            front_tire = max(gaps[:2])
            if task and task['phase'] in ('place_load', 'withdraw_drop'):
                max_tire = max(max_tire, front_tire)
            writer.writerow([
                round(time.monotonic() - start, 2),
                task['status'] if task else 'None',
                task['phase'] if task else 'None',
                round(robot[0], 3), round(robot[1], 3),
                round(p1[2], 4), round(p2[2], 4),
                round(front_tire, 4),
            ])
            trace.flush()
            if task and task['phase'] and task['phase'] not in seen_phases:
                seen_phases.append(task['phase'])
                print(f'  [{task["phase"]}] {task["detail"]}', flush=True)
            if task and task['status'] in ('Completed', 'Failed'):
                last_id = task['id']
                break
            time.sleep(0.3)

    require(task and task['status'] == 'Completed', f'Mission {source}->{destination} failed: {task}')
    expected = ['nav_pickup', 'dock_pickup', 'lift_pickup', 'withdraw_pickup',
                'nav_drop', 'approach_drop', 'place_load', 'withdraw_drop', 'nav_home']
    require(seen_phases == expected, f'Unexpected phase sequence for {source}->{destination}: {seen_phases}')
    require(max_tire < 0.03, f'Front tire lifted too high during {source}->{destination}: {max_tire:.4f} m')
    print(f'Completed {source} -> {destination} in {time.monotonic()-start:.1f}s '
          f'(max front tire lift {max_tire:.4f} m, task #{last_id}).', flush=True)
    return state


def verify(operator, guest, log_dir):
    print(f'Waiting for Multi-Bay WMS at {guest}/api/state ...', flush=True)
    deadline = time.monotonic() + 75
    raw = None
    while time.monotonic() < deadline:
        try:
            status, raw = request(f'{guest}/api/state')
            if status == 200 and json.loads(raw).get('online'):
                break
        except (URLError, TimeoutError, ConnectionRefusedError):
            pass
        time.sleep(0.5)

    require(raw is not None and json.loads(raw).get('online'), 'Dashboard did not become online.')
    initial = json.loads(raw)
    require(initial['bays'] == {
        'A': 'Occupied', 'B': 'Occupied',
        'N2E': 'Empty', 'S2W': 'Empty', 'S2E': 'Empty',
    }, f'Unexpected initial bays: {initial["bays"]}')

    _, op_page = request(operator)
    _, gu_page = request(guest)
    token = re.search(r'name="operator-token" content="([^"]+)"', op_page).group(1)
    require('data-role="guest"' in gu_page and token not in gu_page, 'Guest leaked operator token.')
    require(request(f'{operator}/api/tasks', {'source': 'A', 'destination': 'N2E'})[0] == 403, 'Tokenless POST allowed.')
    require(request(f'{guest}/api/tasks', {'source': 'A', 'destination': 'N2E'}, token)[0] == 405, 'Guest POST allowed.')
    require(request(f'{operator}/api/tasks', {'source': 'N2E', 'destination': 'S2W'}, token)[0] == 409, 'Empty source allowed.')
    require(request(f'{operator}/api/tasks', {'source': 'A', 'destination': 'B'}, token)[0] == 409, 'Occupied dest allowed.')
    print('Access & WMS validation checks passed.', flush=True)

    s1 = run_mission(operator, guest, token, 'A', 'N2E', log_dir / 'wms-a-to-n2e.csv')
    require(s1['bays']['A'] == 'Empty' and s1['bays']['N2E'] == 'Occupied', f'Post A->N2E bays wrong: {s1["bays"]}')
    require(s1['inventory']['N2E']['cargo'] == '1', 'Pallet 1 not recorded in N2E.')

    s2 = run_mission(operator, guest, token, 'B', 'S2W', log_dir / 'wms-b-to-s2w.csv')
    require(s2['bays']['B'] == 'Empty' and s2['bays']['S2W'] == 'Occupied', f'Post B->S2W bays wrong: {s2["bays"]}')
    require(s2['inventory']['S2W']['cargo'] == '2', 'Pallet 2 not recorded in S2W.')

    print('PASS: Multi-bay WMS verified (Pallet 1 A->N2E, Pallet 2 B->S2W, inventory & access checks).', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    log_dir = Path(args[0] if args else 'logs')
    log_dir.mkdir(parents=True, exist_ok=True)
    op_url = args[1] if len(args) > 1 else 'http://127.0.0.1:8765'
    gu_url = args[2] if len(args) > 2 else 'http://127.0.0.1:8766'
    verify(op_url, gu_url, log_dir)
