"""Verify one physical rack-to-receiving retrieval through the local dashboard."""
import csv
import json
import math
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


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def verify(log_dir, operator, guest, allow_completed_previous=False):
    print(f'Waiting for retrieval scenario at {guest}/api/state ...', flush=True)
    deadline = time.monotonic() + 90
    state = None
    while time.monotonic() < deadline:
        try:
            status, raw = request(f'{guest}/api/state')
            if status == 200:
                state = json.loads(raw)
                if state.get('online'):
                    break
        except (URLError, TimeoutError, ConnectionRefusedError):
            pass
        time.sleep(.5)
    require(state is not None and state.get('online'),
            'Simulation or Nav2 did not become ready.')
    if allow_completed_previous:
        require(state['task'] is not None and state['task']['status'] == 'Completed',
                'Store task must complete before retrieval in the same simulation.')
    else:
        require(state['task'] is None, 'A task is already running; use a fresh simulation.')
    require(state['bays'] == {'A': 'Empty', 'R2': 'Occupied'},
            f'Retrieval scenario occupancy mismatch: {state["bays"]}')
    print('Initial state verified: Receiving A=Empty; Rack North 2=Occupied.', flush=True)

    _, page = request(operator)
    match = re.search(r'name="operator-token" content="([^"]+)"', page)
    require(match is not None, 'Operator token was not provided.')
    token = match.group(1)
    payload = {'source': 'R2', 'destination': 'A'}
    require(request(f'{operator}/api/tasks', payload, token)[0] == 202,
            'Retrieval dispatch was not accepted.')
    require(request(f'{operator}/api/tasks', payload, token)[0] == 409,
            'Duplicate retrieval dispatch was allowed.')
    print('Dispatch accepted: Retrieve from Rack (North Rack 2 → Receiving A).', flush=True)

    phases = []
    started = time.monotonic()
    log_dir.mkdir(parents=True, exist_ok=True)
    with (log_dir / 'retrieve-trace.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow([
            'wall_s', 'status', 'phase', 'bay_A', 'bay_R2', 'robot_x',
            'robot_y', 'robot_yaw', 'front_wheel_gap_max', 'pallet_x', 'pallet_y', 'pallet_z'
        ])
        while time.monotonic() - started < 600:
            _, raw = request(f'{guest}/api/state')
            state = json.loads(raw)
            task = state['task']
            robot = state.get('robot') or [0, 0, 0]
            wheel_gaps = state.get('wheel_ground_gaps') or [0, 0, 0, 0]
            pallet = state.get('pallet') or [0, 0, 0]
            writer.writerow([
                round(time.monotonic() - started, 2),
                task['status'] if task else 'None',
                task['phase'] if task else 'None',
                state['bays']['A'], state['bays']['R2'],
                round(robot[0], 3), round(robot[1], 3), round(robot[2], 3),
                round(max(wheel_gaps[:2]), 4),
                round(pallet[0], 3), round(pallet[1], 3), round(pallet[2], 4),
            ])
            stream.flush()
            if task and task['phase'] and task['phase'] not in phases:
                phases.append(task['phase'])
                print(f'-> Phase [{task["phase"]}]: {task["detail"]}', flush=True)
            if task and task['status'] in ('Completed', 'Failed'):
                break
            time.sleep(.3)

    require(task is not None and task['status'] == 'Completed',
            f'Retrieval failed or timed out: {task}')
    expected = [
        'nav_staging', 'approach_shelf', 'lift_shelf', 'carry_floor',
        'lower_floor', 'withdraw_floor', 'prepare_home', 'nav_home'
    ]
    require(all(phase in phases for phase in expected),
            f'Expected retrieval phases missing. Observed: {phases}')
    require(state['bays'] == {'A': 'Occupied', 'R2': 'Empty'},
            f'Final occupancy mismatch: {state["bays"]}')

    pallet = state['pallet']
    carton = state['carton']
    require(math.dist(pallet[:2], (1.47, .50)) < .25 and abs(pallet[2]) < .03,
            f'Pallet did not return to Receiving A floor: {pallet}')
    require(carton is not None and math.dist(carton[:2], pallet[:2]) < .07
            and abs(carton[2] - pallet[2] - .14) < .03,
            f'Carton did not remain supported on pallet: {carton}, {pallet}')
    robot = state['robot']
    home_error = math.hypot(robot[0] + 1.50, robot[1] + 1.04)
    yaw_error = abs(math.atan2(math.sin(robot[2] + math.pi / 2),
                               math.cos(robot[2] + math.pi / 2)))
    require(home_error <= .31 and yaw_error <= .40,
            f'Stacker did not park at Home: xy={home_error:.3f}m, yaw={yaw_error:.3f}rad')
    print(f'Retrieval Completed in {time.monotonic()-started:.1f}s.', flush=True)
    print('Final Telemetry: Bay A=Occupied, Rack North 2=Empty; pallet on Receiving A.', flush=True)
    print(f'Home position error={home_error:.3f}m; yaw error={yaw_error:.3f}rad.', flush=True)
    print('PASS: Nav2 staging, physical shelf retrieval, floor set-down, inventory update, and return.', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    log_dir = Path(args[0] if args else '/tmp/stage8-retrieval')
    operator_url = args[1] if len(args) > 1 else 'http://127.0.0.1:8765'
    guest_url = args[2] if len(args) > 2 else 'http://127.0.0.1:8766'
    verify(log_dir, operator_url, guest_url)

