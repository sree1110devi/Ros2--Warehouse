"""Submit an end-to-end autonomous mission and verify status, occupancy, and physical support."""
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


def require(condition, text):
    if not condition:
        raise RuntimeError(text)


def verify(operator, guest, trace_path, observer=None):
    print(f'Waiting for dashboard readiness at {guest}/api/state ...', flush=True)
    deadline = time.monotonic() + 75
    raw = None
    while time.monotonic() < deadline:
        try:
            status, raw = request(f'{guest}/api/state')
            if status == 200:
                data = json.loads(raw)
                if data.get('online'):
                    break
        except (URLError, TimeoutError, ConnectionRefusedError):
            pass
        time.sleep(0.5)

    require(raw is not None, 'The dashboard did not respond.')
    initial = json.loads(raw)
    require(initial.get('online'), 'Simulation/Nav2 did not become active in time.')
    require(initial['task'] is None, 'Task already running; start with fresh simulation.')
    require(initial['bays'] == {'A': 'Occupied', 'R2': 'Empty'},
            f'Initial occupancy mismatch: {initial["bays"]}')
    print(f'Initial state verified: Receiving A={initial["bays"]["A"]}; Rack North 2={initial["bays"]["R2"]}', flush=True)

    # Security and access checks
    _, operator_page = request(operator)
    _, guest_page = request(guest)
    token = re.search(r'name="operator-token" content="([^"]+)"', operator_page).group(1)
    require('data-role="guest"' in guest_page and token not in guest_page,
            'Guest page leaked operator token or wrong role.')
    payload = {'source': 'A', 'destination': 'R2'}
    require(request(f'{operator}/api/tasks', payload)[0] == 403, 'Tokenless operator POST was allowed.')
    require(request(f'{guest}/api/tasks', payload, token)[0] == 405, 'Guest could dispatch a task.')
    print('Access control verified: guest is read-only; token authentication enforced.', flush=True)

    # Dispatch Store Mission: A -> R2
    require(request(f'{operator}/api/tasks', payload, token)[0] == 202, 'Operator dispatch was not accepted.')
    require(request(f'{operator}/api/tasks', payload, token)[0] == 409, 'Duplicate dispatch was allowed.')
    print('Dispatch accepted: Store to Rack (Receiving A → Rack North 2).', flush=True)

    seen_phases = []
    start = time.monotonic()
    trace_path.parent.mkdir(parents=True, exist_ok=True)
    with trace_path.open('w', newline='') as trace:
        writer = csv.writer(trace)
        writer.writerow(['wall_s', 'status', 'phase', 'bay_A', 'bay_R2', 'robot_x', 'robot_y', 'robot_yaw', 'front_wheel_gap_max', 'lift', 'pallet_x', 'pallet_y', 'pallet_z'])
        # Software-rendered Gazebo can take longer than five wall minutes for
        # this mission even though the simulated motion remains within limits.
        while time.monotonic() - start < 600:
            _, raw = request(f'{guest}/api/state')
            state = json.loads(raw)
            if observer is not None:
                observer(state, time.monotonic() - start)
            task = state['task']
            robot = state.get('robot') or [0, 0]
            wheel_gaps = state.get('wheel_ground_gaps') or [0, 0, 0, 0]
            pallet = state.get('pallet') or [0, 0, 0]
            writer.writerow([
                round(time.monotonic() - start, 2),
                task['status'] if task else 'None',
                task['phase'] if task else 'None',
                state['bays']['A'], state['bays']['R2'],
                round(robot[0], 3), round(robot[1], 3), round(robot[2], 3),
                round(max(wheel_gaps[:2]), 4), round(state.get('lift') or 0.0, 4),
                round(pallet[0], 3), round(pallet[1], 3), round(pallet[2], 4),
            ])
            trace.flush()

            if task and task['phase'] and task['phase'] not in seen_phases:
                seen_phases.append(task['phase'])
                print(f'-> Phase [{task["phase"]}]: {task["detail"]}', flush=True)

            if task and task['status'] in ('Completed', 'Failed'):
                break
            time.sleep(0.3)

    require(task is not None and task['status'] == 'Completed',
            f'Mission failed or incomplete: {task}')
    expected_phases = ['nav_staging', 'dock_pickup', 'lift_pickup', 'carry_shelf', 'place_shelf', 'withdraw_shelf', 'prepare_home', 'nav_home']
    require(all(p in seen_phases for p in expected_phases),
            f'Not all expected phases occurred. Seen: {seen_phases}')
    require(state['bays'] == {'A': 'Empty', 'R2': 'Occupied'},
            f'Final occupancy incorrect: {state["bays"]}')
    final_pallet = state['pallet']
    require(abs(final_pallet[2] - 0.44) < 0.03,
            f'Pallet not at shelf height 0.44m (got {final_pallet[2]:.4f}m)')
    final_robot = state['robot']
    home_error = math.hypot(final_robot[0] + 1.50, final_robot[1] + 1.04)
    yaw_error = abs(math.atan2(math.sin(final_robot[2] + math.pi / 2),
                               math.cos(final_robot[2] + math.pi / 2)))
    require(home_error <= 0.31 and yaw_error <= 0.40,
            f'Robot did not park near Home with south-facing heading: xy={home_error:.3f}m, yaw={yaw_error:.3f}rad')
    print(f'Mission Completed in {time.monotonic()-start:.1f}s.', flush=True)
    print(f'Final Telemetry: Bay A=Empty, Rack North 2=Occupied, Pallet z={final_pallet[2]:.4f}m, Home error={home_error:.3f}m.', flush=True)
    print('PASS: End-to-end Nav2 transit, rack docking, gravity support hold, and inventory update verified.', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    log_dir = Path(args[0] if args else 'logs')
    operator_url = args[1] if len(args) > 1 else 'http://127.0.0.1:8765'
    guest_url = args[2] if len(args) > 2 else 'http://127.0.0.1:8766'
    verify(operator_url, guest_url, log_dir / 'unified-trace.csv')
