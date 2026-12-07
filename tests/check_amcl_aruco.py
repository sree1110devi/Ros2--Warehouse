"""Verify Stage 14: AMCL sensor-only localization + ArUco marker detection during A -> N2E."""
import json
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


def verify(op_url, gu_url):
    deadline = time.monotonic() + 75
    raw = None
    while time.monotonic() < deadline:
        try:
            status, raw = request(f'{gu_url}/api/state')
            if status == 200 and json.loads(raw).get('online'):
                break
        except (URLError, TimeoutError, ConnectionRefusedError):
            pass
        time.sleep(0.5)
    require(raw is not None and json.loads(raw).get('online'), 'Dashboard did not become online.')
    init_state = json.loads(raw)
    require(init_state.get('amcl_pose') is not None, 'AMCL pose not yet published!')
    print(f'AMCL active at initial pose: {init_state["amcl_pose"][:2]}', flush=True)

    _, op_page = request(op_url)
    token = re.search(r'name="operator-token" content="([^"]+)"', op_page).group(1)

    status, msg = request(f'{op_url}/api/tasks', {'source': 'A', 'destination': 'N2E'}, token)
    require(status == 202, f'Dispatch A->N2E failed ({status}): {msg}')
    print('Dispatched A -> N2E under AMCL + ArUco visual servoing.', flush=True)

    seen = []
    aruco_seen = False
    max_tire = -1.0
    start = time.monotonic()
    while time.monotonic() - start < 600:
        _, raw = request(f'{gu_url}/api/state')
        state = json.loads(raw)
        task = state['task']
        aruco = state.get('aruco') or {}
        if '1' in aruco and task and task['phase'] in ('nav_pickup', 'dock_pickup'):
            if not aruco_seen:
                print(f'  [aruco] Detected Marker #1: dist={aruco["1"]["dist_m"]}m, '
                      f'lateral={aruco["1"]["lateral_m"]}m', flush=True)
            aruco_seen = True
        gaps = state.get('wheel_ground_gaps') or [0, 0]
        front_tire = max(gaps[:2])
        if task and task['phase'] in ('dock_pickup', 'lift_pickup', 'withdraw_pickup', 'approach_drop', 'place_load', 'withdraw_drop'):
            max_tire = max(max_tire, front_tire)
        if task and task['phase'] and task['phase'] not in seen:
            seen.append(task['phase'])
            print(f'  [{task["phase"]}] {task["detail"]}', flush=True)
        if task and task['status'] in ('Completed', 'Failed'):
            break
        time.sleep(0.25)

    require(task and task['status'] == 'Completed',
            f'A->N2E failed: {task} | robot={state.get("robot")} | amcl={state.get("amcl_pose")} | '
            f'p1={state.get("pallets", {}).get("1")} | aruco={state.get("aruco")}')
    require(aruco_seen, 'ArUco Marker #1 was never detected during approach/docking!')
    require(max_tire < 0.015, f'Front tire lifted during A->N2E: {max_tire:.4f} m')
    print(f'PASS: AMCL + ArUco mission A -> N2E completed in {time.monotonic()-start:.1f}s '
          f'(max front tire lift {max_tire:.4f} m).', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    verify(args[0] if len(args) > 0 else 'http://127.0.0.1:8765',
           args[1] if len(args) > 1 else 'http://127.0.0.1:8766')
