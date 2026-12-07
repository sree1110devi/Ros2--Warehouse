"""Verify store (A->N2E) and retrieve (N2E->A) with zero front-tire lift."""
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


def run_step(op_url, gu_url, token, src, dst):
    status, msg = request(f'{op_url}/api/tasks', {'source': src, 'destination': dst}, token)
    require(status == 202, f'Dispatch {src}->{dst} failed ({status}): {msg}')
    print(f'Dispatched {src} -> {dst}.', flush=True)
    seen = []
    max_tire = -1.0
    start = time.monotonic()
    while time.monotonic() - start < 600:
        _, raw = request(f'{gu_url}/api/state')
        state = json.loads(raw)
        task = state['task']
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
    require(task and task['status'] == 'Completed', f'{src}->{dst} failed: {task}')
    require(max_tire < 0.015, f'Front tire lifted during {src}->{dst}: {max_tire:.4f} m')
    print(f'Completed {src} -> {dst} in {time.monotonic()-start:.1f}s (max front tire lift {max_tire:.4f} m).', flush=True)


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
    _, op_page = request(op_url)
    token = re.search(r'name="operator-token" content="([^"]+)"', op_page).group(1)

    run_step(op_url, gu_url, token, 'A', 'N2E')
    run_step(op_url, gu_url, token, 'N2E', 'A')
    print('PASS: Store and rack retrieval completed with zero front-tire lift.', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    verify(args[0] if len(args) > 0 else 'http://127.0.0.1:8765',
           args[1] if len(args) > 1 else 'http://127.0.0.1:8766')
