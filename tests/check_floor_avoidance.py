"""Verify Nav2 routes around a stationary floor pallet (B -> N2E while Pallet 1 sits at A)."""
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


def verify(operator, guest):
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

    _, op_page = request(operator)
    token = re.search(r'name="operator-token" content="([^"]+)"', op_page).group(1)

    status, msg = request(f'{operator}/api/tasks', {'source': 'B', 'destination': 'N2E'}, token)
    require(status == 202, f'Dispatch B->N2E failed ({status}): {msg}')
    print('Dispatched B -> N2E while Pallet 1 sits on floor at Receiving A.', flush=True)

    seen = []
    max_p1_shift = 0.0
    start = time.monotonic()
    while time.monotonic() - start < 600:
        _, raw = request(f'{guest}/api/state')
        state = json.loads(raw)
        task = state['task']
        p1 = state['pallets']['1']
        if p1:
            max_p1_shift = max(max_p1_shift, math.dist(p1[:2], (1.47, 0.50)))
        if task and task['phase'] and task['phase'] not in seen:
            seen.append(task['phase'])
            print(f'  [{task["phase"]}] {task["detail"]}', flush=True)
        if task and task['status'] in ('Completed', 'Failed'):
            break
        time.sleep(0.3)

    require(task and task['status'] == 'Completed', f'B->N2E failed: {task}')
    require(max_p1_shift < 0.015, f'Robot bumped/slid Pallet 1 at Receiving A! Shift: {max_p1_shift:.4f} m')
    require(state['bays']['A'] == 'Occupied' and state['bays']['N2E'] == 'Occupied' and state['bays']['B'] == 'Empty',
            f'Unexpected final bays: {state["bays"]}')
    print(f'PASS: B -> N2E completed in {time.monotonic()-start:.1f}s; '
          f'Pallet 1 at A untouched (max shift {max_p1_shift:.4f} m).', flush=True)


if __name__ == '__main__':
    args = sys.argv[1:]
    op_url = args[0] if len(args) > 0 else 'http://127.0.0.1:8765'
    gu_url = args[1] if len(args) > 1 else 'http://127.0.0.1:8766'
    verify(op_url, gu_url)
