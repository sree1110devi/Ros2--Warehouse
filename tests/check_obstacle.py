"""Run the store mission and check its sampled footprint clears a fixed obstacle."""
import csv
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from check_unified import verify


OBSTACLE = (0.0, -0.30)
ROBOT_BOX = (-0.67, 1.09, -0.39, 0.39)
PAD = 0.05


def corners(x, y, yaw, bounds):
    xmin, xmax, ymin, ymax = bounds
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py)
            for px, py in ((xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax))]


def separated(poly_a, poly_b):
    """Return true if convex polygons have a separating axis."""
    for poly in (poly_a, poly_b):
        for i, point in enumerate(poly):
            nxt = poly[(i + 1) % len(poly)]
            axis = (-(nxt[1] - point[1]), nxt[0] - point[0])
            pa = [p[0] * axis[0] + p[1] * axis[1] for p in poly_a]
            pb = [p[0] * axis[0] + p[1] * axis[1] for p in poly_b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return True
    return False


def polygon_gap(poly_a, poly_b):
    """Euclidean edge gap for convex polygons already known to be separate."""
    def point_edge(point, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((point[0] - a[0]) * dx +
                                (point[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        return math.hypot(point[0] - a[0] - t * dx,
                          point[1] - a[1] - t * dy)
    return min(point_edge(point, edges[i], edges[(i + 1) % len(edges)])
               for points, edges in ((poly_a, poly_b), (poly_b, poly_a))
               for point in points for i in range(len(edges)))


def main(log_dir, operator, guest):
    scenario = ET.parse(Path(log_dir) / 'scenario.sdf').getroot()
    obstacle = scenario.find('.//model[@name="test_barrier"]')
    if obstacle is None:
        raise RuntimeError('Generated world does not contain the preplaced barrier.')
    pose = [float(v) for v in obstacle.findtext('pose').split()]
    if math.hypot(pose[0] - OBSTACLE[0], pose[1] - OBSTACLE[1]) > .01:
        raise RuntimeError(f'Barrier pose differs from expected location: {pose[:2]}')

    trace_path = Path(log_dir) / 'unified-trace.csv'
    mission_error = None
    try:
        verify(operator, guest, trace_path)
    except RuntimeError as error:
        mission_error = str(error)
    if not trace_path.exists():
        raise RuntimeError(f'Mission did not start, so no trace was recorded: {mission_error}')

    ox, oy = OBSTACLE
    obstacle_box = (-(.55 / 2 + PAD), .55 / 2 + PAD,
                    -(.60 / 2 + PAD), .60 / 2 + PAD)
    obstacle_poly = corners(ox, oy, 0.0, obstacle_box)
    samples = 0
    worst_gap = float('inf')
    for row in csv.DictReader((Path(log_dir) / 'unified-trace.csv').open()):
        x, y, yaw = float(row['robot_x']), float(row['robot_y']), float(row['robot_yaw'])
        robot_poly = corners(x, y, yaw,
                             (ROBOT_BOX[0] - PAD, ROBOT_BOX[1] + PAD,
                              ROBOT_BOX[2] - PAD, ROBOT_BOX[3] + PAD))
        if not separated(robot_poly, obstacle_poly):
            raise RuntimeError(f'Buffered robot footprint overlaps barrier at t={row["wall_s"]}s, pose=({x:.3f},{y:.3f},{yaw:.3f})')
        worst_gap = min(worst_gap, polygon_gap(robot_poly, obstacle_poly))
        samples += 1
    if samples == 0:
        raise RuntimeError('Mission trace is empty.')
    print(f'PASS: fixed barrier at ({ox:.2f},{oy:.2f}) present; {samples} robot samples clear the buffered footprint (50 mm margin).', flush=True)
    print(f'Minimum sampled clearance beyond buffers: {worst_gap:.3f} m.', flush=True)
    if mission_error:
        print(f'INTEGRATED STORE MISSION NOT PASSED: {mission_error}', flush=True)
        raise RuntimeError('Obstacle avoidance was sampled without contact, but the integrated store task did not complete.')


if __name__ == '__main__':
    main(Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/stage9-obstacle-check'),
         sys.argv[2] if len(sys.argv) > 2 else 'http://127.0.0.1:8765',
         sys.argv[3] if len(sys.argv) > 3 else 'http://127.0.0.1:8766')
