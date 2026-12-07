"""Render the recorded unified store mission as a warehouse route and telemetry figure."""
import csv
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle


project = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.cwd()
retrieval_trace = project / 'logs/verified-retrieval-2026-11-29/retrieve-trace.csv'
is_retrieval = retrieval_trace.exists()
trace_path = retrieval_trace if is_retrieval else project / 'logs/verified-store-2026-11-29/unified-trace.csv'
with trace_path.open() as stream:
    rows = list(csv.DictReader(stream))
if not rows:
    raise SystemExit(f'No recorded rows in {trace_path}')

time_s = [float(r['wall_s']) for r in rows]
robot_x = [float(r['robot_x']) for r in rows]
robot_y = [float(r['robot_y']) for r in rows]
pallet_x = [float(r['pallet_x']) for r in rows]
pallet_y = [float(r['pallet_y']) for r in rows]
pallet_z = [100 * float(r['pallet_z']) for r in rows]
phase_order = ([
    'nav_staging', 'approach_shelf', 'lift_shelf', 'carry_floor',
    'lower_floor', 'withdraw_floor', 'prepare_home', 'nav_home'
] if is_retrieval else [
    'nav_staging', 'dock_pickup', 'lift_pickup', 'carry_shelf',
    'place_shelf', 'withdraw_shelf', 'prepare_home', 'nav_home'
])
phase_colors = [
    '#3366cc', '#46a88a', '#c98b2e', '#268f82',
    '#bd6d39', '#548b78', '#8c6bb1', '#3366cc'
]
phase_starts = {}
for row in rows:
    phase = row['phase']
    if phase in phase_order and phase not in phase_starts:
        phase_starts[phase] = float(row['wall_s'])
edges = [phase_starts[p] for p in phase_order if p in phase_starts]
edges.append(time_s[-1])

ink, muted, paper = '#1b3530', '#4a6a60', '#f0f5f1'
teal, orange, green = '#08786a', '#b97530', '#4b9173'
fig = plt.figure(figsize=(12.2, 8.0), facecolor=paper)
grid = fig.add_gridspec(2, 2, left=.08, right=.97, top=.84, bottom=.10,
                        height_ratios=[1.8, .7], width_ratios=[1.15, 1],
                        hspace=.34, wspace=.22)
ax_map = fig.add_subplot(grid[0, 0])
ax_height = fig.add_subplot(grid[0, 1])
ax_bays = fig.add_subplot(grid[1, :])

fig.text(.08, .94, 'Physical pallet retrieval · Stage 8' if is_retrieval else 'Autonomous pallet storage · Stage 7', fontsize=24,
         weight='bold', color=ink)
fig.text(.08, .89,
         'Measured poses · teal = robot, amber = pallet · headless verification',
         fontsize=11, color=muted)

world = ET.parse(project / 'worlds/warehouse.sdf').getroot().find('world')
for rack in world.findall('model'):
    if not rack.get('name', '').startswith('rack_'):
        continue
    x, y = map(float, rack.findtext('pose').split()[:2])
    ax_map.add_patch(Rectangle((x - 1.595, y - .58), 3.19, 1.16,
                               facecolor='#aab7b2', edgecolor='#64736c',
                               linewidth=.8, alpha=.75))
# Receiving pallet footprint and highlighted target rack unit.
ax_map.add_patch(Rectangle((1.47 - .475, .50 - .44), .95, .88,
                           facecolor='#f1ddb9', edgecolor=orange,
                           linewidth=1.5, alpha=.85, label='Receiving A'))
ax_map.add_patch(Rectangle((1.47 - 1.595, 3.36 - .58), 3.19, 1.16,
                           fill=False, edgecolor=orange, linewidth=2.2,
                           linestyle='--', label='Rack North 2'))
ax_map.plot(robot_x, robot_y, color=teal, lw=2, label='Stacker route')
ax_map.plot(pallet_x, pallet_y, color=orange, lw=2.4, label='Pallet route')
ax_map.scatter([robot_x[0]], [robot_y[0]], color=teal, marker='o',
                s=48, zorder=5, label='Home start')
ax_map.scatter([robot_x[-1]], [robot_y[-1]], color='#203b34', marker='s',
                s=40, zorder=5, label='Home return')
ax_map.scatter([1.47], [.50], color=orange, marker='D', s=36, zorder=5)
ax_map.scatter([1.47], [3.36], color=orange, marker='D', s=36, zorder=5)
ax_map.set_xlim(-7.3, 7.3)
ax_map.set_ylim(-4.7, 4.7)
ax_map.set_aspect('equal', adjustable='box')
ax_map.set_xlabel('Warehouse X (m)')
ax_map.set_ylabel('Warehouse Y (m)')
ax_map.set_title('Top-down route and rack locations', loc='left', weight='bold')

for i, start in enumerate(edges[:-1]):
    end = edges[i + 1] if i + 1 < len(edges) else time_s[-1]
    ax_height.axvspan(start, end, color=phase_colors[i], alpha=.10, zorder=0)
ax_height.plot(time_s, pallet_z, color=orange, lw=2.1,
               label='Measured pallet bottom')
ax_height.axhline(44, color=green, linestyle='--', linewidth=1.2,
                  label='Shelf deck · 44 cm')
ax_height.set_xlim(0, time_s[-1])
ax_height.set_ylim(-2, max(65, max(pallet_z) + 5))
ax_height.set_xlabel('Elapsed test time (s)')
ax_height.set_ylabel('Pallet bottom (cm)')
ax_height.set_title('Physical lift and set-down', loc='left', weight='bold')
ax_height.grid(axis='y', color='#d8e4dc', lw=.7)
ax_height.legend(loc='upper right', fontsize=8, frameon=False)

bay_rows = [('Bay A', 'bay_A'), ('Rack North 2', 'bay_R2')]
for y, (label, key) in enumerate(bay_rows):
    ax_bays.text(-.01, y, label, ha='right', va='center',
                 transform=ax_bays.get_yaxis_transform(), color=ink, fontsize=9)
    for i, row in enumerate(rows):
        next_time = time_s[i + 1] if i + 1 < len(time_s) else time_s[i] + .3
        occupied = row[key] == 'Occupied'
        ax_bays.broken_barh([(time_s[i], max(.01, next_time - time_s[i]))],
                            (y - .30, .60),
                            facecolors=green if occupied else '#e5ebe7',
                            edgecolors='none')
ax_bays.set_xlim(0, time_s[-1])
ax_bays.set_ylim(-.55, 1.55)
ax_bays.set_yticks([])
ax_bays.set_xlabel('Elapsed test time (s)')
ax_bays.set_title('Live bay occupancy · green means occupied',
                  loc='left', weight='bold')
ax_bays.grid(axis='x', color='#d8e4dc', lw=.7)
for ax in (ax_map, ax_height, ax_bays):
    ax.set_facecolor('white')
    for spine in ax.spines.values():
        spine.set_color('#cbdad2')
preview_path = project / ('retrieval-mission-preview.png' if is_retrieval else 'unified-mission-preview.png')
fig.savefig(preview_path, dpi=150,
            facecolor=fig.get_facecolor())
print(preview_path)

