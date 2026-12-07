"""Create a multi-bay warehouse scenario world and static map."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def xyz(element):
    return tuple(float(x) for x in element.findtext('pose', '0 0 0 0 0 0').split()[:3])


def obstacle_xml(x, y):
    return f"""<model name="test_barrier"><static>true</static>
    <pose>{x} {y} 0 0 0 0</pose><link name="barrier">
    <collision name="solid"><pose>0 0 .68 0 0 0</pose>
    <geometry><box><size>.55 .60 1.36</size></box></geometry></collision>
    <visual name="orange_barrier"><pose>0 0 .68 0 0 0</pose>
    <geometry><box><size>.55 .60 1.36</size></box></geometry>
    <material><ambient>.95 .21 .035 1</ambient><diffuse>.95 .21 .035 1</diffuse></material>
    </visual></link></model>"""


def staging_b_markings_xml():
    cx, cy = -2.55, 0.50
    return f"""<model name="staging_b_markings"><static>true</static><link name="paint">
    <visual name="b_side_left"><pose>{cx - 0.39} {cy} 0.002 0 0 1.57079632679</pose>
      <geometry><box><size>0.72 0.025 0.002</size></box></geometry>
      <material><diffuse>0.12 0.62 0.50 1</diffuse></material></visual>
    <visual name="b_side_right"><pose>{cx + 0.39} {cy} 0.002 0 0 1.57079632679</pose>
      <geometry><box><size>0.72 0.025 0.002</size></box></geometry>
      <material><diffuse>0.12 0.62 0.50 1</diffuse></material></visual>
    <visual name="b_back"><pose>{cx} {cy + 0.36} 0.002 0 0 0</pose>
      <geometry><box><size>0.805 0.025 0.002</size></box></geometry>
      <material><diffuse>0.12 0.62 0.50 1</diffuse></material></visual>
    </link></model>"""


def include_xml(uri, x, y, z, yaw=1.57079632679):
    return f"""<include><uri>{uri}</uri><pose>{x} {y} {z} 0 0 {yaw}</pose></include>"""


def make_scenario(mode, directory):
    root = ET.parse('worlds/warehouse.sdf')
    world = root.getroot().find('world')
    stacker = world.find('include[uri="model://compact_stacker"]/pose')
    if stacker is not None:
        stacker.text = '-1.50 -1.04 .003 0 0 0'

    for uri in ('model://training_pallet', 'model://training_carton'):
        elem = world.find(f'include[uri="{uri}"]')
        if elem is not None:
            world.remove(elem)

    # Pallet 1 + Carton 1 at Receiving A (1.47, 0.50)
    world.append(ET.fromstring(include_xml('model://pallet_1', 1.47, 0.50, 0.003)))
    world.append(ET.fromstring(include_xml('model://carton_1', 1.47, 0.50, 0.146)))

    # Pallet 2 + Carton 2 at Staging B (-2.55, 0.50)
    world.append(ET.fromstring(include_xml('model://pallet_2', -2.55, 0.50, 0.003)))
    world.append(ET.fromstring(include_xml('model://carton_2', -2.55, 0.50, 0.146)))

    world.append(ET.fromstring(staging_b_markings_xml()))

    if mode == 'preplaced':
        world.append(ET.fromstring(obstacle_xml(0.0, -0.30)))
    root.write(directory / 'scenario.sdf', encoding='utf-8')


def make_map(directory, mode):
    world = ET.parse('worlds/warehouse.sdf').getroot().find('world')
    rectangles = []
    for model in world.findall('model'):
        name = model.get('name')
        if name.startswith('rack_'):
            x, y, _ = xyz(model)
            rectangles.append((x, y, 3.19, 1.16))
        if name == 'warehouse_shell':
            for collision in model.findall('link/collision'):
                x, y, _ = xyz(collision)
                sx, sy, _ = map(float, collision.findtext('geometry/box/size').split())
                rectangles.append((x, y, sx, sy))
    if mode == 'preplaced':
        rectangles.append((0.0, -0.30, .55, .60))
    resolution = .05
    ox, oy = -9.5, -6.5
    width, height = 380, 260
    pixels = bytearray()
    for row in range(height - 1, -1, -1):
        y = oy + (row + .5) * resolution
        for col in range(width):
            x = ox + (col + .5) * resolution
            occupied = abs(x) >= 9 or abs(y) >= 6 or any(
                abs(x - cx) <= sx / 2 and abs(y - cy) <= sy / 2
                for cx, cy, sx, sy in rectangles
            )
            pixels.append(0 if occupied else 254)
    (directory / 'warehouse.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    (directory / 'warehouse-map.yaml').write_text(
        f'image: warehouse.pgm\nresolution: {resolution}\norigin: [{ox}, {oy}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n'
    )


if __name__ == '__main__':
    scenario, destination = sys.argv[1:]
    destination = Path(destination).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    make_scenario(scenario, destination)
    make_map(destination, scenario)
