"""Generate static blueberry row worlds from virtual_maize_field.

The generated worlds are checked into the package so that simulation startup is
reproducible and does not depend on the random generator at runtime.
"""

import csv
import json
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
from ament_index_python.packages import get_package_share_directory

from virtual_maize_field.generate_world import WorldGenerator

HEIGHTMAP_PLACEHOLDER = '@HEIGHTMAP_PATH@'
BOOTSTRAP_Y = -7.0
GAP_Y = (-1.0, 1.0)
RIGHT_ROW_X = 0.85
OBSTACLE = {'x': -0.30, 'y': BOOTSTRAP_Y + 0.80, 'z': 0.30, 'radius': 0.10}
LATERAL_OBSTACLE = {'x': -0.45, 'y': BOOTSTRAP_Y, 'z': 0.30, 'radius': 0.10}
# Bumper-contact obstacles for the FRONT_BLOCKED / REAR_BLOCKED prechecks.
# The cylinder surface lands ~1 cm outside the body envelope, so the
# immediate front/rear clearance is inside goal_*_stop_dist without the
# obstacle overlapping the chassis at spawn.
FRONT_CONTACT_OBSTACLE = {
    'x': 0.0, 'y': BOOTSTRAP_Y + 0.46, 'z': 0.30, 'radius': 0.10}
REAR_CONTACT_OBSTACLE = {
    'x': 0.0, 'y': BOOTSTRAP_Y - 0.46, 'z': 0.30, 'radius': 0.10}


def _package_share() -> Path:
    try:
        return Path(get_package_share_directory('blueberry_sim_bringup'))
    except Exception:
        return Path(__file__).resolve().parents[1]


def _remove_gap(generator: WorldGenerator, world: ET.Element) -> tuple[set, list]:
    """Delete right-hand crop models in the 2 m degraded-perception gap."""
    root = world.find('world')
    rows = generator.fgen.rows
    centers = [float(row[:, 0].mean()) for row in rows]
    right_index = min(range(len(centers)), key=lambda i: abs(centers[i] - RIGHT_ROW_X))
    right_center = centers[right_index]
    removed = set()
    gt_rows = []
    with (generator.cache_folder / 'gt_map.csv').open(newline='') as handle:
        for index, entry in enumerate(csv.DictReader(handle)):
            x = float(entry['X'])
            y = float(entry['Y'])
            if (entry['kind'] == 'crop' and abs(x - right_center) < 0.12
                    and GAP_Y[0] <= y <= GAP_Y[1]):
                removed.add(f'maize_01_{index:04d}')
                continue
            gt_rows.append([entry['X'], entry['Y'], entry['kind']])

    for include in list(root.findall('include')):
        if include.findtext('name') in removed:
            root.remove(include)
    return removed, gt_rows


def _add_ground_plane(world: ET.Element) -> None:
    """Add a reliable flat collision plane beneath the very thin heightmap."""
    root = world.find('world')
    model = ET.Element('model', {'name': 'blueberry_flat_ground'})
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', {'name': 'ground_link'})
    collision = ET.SubElement(link, 'collision', {'name': 'ground_collision'})
    geometry = ET.SubElement(collision, 'geometry')
    plane = ET.SubElement(geometry, 'plane')
    ET.SubElement(plane, 'normal').text = '0 0 1'
    root.insert(0, model)


def _add_sensor_systems(world: ET.Element) -> None:
    """virtual_maize_field's template omits the Gazebo sensors system."""
    root = world.find('world')
    for plugin in root.findall('plugin'):
        if 'SceneBroadcaster' in (plugin.get('name') or ''):
            index = list(root).index(plugin) + 1
            sensors = ET.Element('plugin', {
                'name': 'ignition::gazebo::systems::Sensors',
                'filename': 'libignition-gazebo-sensors-system.so',
            })
            ET.SubElement(sensors, 'render_engine').text = 'ogre2'
            imu = ET.Element('plugin', {
                'name': 'ignition::gazebo::systems::Imu',
                'filename': 'libignition-gazebo-imu-system.so',
            })
            root.insert(index, sensors)
            root.insert(index + 1, imu)
            return
    raise RuntimeError('SceneBroadcaster plugin not found in generated world')


def _add_obstacle(world: ET.Element, specs=None) -> None:
    root = world.find('world')
    if specs is None:
        specs = (('protruding_branch', OBSTACLE),
                 ('lateral_branch', LATERAL_OBSTACLE))
    for model_name, spec in specs:
        model = ET.SubElement(root, 'model', {'name': model_name})
        ET.SubElement(model, 'pose').text = (
            f"{spec['x']} {spec['y']} {spec['z']} 0 0 0")
        link = ET.SubElement(model, 'link', {'name': f'{model_name}_link'})
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = '1.0'
        inertia = ET.SubElement(inertial, 'inertia')
        for tag, value in (('ixx', '0.01'), ('ixy', '0'), ('ixz', '0'),
                           ('iyy', '0.01'), ('iyz', '0'), ('izz', '0.01')):
            ET.SubElement(inertia, tag).text = value
        # gpu_lidar raycasts against the render scene, so a collision-only
        # model is invisible.  Keep visual and collision geometry identical.
        for name in ('visual', 'collision'):
            element = ET.SubElement(link, name, {'name': name})
            geometry = ET.SubElement(element, 'geometry')
            cylinder = ET.SubElement(geometry, 'cylinder')
            ET.SubElement(cylinder, 'radius').text = str(spec['radius'])
            ET.SubElement(cylinder, 'length').text = '0.60'


def _write_world(path: Path, tree: ET.ElementTree) -> None:
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


def write_test_worlds(worlds_dir: Path) -> None:
    """Write the bumper-contact variants used by the precheck acceptance cases."""
    base = Path(worlds_dir) / 'blueberry_rows.world'
    front = ET.parse(base)
    _add_obstacle(front.getroot(),
                  specs=(('front_contact', FRONT_CONTACT_OBSTACLE),))
    _write_world(Path(worlds_dir) / 'blueberry_rows_front_contact.world', front)
    rear = ET.parse(base)
    _add_obstacle(rear.getroot(),
                  specs=(('rear_contact', REAR_CONTACT_OBSTACLE),))
    _write_world(Path(worlds_dir) / 'blueberry_rows_rear_contact.world', rear)


def main() -> None:
    share = _package_share()
    worlds_dir = share / 'worlds'
    worlds_dir.mkdir(parents=True, exist_ok=True)
    config = share / 'config' / 'field_generation.yaml'
    generator = WorldGenerator.from_config_file(config)
    generator.generate()
    generator.clear_gazebo_cache()
    generator.save_gt_minimap()
    generator.save_gt_map()
    generator.generate_driving_pattern()

    generated_sdf = generator.cache_folder / 'generated.world'
    tree = ET.parse(generated_sdf)
    root = tree.getroot()
    _add_sensor_systems(root)
    _add_ground_plane(root)
    removed, gt_rows = _remove_gap(generator, root)

    heightmap = cv2.imread(str(generator.cache_folder /
                               'virtual_maize_field_heightmap.png'))
    cv2.imwrite(str(worlds_dir / 'virtual_maize_field_heightmap.png'), heightmap)
    for uri in root.iter('uri'):
        if 'virtual_maize_field_heightmap.png' in (uri.text or ''):
            uri.text = f'{worlds_dir}/{HEIGHTMAP_PLACEHOLDER}'
    base_world = worlds_dir / 'blueberry_rows.world'
    _write_world(base_world, tree)

    front_tree = ET.parse(base_world)
    _add_obstacle(front_tree.getroot(),
                  specs=(('protruding_branch', OBSTACLE),))
    _write_world(worlds_dir / 'blueberry_rows_front_obstacle.world', front_tree)

    obstacle_tree = ET.parse(base_world)
    _add_obstacle(obstacle_tree.getroot())
    _write_world(worlds_dir / 'blueberry_rows_obstacle.world', obstacle_tree)

    write_test_worlds(worlds_dir)

    with (worlds_dir / 'gt_map.csv').open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['X', 'Y', 'kind'])
        writer.writerows(gt_rows)
    shutil.copy(generator.cache_folder / 'driving_pattern.txt',
                worlds_dir / 'driving_pattern.txt')

    row_centers = [float(row[:, 0].mean()) for row in generator.fgen.rows]
    metadata = {
        'row_centers_x': row_centers,
        'field_y_range': [-7.5, 7.5],
        'bootstrap': {'x': 0.0, 'y': BOOTSTRAP_Y, 'yaw': 1.5707963267948966},
        'right_missing_gap': {'x': row_centers[2], 'y': list(GAP_Y)},
        'removed_crop_models': len(removed),
        'obstacle': OBSTACLE,
        'lateral_obstacle': LATERAL_OBSTACLE,
        'seed': generator.wd.seed,
    }
    (worlds_dir / 'field_structure.json').write_text(
        json.dumps(metadata, indent=2), encoding='utf-8')
    print(f'Generated {base_world} and {len(removed)} removed crop models')


if __name__ == '__main__':
    main()
