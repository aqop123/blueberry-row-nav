"""Cheap-world post-processing for the Gazebo row simulation.

The generated world is visually nice but expensive to render: a textured
heightmap with normal maps, animated clouds and shadow maps.  This module
strips the parts that are not needed for row navigation while keeping every
plant model and the flat ground collision.  Plants are dynamic by default so
the robot can push through them; callers may explicitly keep them static to
save physics time.

The transformation is intentionally done on the world file at launch time so
it also applies to newly generated worlds and to the obstacle variant.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

# Models that are decorative plants.  They stay in the world and are dynamic
# by default; making them static removes hundreds of rigid bodies from the
# physics update when that trade-off is desired.
PLANT_PREFIXES = ('maize_', 'nettle_', 'unknown_weed_')

GROUND_MODEL = 'blueberry_flat_ground'
GROUND_VISUAL_SIZE = 25.0
GROUND_COLOR = '0.42 0.38 0.26 1'

# GUI plugins that are actually useful while running the navigation test.
KEPT_GUI_PLUGINS = ('GzScene3D', 'WorldControl')


def _ensure(parent: ET.Element, tag: str, text: str | None = None) -> ET.Element:
    element = parent.find(tag)
    if element is None:
        element = ET.SubElement(parent, tag)
    if text is not None:
        element.text = text
    return element


def _remove_shadows(world: ET.Element) -> None:
    scene = world.find('scene')
    if scene is not None:
        _ensure(scene, 'shadows', 'false')
    for light in world.findall('light'):
        _ensure(light, 'cast_shadows', 'false')


def _remove_clouds(world: ET.Element) -> None:
    scene = world.find('scene')
    if scene is None:
        return
    sky = scene.find('sky')
    if sky is None:
        return
    clouds = sky.find('clouds')
    if clouds is not None:
        sky.remove(clouds)


def _trim_gui(world: ET.Element) -> None:
    gui = world.find('gui')
    if gui is None:
        return
    for plugin in list(gui.findall('plugin')):
        if plugin.get('filename') not in KEPT_GUI_PLUGINS:
            gui.remove(plugin)


def _find_ground(world: ET.Element) -> ET.Element | None:
    for model in world.findall('model'):
        if model.get('name') == GROUND_MODEL:
            return model
    return None


def _replace_heightmap(world: ET.Element) -> bool:
    """Drop the heightmap and draw a single flat plane instead.

    The generated heightmap only spans about 1.5 mm, so it is visually and
    physically indistinguishable from a plane, but it costs a large collision
    heightmap and three blended terrain textures.
    """
    heightmaps = [model for model in world.findall('model')
                  if model.get('name') == 'heightmap']
    if not heightmaps:
        return False
    ground = _find_ground(world)
    if ground is None:
        return False

    for model in heightmaps:
        world.remove(model)

    link = ground.find('link')
    if link is None:
        link = ET.SubElement(ground, 'link', {'name': 'ground_link'})
    if link.find('visual') is not None:
        return True

    visual = ET.SubElement(link, 'visual', {'name': 'ground_visual'})
    geometry = ET.SubElement(visual, 'geometry')
    plane = ET.SubElement(geometry, 'plane')
    ET.SubElement(plane, 'normal').text = '0 0 1'
    ET.SubElement(plane, 'size').text = f'{GROUND_VISUAL_SIZE} {GROUND_VISUAL_SIZE}'
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = GROUND_COLOR
    ET.SubElement(material, 'diffuse').text = GROUND_COLOR
    ET.SubElement(material, 'specular').text = '0 0 0 1'
    return True


def _set_plants_static(world: ET.Element, static: bool) -> int:
    count = 0
    value = 'true' if static else 'false'
    for include in world.findall('include'):
        name = include.findtext('name') or ''
        if not name.startswith(PLANT_PREFIXES):
            continue
        _ensure(include, 'static', value)
        count += 1
    return count


def optimize_world(root: ET.Element,
                   static_plants: bool = False) -> dict[str, int | bool]:
    """Apply all cheap-world tweaks in place and return a short summary."""
    world = root.find('world') if root.tag != 'world' else root
    if world is None:
        return {
            'heightmap_removed': False,
            'static_plants': 0,
            'dynamic_plants': 0,
        }
    _remove_shadows(world)
    _remove_clouds(world)
    _trim_gui(world)
    heightmap_removed = _replace_heightmap(world)
    plant_count = _set_plants_static(world, static_plants)
    return {
        'heightmap_removed': heightmap_removed,
        'static_plants': plant_count if static_plants else 0,
        'dynamic_plants': 0 if static_plants else plant_count,
    }


def optimize_world_text(world_text: str,
                        static_plants: bool = False
                        ) -> tuple[str, dict[str, int | bool]]:
    """Parse, optimize and re-serialize an SDF world document."""
    root = ET.fromstring(world_text)
    summary = optimize_world(root, static_plants=static_plants)
    ET.indent(root, space='  ')
    return (ET.tostring(root, encoding='unicode', xml_declaration=True), summary)
