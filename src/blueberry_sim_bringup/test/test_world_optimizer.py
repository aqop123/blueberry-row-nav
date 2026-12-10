"""Tests for the cheap-world optimizer."""

import xml.etree.ElementTree as ET

from blueberry_sim_bringup.world_optimizer import optimize_world_text

WORLD = """<sdf version="1.8"><world name="w">
  <scene><shadows>true</shadows><sky><clouds/></sky></scene>
  <light name="sun"><cast_shadows>true</cast_shadows></light>
  <model name="heightmap"><link name="l"/></model>
  <model name="blueberry_flat_ground"><link name="l"/></model>
  <include><name>maize_01_0000</name></include>
  <include><name>nettle_0001</name></include>
  <include><name>unknown_weed_0001</name><static>true</static></include>
  <include><name>blueberry_flat_ground</name></include>
  <gui><plugin filename="GzScene3D"/><plugin filename="Other"/></gui>
</world></sdf>"""


def _optimized_plant_includes(text):
    world = ET.fromstring(text).find('world')
    return {include.findtext('name'): include
            for include in world.findall('include')}


def _assert_common_optimizations(world, summary):
    assert summary['heightmap_removed'] is True

    scene = world.find('scene')
    assert scene.findtext('shadows') == 'false'
    assert scene.find('sky').find('clouds') is None
    assert [plugin.get('filename')
            for plugin in world.find('gui').findall('plugin')] == ['GzScene3D']
    assert all(model.get('name') != 'heightmap'
               for model in world.findall('model'))

    ground = next(model for model in world.findall('model')
                  if model.get('name') == 'blueberry_flat_ground')
    assert ground.find('link/visual/geometry/plane') is not None


def test_optimize_world_text_keeps_plants_dynamic_by_default():
    text, summary = optimize_world_text(WORLD)
    world = ET.fromstring(text).find('world')
    _assert_common_optimizations(world, summary)

    includes = _optimized_plant_includes(text)
    assert includes['maize_01_0000'].findtext('static') == 'false'
    assert includes['nettle_0001'].findtext('static') == 'false'
    assert includes['unknown_weed_0001'].findtext('static') == 'false'
    assert includes['blueberry_flat_ground'].findtext('static') is None
    assert summary['static_plants'] == 0
    assert summary['dynamic_plants'] == 3


def test_optimize_world_text_can_make_plants_static():
    text, summary = optimize_world_text(WORLD, static_plants=True)
    world = ET.fromstring(text).find('world')
    _assert_common_optimizations(world, summary)

    includes = _optimized_plant_includes(text)
    assert includes['maize_01_0000'].findtext('static') == 'true'
    assert includes['nettle_0001'].findtext('static') == 'true'
    assert includes['unknown_weed_0001'].findtext('static') == 'true'
    assert includes['blueberry_flat_ground'].findtext('static') is None
    assert summary['static_plants'] == 3
    assert summary['dynamic_plants'] == 0
