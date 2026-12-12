import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest


PACKAGE_DIR = Path(__file__).resolve().parents[1]
WORLDS = PACKAGE_DIR / 'worlds'


def test_exports_one_model_search_root():
    manifest = ET.parse(PACKAGE_DIR / 'package.xml')
    exports = [entry.attrib['gazebo_model_path']
               for entry in manifest.findall('./export/gazebo_ros')]
    assert exports == ['${prefix}/worlds']


def test_world_entries_live_directly_in_their_scene_directory():
    entries = {path.relative_to(WORLDS).as_posix() for path in WORLDS.rglob('*.world')}
    assert {'indoor/indoor.world', 'building/building.world',
            'dynamic_world/dynamic_world.world', 'factory/factory.world',
            'experiment_rooms/room1.world', 'experiment_rooms/room2_dynamic.world',
            'hospital/hospital.world'} <= entries
    assert all(len(Path(entry).parts) == 2 for entry in entries)


def test_model_manifests_point_to_existing_sdf_files():
    configs = sorted(WORLDS.rglob('model.config'))
    assert configs
    for config in configs:
        versions = ET.parse(config).findall('sdf')
        assert versions, config
        for version in versions:
            assert (config.parent / version.text.strip()).is_file(), config


def parse_world(path):
    result = subprocess.run(['gz', 'sdf', '-p', str(path)], capture_output=True, text=True,
                            env=dict(os.environ, GAZEBO_MODEL_PATH=str(WORLDS),
                                     GAZEBO_MODEL_DATABASE_URI=''), timeout=15)
    assert result.returncode == 0 and 'Error' not in result.stderr, result.stderr
    return ET.fromstring(result.stdout)


@pytest.mark.parametrize('world', ['indoor/indoor.world', 'experiment_rooms/room2_dynamic.world'])
def test_bundled_world_resolves_with_only_the_exported_root(world):
    assert parse_world(WORLDS / world).find('world') is not None


def test_office_world_contains_only_static_models():
    entry = WORLDS / 'office/service.world'
    if not entry.is_file():
        pytest.skip('Office world requires unpacked local assets')
    world = parse_world(entry).find('world')
    models = list(world.iter('model'))
    dynamic_models = [model.get('name') for model in models
                      if model.findtext('static') not in ('1', 'true')]
    assert not dynamic_models, dynamic_models
    assert all(model.get('name') != 'turtlebot3_waffle_pi' for model in models)
    assert not world.findall('.//actor')


def test_office_uses_one_millisecond_physics_steps():
    entry = WORLDS / 'office/service.world'
    if not entry.is_file():
        pytest.skip('Office world requires unpacked local assets')
    physics = parse_world(entry).find('world/physics')
    assert float(physics.findtext('max_step_size')) == pytest.approx(0.001)
    assert float(physics.findtext('real_time_update_rate')) == pytest.approx(1000.0)


@pytest.mark.parametrize('world', ['building/building.world', 'factory/factory.world',
                                   'office/service.world'])
def test_world_model_resources_exist(world):
    entry = WORLDS / world
    if world == 'office/service.world' and not entry.is_file():
        pytest.skip('Office world requires unpacked local assets')
    roots = (WORLDS, Path('/usr/share/gazebo-11/models'))
    missing = {uri for element in parse_world(entry).iter('uri')
               if (uri := element.text.strip()).startswith('model://')
               and not any((root / uri[8:]).exists() for root in roots)}
    assert not missing, sorted(missing)


@pytest.mark.parametrize('model', ['dynamic_obstacle', 'exp_empty_rooms'])
def test_gazebo_resolves_nested_models_from_the_worlds_root(tmp_path, model):
    entry = tmp_path / 'nested.world'
    entry.write_text(f'''<sdf version="1.6"><world name="test"><include>
        <uri>model://experiment_rooms/models/{model}</uri>
        </include></world></sdf>''')
    assert parse_world(entry).find('world/model') is not None
