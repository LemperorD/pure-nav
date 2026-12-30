#!/usr/bin/env python3
"""Verify discovery, include expansion, generation and UC rotating targets."""
from __future__ import annotations

from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))

import armor_materials  # noqa: E402
import prepareGuganavSimulation as prepare  # noqa: E402
import rotating_targets  # noqa: E402
import world_catalog  # noqa: E402

EXPECTED = {'rmul_2026', 'rmuc_2026', 'rmuc2027_official', 'rmuc2027_mjarena'}


def main():
    robots = ROOT / 'assets/simulation/robots'
    assert {p.stem for p in robots.glob('*.sdf')} == {
        'lidar_chassis_robot', 'lidar_bigyaw_robot'}
    for path in robots.glob('*.sdf'):
        model = ET.parse(path).find('model')
        for i in range(4):
            armor = model.find(f"link[@name='armor_{i}']")
            bars = [v for v in armor.findall('visual') if 'light_bar' in v.get('name', '')]
            assert [v.get('name') for v in bars] == ['light_bar_visual'], (path, i)
            assert bars[0].findtext('geometry/mesh/uri').endswith('/small_armor_light_bar.dae')
    specs = world_catalog.discover_worlds(ROOT)
    available = {'rmul_2026', 'rmuc_2026'}
    if (world_catalog.WORLDS / 'rmuc2027_official.sdf').exists():
        available.add('rmuc2027_official')
    if (world_catalog.WORLDS / 'rmuc2027_mjarena.sdf').exists():
        available.add('rmuc2027_mjarena')
    assert set(specs) == available, sorted(specs)
    for pattern in ('maps/*.yaml', 'maps/*.pgm', 'pointclouds/*.pcd.gz'):
        assert {p.name.split('.')[0] for p in world_catalog.ASSETS.glob(pattern)} == {
            'rmul_2026', 'rmuc_2026'}, pattern
    for name, spec in specs.items():
        assert spec.source.is_file(), spec
        world = world_catalog.load_world(spec)
        assert world.tag == 'world', name
        normalized = world_catalog.normalize_world(world, spec)
        assert normalized.find('scene/ambient') is not None, name
        assert normalized.find('physics/max_step_size').text == '0.001'
        assert any(p.get('name') == 'gz::sim::systems::Sensors'
                   for p in normalized.findall('plugin')), name
        # No leftover include elements anywhere after recursive expansion.
        assert normalized.find('.//include') is None, name

    anchors = yaml.safe_load(
        (ROOT / 'assets/simulation/reference/vision_anchors.yaml').read_text())
    assert set(anchors['worlds']) == EXPECTED
    for name in EXPECTED:
        for team in ('red', 'blue'):
            block = anchors['worlds'][name][team]
            for key in ('ego', 'enemy', 'outpost', 'rune'):
                assert len(block[key]) == 6, (name, team, key)
            assert block['source'], (name, team)
    non_empty_ego = {tuple(anchors['worlds'][name]['red']['ego'])
                     for name in ('rmul_2026', 'rmuc_2026', 'rmuc2027_official')}
    assert len(non_empty_ego) == 3

    # Official static outpost armor replacement and base armor retention.
    if 'rmuc2027_official' in specs:
        assert len(specs['rmuc2027_official'].replace_models) == 6

    with tempfile.TemporaryDirectory(prefix='pure-nav-world-catalog-') as temp:
        directory = Path(temp)
        for name in sorted(specs):
            for team in ('red', 'blue'):
                output = prepare.prepare(
                    name, 'lidar_chassis_robot', team,
                    directory / f'{name}_{team}.yaml')
                config = yaml.safe_load(output.read_text())
                assert config['backend'] == 'gazebosim'
                root = ET.parse(output.with_suffix('.sdf')).getroot()
                world = root.find('world')
                assert world is not None
                assert world.find('scene/ambient').text is not None
                model = world.find(f"model[@name='{team}_standard_robot1']")
                assert model is not None
                # Team light bar material and official sticker references.
                emissive = [v.findtext('material/emissive')
                            for v in model.findall('.//visual')
                            if 'light_bar' in v.get('name', '')]
                assert emissive and all(emissive), (name, team)
                expected_emissive = armor_materials.TEAM_MATERIALS[team][
                    'emissive']
                assert all(value == expected_emissive
                           for value in emissive), (name, team)
                armor_materials.validate_sticker_references(model,
                                                            prepare.ASSETS)
                assert model.find(".//visual[@name='autoaim_calibration_armor']"
                                  ) is None
                assert model.find('.//sensor[@name="front_industrial_camera"]'
                                  ) is not None
                assert world.find(".//visual[@name='autoaim_calibration_armor']"
                                  ) is None

        # Verify UC arenas mount rotating outposts (and dual runes where enabled).
        for uc_world in sorted(set(specs) - {'rmul_2026'}):
            uc_cfg = prepare.prepare(
                uc_world, 'lidar_chassis_robot', 'red',
                directory / f'{uc_world}_rotors.yaml')
            world = ET.parse(uc_cfg.with_suffix('.sdf')).getroot().find('world')
            names = {model.get('name') for model in world.findall('model')}
            if uc_world == 'rmuc2027_mjarena':
                expected_rotors = {'pn_outpost_red', 'pn_outpost_blue'}
            else:
                expected_rotors = {
                    'pn_outpost_red', 'pn_outpost_blue',
                    'pn_rune_red', 'pn_rune_blue',
                }
            assert expected_rotors.issubset(names), (uc_world, sorted(names))
            if uc_world != 'rmuc2027_mjarena':
                assert 'pn_rune_pylon' in names
            config = yaml.safe_load(uc_cfg.read_text())
            rotor_models = {r['model_name'] for r in config['rotors']}
            assert rotor_models == expected_rotors, (uc_world, rotor_models)
            for name in expected_rotors:
                model = world.find(f"model[@name='{name}']")
                spin = model.find("joint[@name='spin_joint']")
                assert spin.get('type') == 'revolute'
                assert spin.findtext('parent') == 'stator'
                assert spin.findtext('child') == 'rotor'
                assert spin.findtext('axis/xyz') == (
                    '0 0 1' if 'outpost' in name else '1 0 0')
            if uc_world == 'rmuc2027_mjarena':
                for side in ('red', 'blue'):
                    post = world.find(f"model[@name='pn_outpost_{side}']")
                    rotor_link = post.find("link[@name='rotor']")
                    assert len(rotor_link.findall('visual')) >= 1
                    assert len(post.findall("link/visual[@name='sticker_visual']")) == 3
            if uc_world == 'rmuc2027_official':
                assert not any('outpost_armor_' in n for n in names)
                # Base armors stay in the official arena.
                assert sum('base_armor_' in n for n in names) == 6
                field_model = world.find("model[@name='rmuc2027_official']")
                link_names = {link.get('name') for link in field_model.findall('link')}
                assert not (link_names & rotating_targets.OFFICIAL_STATIC_OUTPOST_LINKS)
                assert not (link_names & rotating_targets.OFFICIAL_STATIC_RUNE_LINKS)

                for side in ('red', 'blue'):
                    post = world.find(f"model[@name='pn_outpost_{side}']")
                    assert len(post.findall("link/visual[@name='sticker']")) == 3
                    assert len(post.findall("link/visual[@name='light_1']")) == 3

        if 'rmuc2027_official' in specs:
            reverse = prepare.prepare(
                'rmuc2027_official', 'lidar_bigyaw_robot', 'blue',
                directory / 'reverse.yaml', outpost=False,
                rune_mode='large', rune_direction=-1)
            rotors = yaml.safe_load(reverse.read_text())['rotors']
            assert len(rotors) == 2
            assert all(r['mode'] == 'rune_large' and r['direction'] == -1
                       for r in rotors)
            world = ET.parse(reverse.with_suffix('.sdf')).find('world')
            assert sum('outpost_armor_' in m.get('name')
                       for m in world.findall('model')) == 6

        explicit = prepare.prepare(
            'rmul_2026', 'lidar_chassis_robot', 'blue',
            directory / 'calibration.yaml', target_robot=True,
            calibration_plate=True)
        world = ET.parse(explicit.with_suffix('.sdf')).getroot().find('world')
        plate = world.find(".//visual[@name='autoaim_calibration_armor']")
        assert plate is not None
        target = world.find("model[@name='autoaim_target_robot']")
        assert target is not None
        target_emissive = [v.findtext('material/emissive')
                           for v in target.findall('.//visual')
                           if 'light_bar' in v.get('name', '')]
        assert target_emissive and all(
            value == armor_materials.TEAM_MATERIALS['red']['emissive']
            for value in target_emissive)

        # Default target robot has no calibration plate.
        plain = prepare.prepare(
            'rmul_2026', 'lidar_chassis_robot', 'red',
            directory / 'plain_target.yaml', target_robot=True)
        world = ET.parse(plain.with_suffix('.sdf')).getroot().find('world')
        assert world.find(".//visual[@name='autoaim_calibration_armor']") is None

        # Idempotent team material application and large_num2 avoidance.
        for name in prepare.ROBOT_NAMES:
            model = ET.parse(
                prepare.ROBOTS / f'{name}.sdf').getroot().find('model')
            before = ET.tostring(model)
            armor_materials.apply_team(model, 'blue', prepare._role(name))
            once = ET.tostring(model)
            armor_materials.apply_team(model, 'blue', prepare._role(name))
            assert ET.tostring(model) == once, name
            assert b'large_num2.png' not in once
            assert before != once
        uri = armor_materials.resolve_sticker(
            'rm21', 'large', 'hero', 2, prepare.ASSETS)
        assert 'large_num2.png' not in uri
        assert (prepare.ASSETS / 'models' /
                uri.removeprefix('model://')).is_file()

    print(f'world_catalog: {len(specs)} official worlds verified; '
          'UC dual rotating outposts and dual rotating runes verified.')


if __name__ == '__main__':
    main()
