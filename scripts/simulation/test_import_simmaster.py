#!/usr/bin/env python3
"""Unit tests for importing and generating SimMaster MuJoCo arenas."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/simulation'))

import arena  # noqa: E402
import import_simmaster  # noqa: E402

REAL_SOURCE = Path('/tmp/SimMaster')
SYNTHETIC_ARENAS = import_simmaster.ARENAS


def _write_fixture(source: Path) -> None:
    """Create a minimal SimMaster-like checkout with all four arenas."""
    for name in SYNTHETIC_ARENAS:
        physics = source / 'assets/arenas' / name / 'physics'
        physics.mkdir(parents=True)
        include = ('  <include file="props.xml" />\n'
                   if name == 'rmuc2027_7v7' else '')
        (physics / 'mujoco.xml').write_text(
            '<?xml version="1.0" encoding="utf-8"?>\n'
            f'<mujoco model="simmaster_{name}">\n'
            '  <compiler angle="radian" autolimits="true" meshdir="meshes" />\n'
            '  <option timestep="0.002" gravity="0 0 -9.81" '
            'integrator="implicitfast" />\n'
            '  <worldbody>\n'
            '    <geom name="arena_floor" type="plane" size="0 0 0.1" />\n'
            '  </worldbody>\n'
            f'{include}'
            '</mujoco>\n',
            encoding='utf-8')
        if name == 'rmuc2027_7v7':
            (physics / 'props.xml').write_text(
                '<?xml version="1.0" encoding="utf-8"?>\n'
                '<mujoco model="rmuc2027_props">\n'
                '  <compiler angle="radian" autolimits="true" />\n'
                '  <worldbody>\n'
                '    <geom name="prop_marker" type="box" pos="10 10 0.1" '
                'size="0.1 0.1 0.1" />\n'
                '  </worldbody>\n'
                '</mujoco>\n',
                encoding='utf-8')


class SimMasterImportTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory(prefix='pure-nav-simmaster-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.source = self.root / 'SimMaster'
        _write_fixture(self.source)
        self.output = self.root / 'assets/simulation/mujoco'

    def test_import_all_arenas_and_manifest(self) -> None:
        for name in SYNTHETIC_ARENAS:
            result = import_simmaster.import_arena(
                name, self.source, self.output)
            dest = self.output / f'simmaster_{name}'
            self.assertEqual(result['destination'], str(dest.resolve()))
            self.assertTrue((dest / 'model.xml').is_file())
            manifest = json.loads((dest / 'manifest.json').read_text(
                encoding='utf-8'))
            self.assertEqual(manifest['arena'], name)
            self.assertEqual(manifest['world'], f'simmaster_{name}')
            self.assertEqual(manifest['source_repo'],
                             str(self.source.resolve()))
            self.assertTrue(manifest['commit'] is None)
            recorded = {entry['path']: entry for entry in manifest['files']}
            expected = {'model.xml'}
            if name == 'rmuc2027_7v7':
                expected.add('props.xml')
            self.assertEqual(set(recorded), expected)
            for relpath, entry in recorded.items():
                data = (dest / relpath).read_bytes()
                self.assertEqual(entry['sha256'],
                                 hashlib.sha256(data).hexdigest())
                self.assertEqual(entry['size'], len(data))

            tree = ET.parse(dest / 'model.xml')
            root = tree.getroot()
            option = root.find('option')
            self.assertIsNotNone(option)
            self.assertEqual(option.get('timestep'), '0.001')
            self.assertEqual(option.get('gravity'), '0 0 0')
            self.assertEqual(option.get('integrator'), 'implicitfast')
            compiler = root.find('compiler')
            self.assertIsNone(compiler.get('meshdir'))
            for include in root.iter('include'):
                target = (dest / include.get('file')).resolve()
                self.assertTrue(target.is_file())
                self.assertTrue(target.is_relative_to(dest.resolve()))
            if name == 'rmuc2027_7v7':
                self.assertEqual(
                    root.find('include').get('file'), 'props.xml')
            else:
                self.assertIsNone(root.find('include'))

    def test_dry_run_writes_nothing(self) -> None:
        result = import_simmaster.import_arena(
            'lab_flat', self.source, self.output, dry_run=True)
        self.assertTrue(result['dry_run'])
        self.assertFalse(self.output.exists())
        self.assertEqual([entry['path'] for entry in result['files']],
                         ['model.xml'])

    def test_arena_yaml_simmaster_fields(self) -> None:
        config = yaml.safe_load(
            (ROOT / 'config/simulation/arena.yaml').read_text(encoding='utf-8'))
        bounds = {
            'simmaster_rmuc2027_7v7': (13.94, 7.44),
            'simmaster_rmul2027_3v3': (5.96, 3.96),
            'simmaster_rmul2027_1v1': (2.46, 2.46),
            'simmaster_lab_flat': None,
        }
        for world, limit in bounds.items():
            field = config['fields'][world]
            self.assertIsNone(field['grid'])
            self.assertIsNone(field['mesh'])
            self.assertIsNone(field['outpost'])
            self.assertIsNone(field['rune'])
            self.assertGreater(field['clearance_m'], 0)
            self.assertEqual(len(field['spawn']), 6)
            self.assertEqual(len(field['goal']), 2)
            self.assertEqual(len(field['wide']), 6)
            self.assertGreaterEqual(len(field['patrols']), 1)
            self.assertNotEqual(field['spawn'][:2], field['goal'])
            if limit is not None:
                for x, y in [field['spawn'][:2], field['goal']] + [
                        patrol[:2] for patrol in field['patrols']]:
                    self.assertLessEqual(abs(x), limit[0])
                    self.assertLessEqual(abs(y), limit[1])

    def test_generate_mujoco_worlds(self) -> None:
        import_simmaster.import_arena(
            'lab_flat', self.source, self.output)
        import_simmaster.import_arena(
            'rmuc2027_7v7', self.source, self.output)
        assets_root = self.output.parent
        old_assets = arena.ASSETS
        arena.ASSETS = assets_root
        self.addCleanup(setattr, arena, 'ASSETS', old_assets)

        base_settings = yaml.safe_load(
            (ROOT / 'config/simulation/arena.yaml').read_text(encoding='utf-8'))
        expected_boxes = 3
        for world in ('simmaster_lab_flat', 'simmaster_rmuc2027_7v7'):
            settings = dict(base_settings)
            settings.update(backend='mujoco', world=world,
                            vehicle='lidar_chassis_robot', duck=False,
                            gate=False, blue_count=0, seed=27)
            directory = self.root / 'run' / world
            output = arena.generate(settings, directory, render=False,
                                    record=False)
            self.assertEqual(output, directory / 'simulation.yaml')

            root = ET.parse(output.with_suffix('.xml')).getroot()
            worldbody = root.find('worldbody')
            self.assertIsNotNone(worldbody)
            self.assertIsNotNone(
                worldbody.find("geom[@name='arena_floor']"))
            chassis = worldbody.find("body[@name='chassis']")
            self.assertIsNotNone(chassis)
            spawn = settings['fields'][world]['spawn']
            self.assertEqual(chassis.get('pos'),
                             ' '.join(map(str, spawn[:3])))
            inertial = chassis.find('inertial')
            self.assertEqual(inertial.get('mass'), '15')
            self.assertEqual(inertial.get('diaginertia'),
                             '0.093125 0.183125 0.234')
            self.assertIsNotNone(
                chassis.find("freejoint[@name='chassis_free']"))
            lidar = chassis.find("site[@name='lidar']")
            self.assertIsNotNone(lidar)
            self.assertTrue(lidar.get('pos'))
            geoms = chassis.findall('geom')
            self.assertEqual(len(geoms), expected_boxes)
            for geom in geoms:
                self.assertEqual(geom.get('type'), 'box')
                self.assertEqual(geom.get('contype'), '0')
                self.assertEqual(geom.get('conaffinity'), '0')

            includes = root.findall('include')
            if world == 'simmaster_rmuc2027_7v7':
                self.assertEqual(len(includes), 1)
                props = Path(includes[0].get('file'))
                self.assertTrue(props.is_absolute())
                self.assertEqual(
                    props,
                    (self.output / 'simmaster_rmuc2027_7v7' /
                     'props.xml').resolve())
                self.assertTrue(props.is_file())
            else:
                self.assertEqual(includes, [])

            config = yaml.safe_load(output.read_text(encoding='utf-8'))
            self.assertEqual(config['backend'], 'mujoco')
            self.assertEqual(config['world'], 'simulation.xml')
            self.assertEqual(config['lidar_mount'], 'chassis')
            self.assertAlmostEqual(config['base_height_m'], 0.079, places=6)
            arena_config = yaml.safe_load(
                (directory / 'arena.yaml').read_text(encoding='utf-8'))
            self.assertEqual(arena_config['scene'], 'simulation.xml')

    def test_generate_rejects_unsupported_mujoco_flags(self) -> None:
        import_simmaster.import_arena(
            'lab_flat', self.source, self.output)
        old_assets = arena.ASSETS
        arena.ASSETS = self.output.parent
        self.addCleanup(setattr, arena, 'ASSETS', old_assets)
        base = yaml.safe_load(
            (ROOT / 'config/simulation/arena.yaml').read_text(encoding='utf-8'))
        settings = dict(base)
        settings.update(backend='mujoco', world='simmaster_lab_flat',
                        vehicle='lidar_chassis_robot', duck=False,
                        gate=False, blue_count=0, seed=27)

        with self.assertRaises(ValueError):
            arena.generate(dict(settings, gate=True),
                           self.root / 'run' / 'gate')
        with self.assertRaises(ValueError):
            arena.generate(dict(settings), self.root / 'run' / 'record',
                           render=False, record=True)
        gimbal = dict(settings, vehicle='lidar_bigyaw_robot', duck=True)
        with self.assertRaises(ValueError):
            arena.generate(gimbal, self.root / 'run' / 'duck')


@unittest.skipUnless(
    (REAL_SOURCE / 'assets/arenas/rmuc2027_7v7/physics/mujoco.xml').is_file(),
    'SimMaster checkout not available at /tmp/SimMaster')
class RealSimMasterImportTest(unittest.TestCase):
    def test_import_real_simmaster(self) -> None:
        with tempfile.TemporaryDirectory(
                prefix='pure-nav-simmaster-real-') as temp:
            output = Path(temp) / 'mujoco'
            for name in SYNTHETIC_ARENAS:
                import_simmaster.import_arena(name, REAL_SOURCE, output)
                dest = output / f'simmaster_{name}'
                manifest = json.loads(
                    (dest / 'manifest.json').read_text(encoding='utf-8'))
                self.assertEqual(manifest['arena'], name)
                self.assertEqual(manifest['source_repo'],
                                 str(REAL_SOURCE.resolve()))
                files = {entry['path']: entry
                         for entry in manifest['files']}
                self.assertIn('model.xml', files)
                if name == 'rmuc2027_7v7':
                    self.assertIn('props.xml', files)
                for relpath, entry in files.items():
                    data = (dest / relpath).read_bytes()
                    self.assertEqual(entry['sha256'],
                                     hashlib.sha256(data).hexdigest())

                root = ET.parse(dest / 'model.xml').getroot()
                option = root.find('option')
                self.assertEqual(option.get('timestep'), '0.001')
                self.assertEqual(option.get('gravity'), '0 0 0')
                self.assertEqual(option.get('integrator'), 'implicitfast')
                compiler = root.find('compiler')
                if compiler is not None:
                    self.assertIsNone(compiler.get('meshdir'))
                includes = list(root.iter('include'))
                for include in includes:
                    target = (dest / include.get('file')).resolve()
                    self.assertTrue(target.is_file())
                    self.assertTrue(target.is_relative_to(dest.resolve()))
                if name == 'rmuc2027_7v7':
                    self.assertIn('props.xml',
                                  {inc.get('file') for inc in includes})
                    self.assertTrue((dest / 'props.xml').is_file())
                else:
                    self.assertEqual(includes, [])


if __name__ == '__main__':
    unittest.main()
