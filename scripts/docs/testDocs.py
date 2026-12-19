#!/usr/bin/env python3
"""Check documentation structure and offline/Pages link behavior."""
import json
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from buildDocs import DOCS, ROOT, build


def portal_data(html):
    return json.JSONDecoder().raw_decode(html.split('const DOCS=', 1)[1])[0]


class DocumentationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.offline = portal_data(build())
        cls.online = portal_data(build('example/project', 'test-revision'))

    def test_algorithm_reading_order(self):
        paths = list(DOCS.glob('*-algorithms/*.md'))
        # MPPI documents a reproducible simulation experiment with its own structure.
        paths.remove(DOCS / 'planning-algorithms/MPPI.md')
        self.assertEqual(len(paths), 29)
        for path in paths:
            with self.subTest(page=path.name):
                source = path.read_text()
                sections = ['## 先读来源：论文与实现关系', '## 参数概要',
                            '### 概括性的调参顺序', '## 输入输出的数学合同',
                            '### 参数怎样进入计算']
                offsets = [source.index(section) for section in sections]
                self.assertEqual(offsets, sorted(offsets))
                self.assertIn('https://', source[offsets[0]:offsets[1]])
                self.assertIn('| 输入 |', source)
                self.assertIn('| 输出 |', source)

    def test_mppi_reproduction(self):
        source = (DOCS / 'planning-algorithms/MPPI.md').read_text()
        sections = ['## 每帧如何求解', '## 复现', '## Gazebo Sim 实测']
        offsets = [source.index(section) for section in sections]
        self.assertEqual(offsets, sorted(offsets))
        commands = source[offsets[1]:offsets[2]]
        self.assertIn('source scripts/simulation/guganavResources.sh', commands)
        self.assertIn('python3 scripts/experiments/neupan_replay/benchmark.py', commands)

    def test_documented_script_paths(self):
        for page in DOCS.rglob('*.md'):
            for script in re.findall(r'\bscripts/[\w./-]+\.(?:py|sh)\b', page.read_text()):
                with self.subTest(page=page.name, script=script):
                    self.assertTrue((ROOT / script).is_file())

    def test_pages_and_search(self):
        pages = {p['id']: p for p in self.offline['pages']}
        for name in ['module_contracts', 'publishing', 'point_lio', 'gimbal_mpc',
                     'grid_esdf_ego', 'minco']:
            self.assertIn(name, pages)
            self.assertTrue(any(s['page'] == name for s in self.offline['search']))
        self.assertIn('上游原名', pages['point_lio']['html'])

    def test_source_links_and_local_assets(self):
        offline = {p['id']: p for p in self.offline['pages']}
        online = {p['id']: p for p in self.online['pages']}
        self.assertIn('../../src/', offline['point_lio']['html'])
        self.assertIn('https://github.com/example/project/blob/test-revision/src/',
                      online['point_lio']['html'])
        self.assertIn('https://github.com/example/project/tree/test-revision/src/',
                      online['point_lio']['html'])
        self.assertIn('research/papers/point-lio.pdf', online['point_lio']['html'])
        self.assertIn('href="#module_contracts"', online['point_lio']['html'])
        for page in online.values():
            self.assertFalse(re.search(r'(?:href|src)="(?:\.\./)+', page['html']), page['id'])

    def test_packaged_site(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'site'
            subprocess.run([sys.executable, str(Path(__file__).with_name('prepareDocsSite.py')),
                            '--repository', 'example/project', '--ref', 'test-revision',
                            '--output', str(output)], check=True, capture_output=True)
            self.assertTrue((output / '.nojekyll').exists())
            self.assertTrue((output / 'research/papers/point-lio.pdf').exists())
            self.assertEqual(portal_data((output / 'index.html').read_text()), self.online)


if __name__ == '__main__':
    unittest.main()
