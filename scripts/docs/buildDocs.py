#!/usr/bin/env python3
"""Build the offline documentation portal from Markdown; --check detects drift."""
import argparse
import json
import re
from html import escape, unescape
from pathlib import Path
from urllib.parse import quote, unquote
import markdown
from docsMath import prepare_math, restore_math

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'assets/docs'
# Source directories stay stable so existing Markdown links and page hashes survive.
SOURCE_GROUPS = ['learning', 'getting-started', 'navigation', 'slam-algorithms',
                 'perception-algorithms', 'planning-algorithms', 'control-algorithms',
                 'autoaim', 'autoaim-algorithms', 'guides', 'architecture', 'research', 'reference']
CHAPTERS = [('overview', '1. 项目总览', 'introduction'),
            ('getting-started', '2. 快速上手', 'quick_start'),
            ('navigation', '3. 导航', 'navigation_tutorial'),
            ('autoaim', '4. 自瞄', 'autoaim_overview'),
            ('foundations', '5. 建模与验证', 'modeling'),
            ('development', '6. 工程与开发参考', 'repository')]
# id, label, parent chapter; module groups are nested under their task.
GROUPS = [('overview', '项目总览', 'overview'),
          ('getting-started', '仿真与实车', 'getting-started'),
          ('navigation', '导航系统与模型', 'navigation'),
          ('slam-algorithms', '定位 / LIO 算法', 'navigation'),
          ('perception-algorithms', '环境感知算法', 'navigation'),
          ('planning-algorithms', '路径与轨迹规划算法', 'navigation'),
          ('control-algorithms', '底盘控制算法', 'navigation'),
          ('navigation-runtime', '导航运行与线程', 'navigation'),
          ('navigation-reference', '导航接口参考', 'navigation'),
          ('autoaim', '自瞄系统与模型', 'autoaim'),
          ('autoaim-algorithms', '检测、预测与云台算法', 'autoaim'),
          ('autoaim-integration', '云台接入与调试', 'autoaim'),
          ('autoaim-research', '自瞄研究记录', 'autoaim'),
          ('autoaim-reference', '自瞄接口参考', 'autoaim'),
          ('learning', '通用数学基础', 'foundations'),
          ('guides', '配置与工程规范', 'development'),
          ('architecture', '公共架构与数据链路', 'development'),
          ('integration', '集成与验证记录', 'development'),
          ('research', '论文与方案调研', 'development'),
          ('reference', '公共 API 参考', 'development')]
PAGE_GROUPS = {'INTRODUCTION': 'overview',
               'NAVIGATION_THREAD_TOPOLOGY': 'navigation-runtime',
               'NAVIGATION_INTEGRATION': 'navigation-runtime',
               'NAVIGATION_API': 'navigation-reference',
               'GIMBAL_CONTROL': 'autoaim-integration',
               'AUTO_AIM_API': 'autoaim-reference',
               'RECORDING_AND_PROFILING': 'getting-started',
               'INTEGRATION_20261218': 'integration',
               'IMPLEMENTATION_20261217': 'integration',
               'IMPLEMENTATION_20261203': 'integration',
               'THREAD_BUDGET_20261217': 'navigation-runtime',
               'HWSENTRYNAV_DYNAMIC_OBSTACLES_20261217': 'navigation-runtime',
               'AUTOAIM_BALLISTICS_20261217': 'autoaim-research',
               'AUTOAIM_LIDAR_ASSIST_20261217': 'autoaim-research',
               'AUTOAIM_20261130': 'autoaim-research',
               'DETECTOR_NORMALIZATION_AUDIT': 'autoaim-research',
               'ROBOMASTER_AUTO_AIM_OPENSOURCE': 'autoaim-research'}


ORDER = ['INTRODUCTION', 'MODELING', 'ALGORITHMS', 'VALIDATION',
         'NAVIGATION_TUTORIAL', 'NAVIGATION_OVERVIEW', 'NAVIGATION_FLOW', 'LOCALIZATION',
         'PERCEPTION', 'MAP_REPRESENTATIONS', 'PLANNING', 'GRID_ESDF_EGO', 'NEUPAN', 'MOTION_CONTROL',
         'AUTOAIM_OVERVIEW', 'VISION_GEOMETRY', 'TARGET_ESTIMATION', 'AIM_CONTROL',
         'QUICK_START', 'SIMULATION_QUICK_START', 'HARDWARE_QUICK_START', 'BUILD', 'POINTLIO_LIVE_TEST',
         'RECORDING_AND_PROFILING', 'INTEGRATION_20261218', 'IMPLEMENTATION_20261217',
         'IMPLEMENTATION_20261203', 'TUNING', 'CONFIGURATION', 'SLAM_DEBUGGING',
         'REPOSITORY', 'CODING_STANDARD', 'ARCHITECTURE', 'MODULE_CONTRACTS',
         'SENSOR_DATA_PIPELINE', 'DATA_COMMUNICATION_DESIGN',
         'API_MANUAL', 'NAVIGATION_API', 'AUTO_AIM_API',
         'POINT_LIO', 'FASTER_LIO', 'SUPER_LIO', 'PERSISTENT_VOXEL', 'HEIGHT_MAP', 'ROG_MAP',
         'M_DETECTOR', 'ESDF', 'DIJKSTRA', 'A_STAR', 'JPS', 'BSPLINE', 'MINCO', 'MPPI',
         'HYBRID_A_STAR', 'RRT', 'RRT_STAR', 'OMNI_PID', 'BASE_MPC', 'COLOR_DETECTOR',
         'ARMOR_NETWORK', 'PNP_IPPE', 'CONSTANT_VELOCITY', 'VEHICLE_EKF', 'OUTPOST_EKF',
         'RUNE_SMALL', 'RUNE_LARGE', 'GEOMETRIC_GIMBAL', 'GIMBAL_PID', 'GIMBAL_MPC',
         'GIMBAL_BALLISTIC']


def build(github_repository=None, github_ref='main'):
    paths = [p for group in SOURCE_GROUPS for p in (DOCS / group).glob('*.md')]
    group_for = lambda p: PAGE_GROUPS.get(p.stem, p.parent.name)
    paths.sort(key=lambda p: (next(i for i, g in enumerate(GROUPS) if g[0] == group_for(p)),
                             ORDER.index(p.stem) if p.stem in ORDER else 100, p.name))
    ids = {p.resolve(): p.stem.lower() for p in paths}
    pages, search = [], []
    for path in paths:
        source = path.read_text()
        renderer = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc', 'attr_list'])
        protected, formulas = prepare_math(source)
        body = restore_math(renderer.convert(protected), formulas)
        title = re.search(r'^# (.+)', source, re.M).group(1)
        page_id = ids[path.resolve()]

        def rewrite(match):
            attr, url = match.groups()
            if re.match(r'^[a-zA-Z]+:', url) or url.startswith('#'):
                return match.group(0)
            target, _, anchor = unescape(url).partition('#')
            resolved = (path.parent / unquote(target)).resolve()
            if resolved in ids:
                href = '#' + ids[resolved] + ('/' + anchor if anchor else '')
            elif (github_repository and resolved.exists()
                  and resolved.is_relative_to(ROOT) and not resolved.is_relative_to(DOCS)):
                relative = quote(resolved.relative_to(ROOT).as_posix())
                revision = quote(github_ref, safe="")
                if attr == 'src':
                    href = f'https://raw.githubusercontent.com/{github_repository}/{revision}/{relative}'
                else:
                    kind = 'tree' if resolved.is_dir() else 'blob'
                    href = f'https://github.com/{github_repository}/{kind}/{revision}/{relative}'
                if anchor:
                    href += '#' + anchor
            elif resolved.exists():
                import os
                href = os.path.relpath(resolved, DOCS) + ('#' + anchor if anchor else '')
            else:
                # Preserve evidence of missing historical attachments, without broken requests.
                return 'data-missing="' + escape(url, quote=True) + '"'
            return attr + '="' + escape(href, quote=True) + '"'
        body = re.sub(r'(href|src)="([^"]+)"', rewrite, body)
        pages.append(dict(id=page_id, title=title, group=group_for(path),
                          chapter=next(g[2] for g in GROUPS if g[0] == group_for(path)),
                          source=path.relative_to(DOCS).as_posix(), html=body, toc=renderer.toc))
        sections = re.split(r'<h[123] id="([^"]+)">(.*?)</h[123]>', body)
        for i in range(1, len(sections), 3):
            anchor, heading, content = sections[i:i+3]
            search_content = re.sub(r'<annotation\b.*?</annotation>', '', content, flags=re.S)
            plain = unescape(re.sub('<[^>]+>', ' ', search_content))
            heading = unescape(re.sub('<[^>]+>', '', heading))
            search.append(dict(page=page_id, title=title, heading=heading, anchor=anchor,
                               text=re.sub(r'\s+', ' ', plain).strip()))
    data = json.dumps(dict(pages=pages, search=search, groups=GROUPS, chapters=CHAPTERS, aliases={
        'navigation_modes': ['navigation_overview', 'navigation-modes'],
        'navigation_model': ['navigation_overview', 'navigation-model']}), ensure_ascii=False).replace('<', '\\u003c')
    shell = (DOCS / 'site/shell.html').read_text()
    return shell.replace('/*LOGO*/', (DOCS / 'site/logo.svg').read_text().strip()).replace('/*STYLE*/', (DOCS / 'site/style.css').read_text()).replace(
        '/*DATA*/', 'const DOCS=' + data + ';').replace('/*SCRIPT*/', (DOCS / 'site/app.js').read_text())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    output = DOCS / 'index.html'
    expected = build()
    if args.check:
        if not output.exists() or output.read_text() != expected:
            raise SystemExit('Documentation portal is stale; run python3 scripts/buildDocs.py')
        print('Documentation portal is current')
    else:
        output.write_text(expected)
        print(f'Built {output.relative_to(ROOT)} ({len(expected.encode()):,} bytes)')


if __name__ == '__main__':
    main()
