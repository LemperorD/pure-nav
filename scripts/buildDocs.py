#!/usr/bin/env python3
"""Build the offline documentation portal from Markdown; --check detects drift."""
import argparse
import json
import re
from html import escape, unescape
from pathlib import Path
from urllib.parse import unquote
import markdown

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / 'assets/docs'
GROUPS = [('learning', '入门与数学基础'), ('navigation', '导航原理'),
          ('slam-algorithms', '定位算法详解'), ('perception-algorithms', '感知算法详解'),
          ('planning-algorithms', '规划算法详解'), ('control-algorithms', '底盘控制算法详解'),
          ('autoaim', '自瞄原理'), ('autoaim-algorithms', '自瞄算法详解'),
          ('getting-started', '安装与首次运行'), ('guides', '配置与调试'),
          ('architecture', '系统架构'), ('research', '研究资料'), ('reference', 'API 参考')]
ORDER = ['INTRODUCTION', 'MODELING', 'ALGORITHMS', 'VALIDATION', 'NAVIGATION_OVERVIEW', 'LOCALIZATION',
         'MAP_REPRESENTATIONS', 'PERCEPTION', 'PLANNING', 'MOTION_CONTROL',
         'AUTOAIM_OVERVIEW', 'VISION_GEOMETRY', 'TARGET_ESTIMATION', 'AIM_CONTROL',
         'QUICK_START', 'BUILD', 'POINTLIO_LIVE_TEST', 'TUNING', 'CONFIGURATION',
         'REPOSITORY', 'CODING_STANDARD', 'API_MANUAL', 'NAVIGATION_API', 'AUTO_AIM_API',
         'POINT_LIO', 'FASTER_LIO', 'SUPER_LIO', 'PERSISTENT_VOXEL', 'HEIGHT_MAP', 'ROG_MAP',
         'M_DETECTOR', 'ESDF', 'DIJKSTRA', 'A_STAR', 'JPS', 'BSPLINE', 'HYBRID_A_STAR',
         'RRT', 'RRT_STAR', 'OMNI_PID', 'BASE_MPC', 'COLOR_DETECTOR', 'ARMOR_NETWORK',
         'PNP_IPPE', 'CONSTANT_VELOCITY', 'VEHICLE_EKF', 'OUTPOST_EKF', 'RUNE_SMALL',
         'RUNE_LARGE', 'GEOMETRIC_GIMBAL', 'GIMBAL_PID', 'GIMBAL_MPC']


def build():
    paths = [p for group, _ in GROUPS for p in (DOCS / group).glob('*.md')]
    paths.sort(key=lambda p: (next(i for i, g in enumerate(GROUPS) if g[0] == p.parent.name),
                             ORDER.index(p.stem) if p.stem in ORDER else 100, p.name))
    ids = {p.resolve(): p.stem.lower() for p in paths}
    pages, search = [], []
    for path in paths:
        source = path.read_text()
        renderer = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc'])
        body = renderer.convert(source)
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
            elif resolved.exists():
                import os
                href = os.path.relpath(resolved, DOCS) + ('#' + anchor if anchor else '')
            else:
                # Preserve evidence of missing historical attachments, without broken requests.
                return 'data-missing="' + escape(url, quote=True) + '"'
            return attr + '="' + escape(href, quote=True) + '"'
        body = re.sub(r'(href|src)="([^"]+)"', rewrite, body)
        pages.append(dict(id=page_id, title=title, group=path.parent.name,
                          source=path.relative_to(DOCS).as_posix(), html=body, toc=renderer.toc))
        sections = re.split(r'<h[123] id="([^"]+)">(.*?)</h[123]>', body)
        for i in range(1, len(sections), 3):
            anchor, heading, content = sections[i:i+3]
            plain = unescape(re.sub('<[^>]+>', ' ', content))
            heading = unescape(re.sub('<[^>]+>', '', heading))
            search.append(dict(page=page_id, title=title, heading=heading, anchor=anchor,
                               text=re.sub(r'\s+', ' ', plain).strip()))
    data = json.dumps(dict(pages=pages, search=search, groups=GROUPS), ensure_ascii=False).replace('<', '\\u003c')
    shell = (DOCS / 'site/shell.html').read_text()
    return shell.replace('/*STYLE*/', (DOCS / 'site/style.css').read_text()).replace(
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
