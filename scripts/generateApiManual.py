#!/usr/bin/env python3
"""合并全仓库 API 说明，更新精确声明、Python 签名和离线 HTML；--check 只校验。"""
import argparse
import ast
from html.parser import HTMLParser
from pathlib import Path
import re
from urllib.parse import unquote, urlsplit

from apiDocsCommon import ROOT, MARK, append_headers, render_html
from generateNavigationApi import HEADERS as NAV_HEADERS
from generateAutoAimApi import HEADERS as AIM_HEADERS

DOCS = ROOT / 'assets/docs/reference'
PARTS = DOCS / 'parts'
# 核心/工厂和已收录导航/自瞄头去重，补齐其余模块的可接入声明。
EXTRA_HEADERS = [
    'src/core/factory/driver_factory.hpp',
    'src/driver/include/driver_frequency.hpp',
    'src/driver/livox_driver/include/livox_driver/livox_types.hpp',
    'src/driver/livox_driver/include/livox_driver/livox_driver.hpp',
    'src/driver/livox_driver/include/livox_driver/blocking_queue.hpp',
    'src/driver/hik_driver/include/hik_driver/hik_driver.hpp',
    'src/driver/hik_driver/include/hik_driver/hik_shared_memory.hpp',
    'src/driver/serial_driver/include/serial_driver.hpp',
    'src/simulation/backends/gazebo_sim/robot_control.hpp',
    'src/simulation/backends/gazebo_sim/lidar_projection.hpp',
    'src/simulation/backends/gazebo_sim/scene_ray.hpp',
    'src/ui/visual/viewer.hpp',
    'src/test/test_driver/ui/driver_monitor.hpp',
    'src/test/test_driver/ui/camera_monitor.hpp',
    'src/common/config/yaml.hpp',
    'src/common/log/log.hpp',
    'src/common/recording/auto_recorder.hpp',
    'src/common/recording/mcap_writer.hpp',
    'src/common/geometry/frame_transforms.hpp',
    'src/common/ring_buffer/ring_buffer.hpp',
    'src/common/ring_buffer/shared_ring_buffer.hpp',
    'src/common/common_libs/include/filters.hpp',
    'src/common/bspline/include/bspline_optimizer/bspline_optimizer.hpp',
    'src/common/bspline/include/bspline_optimizer/basis_cache.hpp',
    'src/app/app_common/process_supervisor.hpp',
    'src/app/app_common/driver_config.hpp',
    'src/app/app_common/bounded_queue.hpp',
    'src/app/app_common/worker_group.hpp',
    'src/app/app_common/periodic_worker.hpp',
    'src/utils/calibration/imu_calibration/include/imu_calibration/calibrator.hpp',
]
PYTHON_SOURCES = [
    'src/ui/web/server.py',
    'src/ui/web/parameters.py',
    'src/ui/web/parameter_fields.py',
]


def narrative(source):
    return source.split(MARK)[0].split('## ', 1)[1]


def embed_reference(source, chapter, selected=None):
    """纳入专题正文并重新编号；略过旧精确附录，其声明在总附录去重。"""
    chunks = re.split(r'(?m)^## (\d+)\. (.+)\n', '## ' + narrative(source))
    output = []
    index = 0
    for i in range(1, len(chunks), 3):
        number, title, content = chunks[i:i + 3]
        if '精确声明附录' in title or (selected is not None and int(number) not in selected):
            continue
        index += 1
        # 专题通常只用二级标题，仍处理将来新增的三级/四级标题，避免越过章节层级。
        content = re.sub(r'(?m)^(#{3,5}) ', r'\1# ', content)
        content = re.sub(r'第\s*(\d+)\s*节',
                         lambda m: f'第 {chapter}.{m.group(1)} 节', content)
        output.append(f'### {chapter}.{index} {title}\n{content.rstrip()}\n')
    return '\n'.join(output)


def config_catalog():
    path = ROOT / 'src/ui/web/parameters.py'
    tree = ast.parse(path.read_text())
    configs = next(ast.literal_eval(n.value) for n in tree.body
                   if isinstance(n, ast.Assign)
                   and any(isinstance(t, ast.Name) and t.id == 'CONFIGS' for t in n.targets))
    lines = ['| ID | 名称 | 文件 | 原生校验 kind |', '|---|---|---|---|']
    for key, (title, filename, kind) in configs.items():
        lines.append(f'| `{key}` | {title} | [{filename}](../../../{filename}) | `{kind}` |')
    return '\n'.join(lines)


def python_appendix():
    output = ['\n## 14. Python 源码级接入符号\n',
              '以下从 AST 提取签名；不执行模块。HTTP 协议以第 8 章为准，Handler 的方法',
              '由标准库服务调度；以下签名列表不承诺所有方法均应由业务直接调用。\n']
    for filename in PYTHON_SOURCES:
        tree = ast.parse((ROOT / filename).read_text())
        output += [f'### {filename}\n', f'[查看源文件](../../../{filename})\n', '```python']
        for node in tree.body:
            if isinstance(node, ast.ClassDef):
                bases = ', '.join(ast.unparse(base) for base in node.bases)
                output.append(f'class {node.name}({bases}):' if bases else f'class {node.name}:')
                members = [n for n in node.body if isinstance(n, ast.FunctionDef)
                           and (not n.name.startswith('_') or n.name == '__init__')]
                if not members:
                    output.append('    pass')
                for function in members:
                    output.append(f'    def {function.name}({ast.unparse(function.args)}): ...')
            elif isinstance(node, ast.FunctionDef) and not node.name.startswith('_'):
                output.append(f'def {node.name}({ast.unparse(node.args)}): ...')
        output += ['```\n']
    return '\n'.join(output)


def build_outputs():
    nav_path, aim_path = DOCS / 'NAVIGATION_API.md', DOCS / 'AUTO_AIM_API.md'
    nav = append_headers(nav_path.read_text(), NAV_HEADERS)
    aim = append_headers(aim_path.read_text(), AIM_HEADERS)
    parts = [(PARTS / name).read_text().rstrip() for name in
             ('00_overview.md', '10_core.md', '20_drivers.md')]
    parts += ['## 4. 导航 API\n\n本章纳入原导航手册的主体；Web 与仿真详见第 8、6 章。\n\n'
              + embed_reference(nav, 4, set(range(1, 9)) | {11})]
    parts += ['## 5. 自瞄 API\n\n本章与重写后的专题手册共用正文，按当前产品和实现边界整理。\n\n'
              + embed_reference(aim, 5)]
    parts += [(PARTS / name).read_text().rstrip() for name in
              ('50_simulation.md', '60_visualization.md', '70_web.md', '80_common.md',
               '90_processes.md', '95_cli.md', '99_maintenance.md')]
    source = '\n\n'.join(parts).replace('<!-- CONFIG_CATALOG -->', config_catalog()) + '\n'
    headers = list(dict.fromkeys(NAV_HEADERS + AIM_HEADERS + EXTRA_HEADERS))
    manual = append_headers(source, headers) + python_appendix()
    sources = {
        nav_path: (nav, 'Pure Nav · 导航 API 参考'),
        aim_path: (aim, 'Pure Nav · 自瞄 API 参考'),
        DOCS / 'API_MANUAL.md': (manual, 'Pure Nav · 全仓库 API 手册'),
    }
    outputs = {}
    for path, (content, title) in sources.items():
        outputs[path] = content
        outputs[path.with_suffix('.html')] = render_html(content, path.name, title)
    return outputs, headers


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids, self.links, self.duplicates = set(), [], []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if 'id' in attrs:
            if attrs['id'] in self.ids:
                self.duplicates.append(attrs['id'])
            self.ids.add(attrs['id'])
        if tag == 'a' and 'href' in attrs:
            self.links.append(attrs['href'])


def validate_links(outputs):
    errors = []
    parsed = {}
    for path, content in outputs.items():
        if path.suffix == '.html':
            document = Links()
            document.feed(content)
            parsed[path] = document
            errors += [f'{path.name}: duplicate id {value}' for value in document.duplicates]
    for path, document in parsed.items():
        for href in document.links:
            link = urlsplit(href)
            if link.scheme or link.netloc:
                continue
            target = (path.parent / unquote(link.path)).resolve() if link.path else path
            if target not in outputs and not target.is_file():
                errors.append(f'{path.name}: missing {href}')
            elif link.fragment and target in parsed and unquote(link.fragment) not in parsed[target].ids:
                errors.append(f'{path.name}: missing anchor {href}')
    if errors:
        raise ValueError('\n'.join(errors))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='检查生成结果和本地链接，不改文件')
    args = parser.parse_args()
    outputs, headers = build_outputs()
    validate_links(outputs)
    if args.check:
        changed = [str(path.relative_to(ROOT)) for path, content in outputs.items()
                   if not path.exists() or path.read_text() != content]
        if changed:
            raise SystemExit('API 生成物需要更新:\n' + '\n'.join(changed))
        print(f'API docs verified: {len(headers)} unique headers, {len(outputs)} outputs, local links/anchors valid')
    else:
        for path, content in outputs.items():
            path.write_text(content)
        print(f'Generated API manual and references: {len(headers)} unique headers, {len(outputs)} outputs')


if __name__ == '__main__':
    main()
