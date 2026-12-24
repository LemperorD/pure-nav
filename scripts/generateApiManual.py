#!/usr/bin/env python3
"""合并全仓库 API 说明，更新精确声明、Python 签名和离线 HTML；--check 只校验。"""
import argparse
import ast
from html import escape
from html.parser import HTMLParser
from pathlib import Path
import re
from urllib.parse import unquote, urlsplit

import markdown

ROOT = Path(__file__).resolve().parents[1]
MARK = '<!-- API_HEADERS_BEGIN -->'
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

CSS = '''
:root{font-family:system-ui,"Noto Sans SC",sans-serif;color:#203447;background:#edf2f5;line-height:1.75;scroll-behavior:smooth}
*{box-sizing:border-box}body{margin:0}header{position:sticky;top:0;z-index:5;background:#102c40;color:#fff;padding:12px 24px;display:flex;gap:16px;align-items:center;flex-wrap:wrap}header strong{letter-spacing:.08em}header a{color:#9de3d0}header input{font:inherit;max-width:420px;flex:1;min-width:180px;border:0;border-radius:5px;padding:7px 12px}button{font:inherit;border:1px solid #879dab;background:transparent;color:inherit;border-radius:4px;padding:4px 10px;cursor:pointer}#results{font-size:.82rem;color:#d0e3eb}#layout{max-width:1600px;margin:auto;display:grid;grid-template-columns:280px minmax(0,1fr)}aside{position:sticky;top:76px;align-self:start;max-height:calc(100vh - 90px);overflow:auto;padding:24px 18px;font-size:.84rem}aside ol{padding-left:19px}aside li{margin:7px 0}aside a{text-decoration:none}aside a:hover{text-decoration:underline}main{min-width:0;background:white;padding:32px 48px 64px}h1,h2,h3,h4{line-height:1.45;scroll-margin-top:100px}h1{font-size:2rem}h2{margin-top:52px;border-top:1px solid #cfdae3;padding-top:28px}h3{margin-top:30px;overflow-wrap:anywhere}a{color:#087e88}pre{background:#102536;color:#e0eaf0;padding:20px;overflow:auto;border-radius:6px;font-size:.84rem;line-height:1.65}code{font-family:ui-monospace,SFMono-Regular,Consolas,monospace}p code,td code,li code{background:#edf2f5;padding:1px 4px;overflow-wrap:anywhere}table{border-collapse:collapse;width:100%;font-size:.9rem;display:block;overflow:auto;margin:20px 0}td,th{padding:9px 12px;border:1px solid #ccd8e3;text-align:left;vertical-align:top}th{background:#e7f3f2}tbody tr:nth-child(even){background:#f7f9fb}blockquote{margin:20px 0;border-left:4px solid #168e87;background:#eff8f6;padding:8px 18px}mark{background:#ffe49a;color:#1a2e3b}.active-match{outline:2px solid #b55a00}footer{padding:28px;text-align:center;color:#526775;font-size:.85rem}.menu-toggle{display:none}@media(max-width:1000px){#layout{grid-template-columns:220px minmax(0,1fr)}main{padding:24px}}@media(max-width:750px){#layout{display:block}aside{position:static;max-height:none;display:none}body.show-menu aside{display:block}.menu-toggle{display:inline}header{padding:10px 16px;gap:8px}header input{max-width:none}main{padding:18px}h1{font-size:1.65rem}h2,h3{scroll-margin-top:145px}}@media print{header,aside,footer{display:none!important}#layout{display:block}main{padding:0}h1,h2,h3{break-after:avoid}pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#f4f4f4;color:#111}table{display:table}a{color:inherit}}
'''
JS = '''
const search=document.querySelector('#search'), results=document.querySelector('#results'), article=document.querySelector('main');
let marks=[],active=-1,timer;
function move(delta){if(!marks.length)return;if(active>=0)marks[active].classList.remove('active-match');active=(active+delta+marks.length)%marks.length;marks[active].classList.add('active-match');marks[active].scrollIntoView({block:'center'});results.textContent=`${active+1} / ${marks.length} 处匹配`;}
function find(){for(const mark of marks)mark.replaceWith(document.createTextNode(mark.textContent));marks=[];active=-1;article.normalize();const query=search.value.trim().toLowerCase();if(query.length<2){results.textContent='输入至少两个字符';return;}const walker=document.createTreeWalker(article,NodeFilter.SHOW_TEXT),nodes=[];while(walker.nextNode())nodes.push(walker.currentNode);for(const node of nodes){const value=node.textContent,lower=value.toLowerCase();let start=0,at;const fragment=document.createDocumentFragment();while(marks.length<5000&&(at=lower.indexOf(query,start))>=0){fragment.append(value.slice(start,at));const mark=document.createElement('mark');mark.textContent=value.slice(at,at+query.length);fragment.append(mark);marks.push(mark);start=at+query.length;}if(start){fragment.append(value.slice(start));node.replaceWith(fragment);}if(marks.length>=5000)break;}results.textContent=marks.length+(marks.length>=5000?'（已达显示上限）':' 处匹配');}
search.addEventListener('input',()=>{clearTimeout(timer);timer=setTimeout(()=>{timer=null;find();},150);});search.addEventListener('keydown',e=>{if(e.key==='Enter'){e.preventDefault();if(timer){clearTimeout(timer);timer=null;find();}else if(active<0&&!marks.length)find();move(e.shiftKey?-1:1);}if(e.key==='Escape'){search.value='';find();}});document.querySelector('#next').onclick=()=>move(1);document.querySelector('#previous').onclick=()=>move(-1);document.querySelector('.menu-toggle').onclick=()=>document.body.classList.toggle('show-menu');document.addEventListener('keydown',e=>{if((e.ctrlKey||e.metaKey)&&e.key.toLowerCase()==='k'){e.preventDefault();search.focus();}});
'''

NAV_HEADERS = [
    'src/core/data/type_alias.hpp',
    'src/core/data/nav_ds.hpp',
    'src/core/factory/abstract.hpp',
    'src/core/factory/navigation_factory.hpp',
    'src/navigation/nav_common/slam.hpp',
    'src/navigation/nav_common/planner.hpp',
    'src/navigation/planner/astar/include/astar_planner/astar_algorithm.hpp',
    'src/navigation/nav_common/controller.hpp',
    'src/navigation/nav_common/map_io.hpp',
    'src/navigation/nav_common/point_cloud.hpp',
    'src/navigation/perception/ROG-Map/rog_map.hpp',
    'src/navigation/perception/M-detector/m_detector.hpp',
    'src/navigation/perception/terrain/dynamic_tracker.hpp',
    'src/navigation/nav_common/dynamic_forecast.hpp',
    'src/navigation/nav_common/runtime/navigation_backend.hpp',
    'src/navigation/nav_common/runtime/navigation_runtime.hpp',
    'src/navigation/nav_common/runtime/navigation_recorder.hpp',
    'src/navigation/nav_common/runtime/livox_input.hpp',
    'src/navigation/nav_common/decision/goal_command.hpp',
    'src/navigation/controller/mpc_controller/mpc.hpp',
    'src/ui/debug_snapshot.hpp',
    'src/core/data/simulation_ds.hpp',
    'src/core/factory/simulation_factory.hpp',
    'src/simulation/simulation.hpp',
    'src/simulation/backends/gazebo_classic/gazebo_classic.hpp',
    'src/simulation/backends/gazebo_sim/gazebo_sim.hpp',
]
AIM_HEADERS = [
    'src/core/data/type_alias.hpp',
    'src/core/data/autoaim_ds.hpp',
    'src/core/factory/abstract.hpp',
    'src/core/factory/autoaim_factory.hpp',
    'src/auto_aim/autoaim_common/detector.hpp',
    'src/auto_aim/autoaim_common/tracker.hpp',
    'src/auto_aim/autoaim_common/solver.hpp',
    'src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp',
    'src/auto_aim/autoaim_common/runtime/autoaim_config.hpp',
    'src/auto_aim/detector/color_detector.hpp',
    'src/auto_aim/predictor/constant_velocity.hpp',
    'src/auto_aim/predictor/vehicle_ekf.hpp',
    'src/auto_aim/predictor/armor_pose.hpp',
    'src/auto_aim/gimbal/gimbal_solver.hpp',
    'src/auto_aim/gimbal/ballistics.hpp',
    'src/auto_aim/gimbal/pid_controller.hpp',
    'src/auto_aim/gimbal/mpc_controller.hpp',
    'src/auto_aim/autoaim_common/solver/controller_product.hpp',
    'src/auto_aim/autoaim_common/detector/neural_product.hpp',
    'src/auto_aim/detector/armor_network.hpp',
    'src/auto_aim/autoaim_common/tracker/product.hpp',
    'src/auto_aim/autoaim_common/tracker/prediction.hpp',
    'src/auto_aim/autoaim_common/tracker/special_product.hpp',
    'src/auto_aim/autoaim_common/runtime/parallel_predictors.hpp',
    'src/auto_aim/autoaim_common/tracker/vehicle_product.hpp',
    'src/auto_aim/autoaim_common/solver/product.hpp',
]


def append_headers(source, headers):
    """重新抓取精确头文件快照；相同清单只收录一次。"""
    body = source.split(MARK)[0].rstrip() + '\n\n' + MARK + '\n'
    for path in dict.fromkeys(headers):
        body += f'\n### {path}\n\n[查看源文件](../../../{path})\n\n```cpp\n'
        body += (ROOT / path).read_text().rstrip() + '\n```\n'
    return body


def render_html(source, filename, title):
    """Markdown、章节目录及全文搜索全部离线运行，不嵌入远程资源。"""
    renderer = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc'],
                                extension_configs={'toc': {'toc_depth': '2-3'}})
    body = renderer.convert(source)
    html = f'''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>{escape(title)}</title><style>{CSS}</style></head>
<body><header><strong>PURE NAV · API</strong><button class="menu-toggle" aria-label="切换目录">目录</button><a href="API_MANUAL.html">总手册</a><a href="{escape(filename)}">Markdown</a><input id="search" aria-label="搜索 API" placeholder="搜索接口、字段、配置（Ctrl+K）"><button id="previous" aria-label="上一个匹配">↑</button><button id="next" aria-label="下一个匹配">↓</button><span id="results" role="status" aria-live="polite">输入至少两个字符</span></header>
<div id="layout"><aside aria-label="章节目录"><b>章节目录</b>{renderer.toc}</aside><main>{body}</main></div><footer>以工作区源码为准 · 头文件附录由脚本生成 · 离线搜索与打印</footer><script>{JS}</script></body></html>'''
    return html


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
