#!/usr/bin/env python3
"""从本仓库公共头更新导航 API 附录与离线 HTML，需要 python3-markdown。"""
from html import escape
from pathlib import Path
import markdown
import re

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / 'assets/docs/NAVIGATION_API.md'
HEADERS = [
    'src/core/data/type_alias.hpp', 'src/core/data/nav_ds.hpp',
    'src/core/factory/abstract.hpp', 'src/core/factory/navigation_factory.hpp',
    'src/navigation/nav_common/slam.hpp', 'src/navigation/nav_common/planner.hpp',
    'src/navigation/nav_common/controller.hpp', 'src/navigation/nav_common/map_io.hpp',
    'src/navigation/nav_common/point_cloud.hpp',
    'src/navigation/nav_common/perception/rog_map.hpp',
    'src/navigation/nav_common/runtime/navigation_backend.hpp',
    'src/navigation/nav_common/runtime/navigation_runtime.hpp',
    'src/navigation/nav_common/runtime/livox_input.hpp',
    'src/navigation/nav_common/runtime/goal_command.hpp',
    'src/navigation/controller/mpc_controller/mpc.hpp', 'src/ui/debug_snapshot.hpp',
    'src/core/data/simulation_ds.hpp', 'src/core/factory/simulation_factory.hpp',
    'src/simulation/simulation.hpp', 'src/simulation/gazebo_classic.hpp',
    'src/simulation/gazebo_sim.hpp',
]
MARK = '<!-- API_HEADERS_BEGIN -->'
source = DOC.read_text().split(MARK)[0] + MARK + '\n'
for path in HEADERS:
    source += f'\n### {path}\n\n```cpp\n{(ROOT/path).read_text().rstrip()}\n```\n'
DOC.write_text(source)
body = markdown.markdown(source, extensions=['tables', 'fenced_code', 'toc'],
                         extension_configs={'toc': {'permalink': False}})
css = '''
:root{font-family:system-ui,"Noto Sans SC",sans-serif;color:#172c40;background:#f0f4f8;line-height:1.75}
body{margin:0}header{position:sticky;top:0;background:#102c40;color:#fff;padding:12px 4vw;display:flex;gap:24px;align-items:center;z-index:2}header a{color:#86e3cc}header input{font:inherit;padding:8px 12px;min-width:260px;border:0;border-radius:6px}main{max-width:1200px;padding:32px 4vw;margin:auto;background:white}h1,h2,h3{line-height:1.4;scroll-margin-top:90px}h2{margin-top:48px;border-top:1px solid #cbd8e2;padding-top:24px}h3{overflow-wrap:anywhere}a{color:#087e88}pre{background:#102536;color:#d7e6f0;padding:20px;overflow:auto;border-radius:8px;font-size:.85rem;line-height:1.65}code{font-family:ui-monospace,monospace}p code,td code{background:#edf2f5;padding:2px 5px}table{border-collapse:collapse;width:100%;font-size:.9rem;display:block;overflow:auto}td,th{padding:10px 14px;border:1px solid #ccd8e3;text-align:left}th{background:#e7f3f2}tr:nth-child(even){background:#f6f9fb}#results{font-size:.8rem;color:#b4d1df}mark{background:#ffdf7d}footer{padding:30px;text-align:center}@media(max-width:650px){header{flex-wrap:wrap;gap:8px}header input{min-width:180px}main{padding:16px}}@media print{header{position:static}header input,#results{display:none}main{padding:0}pre{white-space:pre-wrap;overflow-wrap:anywhere;color:#111;background:#f4f4f4}h2{break-before:auto}table{display:table}}
'''
js = '''
const input=document.querySelector('input'), results=document.querySelector('#results');
let marks=[];
input.addEventListener('input',()=>{for(const mark of marks){mark.replaceWith(document.createTextNode(mark.textContent));}marks=[];document.querySelector('main').normalize();const text=input.value.trim();if(text.length<2){results.textContent='输入至少两个字符';return;}const walker=document.createTreeWalker(document.querySelector('main'),NodeFilter.SHOW_TEXT);const nodes=[];while(walker.nextNode())nodes.push(walker.currentNode);for(const node of nodes){const value=node.textContent;let start=0,at;const fragment=document.createDocumentFragment();while((at=value.toLowerCase().indexOf(text.toLowerCase(),start))>=0){fragment.append(value.slice(start,at));const mark=document.createElement('mark');mark.textContent=value.slice(at,at+text.length);fragment.append(mark);marks.push(mark);start=at+text.length;}if(start){fragment.append(value.slice(start));node.replaceWith(fragment);}}results.textContent=marks.length+' 处匹配';});
input.addEventListener('keydown',e=>{if(e.key==='Enter'&&marks.length)marks[0].scrollIntoView({block:'center'});});
'''
html = f'''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Pure Nav · 导航 API 参考</title><style>{css}</style></head><body><header><b>PURE NAV · API</b><a href="NAVIGATION_API.md">Markdown</a><input aria-label="搜索 API" placeholder="搜索方法、字段、配置…"><span id="results" role="status">输入至少两个字符</span></header><main><nav></nav>{body}</main><footer>由公共头文件生成 · 离线可用 · 浏览器可打印 PDF</footer><script>{js}</script></body></html>'''
# Build a compact chapter index from the generated heading anchors.
chapters = re.findall(r'<h2 id="([^"]+)">([^<]+)</h2>', body)
index = '<nav aria-label="章节目录"><h2>目录</h2><ul>' + ''.join(f'<li><a href="#{escape(key)}">{title}</a></li>' for key,title in chapters) + '</ul></nav>'
html=html.replace('<main><nav></nav>', '<main>'+index)
DOC.with_suffix('.html').write_text(html)
print(f'Updated {DOC.relative_to(ROOT)} and .html; {len(HEADERS)} public headers')
