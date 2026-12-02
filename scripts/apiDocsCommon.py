"""API 文档公共生成器；使用仓库已有的 python3-markdown，输出离线 HTML。"""
from html import escape
from pathlib import Path

import markdown

ROOT = Path(__file__).resolve().parents[1]
MARK = '<!-- API_HEADERS_BEGIN -->'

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


def render_document(path, title):
    path.with_suffix('.html').write_text(render_html(path.read_text(), path.name, title))


def update_reference(document, headers, title):
    path = ROOT / document
    path.write_text(append_headers(path.read_text(), headers))
    render_document(path, title)
    print(f'Updated {document} and .html; {len(headers)} headers')
