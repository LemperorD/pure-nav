'use strict';
const el = id => document.getElementById(id);
let files = [], selected = null, original = '', revision = '', busy = false;
const changed = () => selected !== null && el('editor').value !== original;
function status(message, state = '') {
  el('status').textContent = message;
  el('status').dataset.state = state;
}
function controls() {
  el('editor').disabled = busy || !selected;
  for (const id of ['reload', 'validate']) el(id).disabled = busy || !selected;
  el('save').disabled = busy || !changed();
  el('search').disabled = busy;
  el('dirty').textContent = changed() ? '有未保存修改' : '未修改';
  el('dirty').classList.toggle('changed', changed());
  el('lines').textContent = `${el('editor').value.split('\n').length} 行`;
  document.title = `${changed() ? '* ' : ''}Pure Nav · 参数调试`;
  for (const button of el('files').querySelectorAll('button')) button.disabled = busy;
}
async function api(url, body) {
  const response = await fetch(url, body === undefined ? {} : {
    method: 'POST', headers: {'Content-Type': 'application/json', 'X-Pure-Nav': '1'},
    body: JSON.stringify(body)
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || `请求失败 (${response.status})`);
  return data;
}
function renderFiles() {
  const query = el('search').value.toLowerCase();
  el('files').replaceChildren();
  for (const file of files.filter(f => `${f.name} ${f.path}`.toLowerCase().includes(query))) {
    const button = document.createElement('button');
    button.textContent = file.name;
    button.setAttribute('aria-current', selected?.id === file.id ? 'page' : 'false');
    const path = document.createElement('span');
    path.textContent = file.path;
    path.title = file.path;
    button.append(path);
    button.addEventListener('click', () => load(file));
    el('files').append(button);
  }
  controls();
}
async function load(file) {
  if (busy) return;
  if (changed() && !window.confirm('当前修改尚未保存，是否放弃修改并重新读取？')) return;
  busy = true; controls(); status('正在读取参数文件…');
  try {
    const data = await api(`/api/parameters?id=${encodeURIComponent(file.id)}`);
    selected = file; original = data.content; revision = data.revision;
    el('editor').value = original;
    el('title').textContent = file.name;
    el('path').textContent = file.path;
    el('diff').textContent = '暂无差异'; el('diffPanel').open = false;
    status('已读取磁盘文件。修改后可先校验并查看差异，再保存。');
  } catch (error) { status(error.message, 'error'); }
  finally { busy = false; renderFiles(); }
}
async function submit(save) {
  if (busy || !selected || (save && !changed())) return;
  busy = true; controls(); status(save ? '正在校验并保存…' : '正在执行原生参数校验…');
  try {
    const content = el('editor').value;
    const data = await api(`/api/parameters/${save ? 'save' : 'validate'}`, {
      id: selected.id, content, revision
    });
    el('diff').textContent = data.diff || '内容没有变化';
    el('diffPanel').open = Boolean(data.diff);
    if (data.saved) {
      original = content; revision = data.revision;
      status(`校验通过，已覆盖 ${selected.path}\n原文件备份：${data.backup}\n重启相关进程后生效。`, 'ok');
    } else {
      status(data.diff ? '校验通过。差异已列出，点击“校验并保存”写入文件。' : '校验通过，内容没有变化。', 'ok');
    }
  } catch (error) { status(`未保存：${error.message}`, 'error'); }
  finally { busy = false; controls(); }
}
el('search').addEventListener('input', renderFiles);
el('editor').addEventListener('input', () => {
  controls(); status('内容已修改，尚未校验。');
  el('diffPanel').open = false; el('diff').textContent = '修改后需重新校验';
});
el('reload').addEventListener('click', () => load(selected));
el('validate').addEventListener('click', () => submit(false));
el('save').addEventListener('click', () => submit(true));
document.addEventListener('keydown', event => {
  if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 's') {
    event.preventDefault(); submit(true);
  }
});
window.addEventListener('beforeunload', event => {
  if (changed()) { event.preventDefault(); event.returnValue = ''; }
});
(async () => {
  try {
    const data = await api('/api/parameters');
    files = data.files; renderFiles();
    if (files.length) await load(files[0]);
    else status('没有可编辑的参数文件。');
  } catch (error) { status(error.message, 'error'); }
})();
