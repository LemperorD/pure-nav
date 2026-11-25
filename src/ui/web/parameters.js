'use strict';
const el = id => document.getElementById(id);
const clone = value => JSON.parse(JSON.stringify(value));
let files = [], selected = null, fields = [], values = {}, original = {}, revision = '', busy = false;
const same = (a, b) => JSON.stringify(a) === JSON.stringify(b);
const changedFields = () => fields.filter(field => !same(values[field.id], original[field.id]));
const changed = () => selected !== null && changedFields().length > 0;
function status(message, state = '') {
  el('status').textContent = message;
  el('status').dataset.state = state;
}
function controls() {
  for (const id of ['reload', 'validate']) el(id).disabled = busy || !selected;
  el('save').disabled = busy || !changed();
  el('search').disabled = busy;
  const count = changedFields().length;
  el('dirty').textContent = count ? `${count} 项未保存` : '已同步';
  el('dirty').classList.toggle('changed', count > 0);
  document.title = `${changed() ? '* ' : ''}Pure Nav · 参数调试`;
  for (const fieldset of el('fields').querySelectorAll('fieldset')) fieldset.disabled = busy;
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
    button.addEventListener('click', () => load(file));
    el('files').append(button);
  }
  controls();
}
function edited(field) {
  controls();
  const card = document.getElementById(`field-${fields.indexOf(field)}`);
  card.classList.toggle('modified', !same(values[field.id], original[field.id]));
  status(changed() ? '参数已修改，点击“保存参数”校验并写入。' : '参数与当前文件一致。');
  el('diffPanel').open = false;
}
function numberInput(value, integer, label, callback) {
  const input = document.createElement('input');
  input.type = 'number'; input.step = integer ? '1' : 'any'; input.required = true;
  input.value = String(value); input.setAttribute('aria-label', label);
  input.addEventListener('input', () => callback(input.value === '' ? null : Number(input.value)));
  return input;
}
function renderForm() {
  const container = el('fields'); container.replaceChildren();
  const groups = new Map();
  const orderedFields = [...fields.filter(f => !f.readonly), ...fields.filter(f => f.readonly)];
  for (const field of orderedFields) {
    const index = fields.indexOf(field);
    if (!groups.has(field.group)) {
      const section = document.createElement('fieldset'); section.className = 'parameter-group';
      const legend = document.createElement('legend'); legend.textContent = field.group;
      const grid = document.createElement('div'); grid.className = 'field-grid';
      section.append(legend, grid); container.append(section); groups.set(field.group, grid);
    }
    const card = document.createElement('div'); card.className = 'field'; card.id = `field-${index}`;
    card.classList.toggle('modified', !same(values[field.id], original[field.id]));
    if (['vector', 'list'].includes(field.type)) card.classList.add('wide');
    const label = document.createElement('label'); label.className = 'field-label';
    label.textContent = field.label;
    if (field.unit) { const unit = document.createElement('span'); unit.textContent = field.unit; label.append(unit); }
    const meta = document.createElement('small'); meta.className = 'field-key';
    meta.textContent = field.path.filter(p => typeof p === 'string').join('.');
    card.append(label, meta);
    const value = values[field.id];
    let input;
    if (field.readonly) {
      const output = document.createElement('output'); output.className = 'fixed-value';
      output.textContent = String(value); card.append(output);
    } else if (field.type === 'boolean') {
      const toggle = document.createElement('div'); toggle.className = 'toggle';
      input = document.createElement('input'); input.type = 'checkbox'; input.checked = value;
      const state = document.createElement('span'); state.textContent = value ? '已开启' : '已关闭';
      input.addEventListener('change', () => {
        values[field.id] = input.checked; state.textContent = input.checked ? '已开启' : '已关闭'; edited(field);
      });
      toggle.append(input, state); card.append(toggle);
    } else if (field.type === 'list' && field.options) {
      const choices = document.createElement('div'); choices.className = 'choices';
      for (const option of field.options) {
        const choice = document.createElement('label');
        const check = document.createElement('input'); check.type = 'checkbox'; check.checked = value.includes(option.value);
        check.addEventListener('change', () => {
          values[field.id] = field.options.filter((_, i) => choices.querySelectorAll('input')[i].checked).map(o => o.value);
          edited(field);
        });
        choice.append(check, document.createTextNode(option.label)); choices.append(choice);
      }
      card.append(choices);
    } else if (field.type === 'vector') {
      const vector = document.createElement('div'); vector.className = 'vector';
      for (const [i, component] of value.entries()) {
        const axis = field.path.at(-1) === 'ray_range' ? ['最小', '最大'][i] : ['X', 'Y', 'Z', 'W'][i] || String(i + 1);
        const item = document.createElement('label'); item.textContent = axis;
        item.append(numberInput(component, false, `${field.label} ${axis}`, next => { values[field.id][i] = next; edited(field); }));
        vector.append(item);
      }
      card.append(vector);
    } else if (field.type === 'list') {
      const list = document.createElement('div'); list.className = 'value-list';
      for (const [i, item] of value.entries()) {
        const row = document.createElement('div'); row.className = 'list-row';
        const text = document.createElement('input'); text.type = 'text'; text.value = item;
        text.setAttribute('aria-label', `${field.label} ${i + 1}`);
        text.addEventListener('input', () => { values[field.id][i] = text.value; edited(field); });
        const remove = document.createElement('button'); remove.type = 'button'; remove.textContent = '移除';
        remove.setAttribute('aria-label', `移除${field.label} ${i + 1}`);
        remove.addEventListener('click', () => { values[field.id].splice(i, 1); renderForm(); edited(field); });
        row.append(text, remove); list.append(row);
      }
      const add = document.createElement('button'); add.type = 'button'; add.textContent = '添加一项';
      add.addEventListener('click', () => { values[field.id].push(''); renderForm(); edited(field); });
      if (!value.length) { const empty = document.createElement('p'); empty.className = 'hint'; empty.textContent = '尚未添加'; list.append(empty); }
      list.append(add); card.append(list);
    } else if (field.options && !field.readonly) {
      input = document.createElement('select');
      const options = [...field.options];
      if (!options.some(o => same(o.value, value))) options.push({value, label: `当前值：${value}`});
      for (const [i, option] of options.entries()) {
        const item = document.createElement('option'); item.value = String(i); item.textContent = option.label;
        item.selected = same(option.value, value); input.append(item);
      }
      input.addEventListener('change', () => { values[field.id] = options[Number(input.value)].value; edited(field); });
      card.append(input);
    } else if (field.type === 'number' || field.type === 'integer') {
      input = numberInput(value, field.type === 'integer', field.label, next => { values[field.id] = next; edited(field); });
      input.readOnly = field.readonly; card.append(input);
    } else {
      input = document.createElement('input'); input.type = 'text'; input.value = value;
      input.readOnly = field.readonly;
      input.addEventListener('input', () => { values[field.id] = input.value; edited(field); }); card.append(input);
    }
    if (input) { input.id = `input-${index}`; label.htmlFor = input.id; }
    const help = document.createElement('p'); help.className = 'field-help';
    help.textContent = field.readonly ? '由当前模块固定，无需修改' : field.help;
    if (help.textContent) card.append(help);
    groups.get(field.group).append(card);
  }
  controls();
}
function displayValue(field, value) {
  if (field.type === 'boolean') return value ? '开启' : '关闭';
  if (field.options && field.type !== 'list') return field.options.find(o => same(o.value, value))?.label ?? String(value);
  return Array.isArray(value) ? value.join('，') || '空列表' : String(value) || '未填写';
}
function showChanges(changes) {
  el('changes').replaceChildren();
  for (const field of changes) {
    const row = document.createElement('div'); row.className = 'change-row';
    for (const text of [field.label, displayValue(field, original[field.id]), displayValue(field, values[field.id])]) {
      const span = document.createElement('span'); span.textContent = text; row.append(span);
    }
    el('changes').append(row);
  }
  el('diffPanel').open = changes.length > 0;
}
async function load(file) {
  if (busy) return;
  if (changed() && !window.confirm('当前修改尚未保存，是否放弃修改并重新读取？')) return;
  busy = true; controls(); status('正在读取参数…');
  try {
    const data = await api(`/api/parameters?id=${encodeURIComponent(file.id)}`);
    selected = file; fields = data.fields; revision = data.revision;
    values = Object.fromEntries(fields.map(field => [field.id, clone(field.value)])); original = clone(values);
    el('title').textContent = file.name; el('path').textContent = file.path;
    el('changes').replaceChildren(); el('diffPanel').open = false;
    renderForm(); status('参数已同步。修改输入框后点击“保存参数”即可。');
  } catch (error) { status(error.message, 'error'); }
  finally { busy = false; renderFiles(); }
}
async function submit(save) {
  if (busy || !selected || (save && !changed())) return;
  if (!el('parameterForm').reportValidity()) return;
  const changes = changedFields();
  busy = true; controls(); status(save ? '正在校验并保存参数…' : '正在检查参数…');
  try {
    const data = await api(`/api/parameters/${save ? 'save' : 'validate'}`, {
      id: selected.id, values: Object.fromEntries(changes.map(field => [field.id, values[field.id]])), revision
    });
    showChanges(changes);
    if (data.saved) {
      fields = data.fields; original = clone(values); revision = data.revision; renderForm();
      status(`已保存 ${changes.length} 项参数，重启相关进程后生效。\n原参数备份：${data.backup}`, 'ok');
    } else status(changes.length ? '参数检查通过，可以保存。' : '参数检查通过，没有修改。', 'ok');
  } catch (error) { status(`未保存：${error.message}`, 'error'); }
  finally { busy = false; controls(); }
}
el('parameterForm').addEventListener('submit', event => { event.preventDefault(); submit(true); });
el('search').addEventListener('input', renderFiles);
el('reload').addEventListener('click', () => load(selected));
el('validate').addEventListener('click', () => submit(false));
el('save').addEventListener('click', () => submit(true));
document.addEventListener('keydown', event => {
  if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 's') { event.preventDefault(); submit(true); }
});
window.addEventListener('beforeunload', event => { if (changed()) { event.preventDefault(); event.returnValue = ''; } });
(async () => {
  try { files = (await api('/api/parameters')).files; renderFiles(); if (files.length) await load(files[0]); }
  catch (error) { status(error.message, 'error'); }
})();
