const main=document.querySelector('#main'), nav=document.querySelector('#nav'), dialog=document.querySelector('#search-dialog'), query=document.querySelector('#query');
const esc=s=>s.replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const learningPath=['introduction','quick_start','simulation_quick_start','hardware_quick_start','navigation_tutorial','navigation_overview','localization','perception','map_representations','planning','motion_control','autoaim_overview','vision_geometry','target_estimation','aim_control','modeling','validation'];
document.querySelector('.skip-link').onclick=e=>{e.preventDefault();main.focus();main.scrollIntoView();};
function sidebar(){
  const pageLinks=pages=>pages.map(p=>`<a href="#${p.id}">${esc(p.title)}</a>`).join('');
  return DOCS.chapters.map(([chapter,label])=>{
    const groups=DOCS.groups.filter(g=>g[2]===chapter);
    const content=groups.map(([id,title])=>{
      const pages=DOCS.pages.filter(p=>p.group===id);
      if(groups.length===1)return pageLinks(pages);
      return `<details class="module-group" data-group="${id}" ${id===chapter?'open':''}><summary>${esc(title)}</summary>${pageLinks(pages)}</details>`;
    }).join('');
    return `<details class="chapter" data-chapter="${chapter}" ${['overview','getting-started'].includes(chapter)?'open':''}><summary>${esc(label)}</summary>${content}</details>`;
  }).join('');
}
nav.innerHTML=sidebar();
function pageNavigation(id){
  const current=DOCS.pages.find(p=>p.id===id);
  const path=current?.group.endsWith('-algorithms')?DOCS.pages.filter(p=>p.group===current.group).map(p=>p.id):current?.chapter==='getting-started'?['introduction',...DOCS.pages.filter(p=>p.chapter==='getting-started').map(p=>p.id),'navigation_overview']:learningPath;
  const index=path.indexOf(id);
  if(index<0)return '';
  const link=(target,label)=>{const p=DOCS.pages.find(p=>p.id===target);return p?`<a href="#${p.id}"><small>${label}</small>${esc(p.title)}</a>`:'<span></span>';};
  return `<nav class="page-nav" aria-label="学习章节">${link(path[index-1],'上一章')}${link(path[index+1],'下一章')}</nav>`;
}
function render(){
  let [id='introduction',anchor]=decodeURI(location.hash.slice(1)||'introduction').split('/');
  if(id==='home')id='introduction';
  if(DOCS.aliases?.[id])[id,anchor]=DOCS.aliases[id];
  const page=DOCS.pages.find(p=>p.id===id);
  document.title=(page?page.title:'没有找到文档')+' · Pure Nav';
  if(!page)main.innerHTML='<div class="empty">没有找到这篇文档。<a href="#introduction">返回指南</a></div>';
  else{
    const group=DOCS.groups.find(g=>g[0]===page.group);
    const chapter=DOCS.chapters.find(c=>c[0]===page.chapter);
    main.innerHTML=`<div class="doc-meta"><span>${esc(chapter[1])}${group[0]===page.chapter?'':' / '+esc(group[1])}</span></div><div class="doc-layout"><article class="article">${page.html}${pageNavigation(id)}</article><aside class="toc" aria-label="本页目录"><b>本页目录</b>${page.toc}</aside></div>`;
    main.querySelectorAll('a[href^="#"]').forEach(a=>{if(!a.getAttribute('href').includes('/')&&!DOCS.pages.some(p=>'#'+p.id===a.getAttribute('href')))a.setAttribute('href','#'+id+'/'+a.getAttribute('href').slice(1));});
    main.querySelectorAll('[data-missing]').forEach(el=>{const note=document.createElement('span');note.className='missing';note.textContent=(el.textContent||el.getAttribute('alt')||'附件')+'（源文件缺失）';el.replaceWith(note);});
    main.querySelectorAll('pre').forEach(pre=>{const b=document.createElement('button');b.className='copy';b.textContent='复制';const code=pre.textContent;b.onclick=async()=>{try{await navigator.clipboard.writeText(code);b.textContent='已复制';}catch{b.textContent='请选中文本复制';}setTimeout(()=>b.textContent='复制',2000);};pre.prepend(b);});
  }
  nav.querySelectorAll('a').forEach(a=>{const active=a.hash==='#'+id;a.classList.toggle('active',active);if(active){a.setAttribute('aria-current','page');let section=a.closest('details');while(section){section.open=true;section=section.parentElement?.closest('details');}}else a.removeAttribute('aria-current');});
  const topic=DOCS.chapters.find(c=>c[0]===page?.chapter)?.[2]||'introduction';
  document.querySelectorAll('.top-nav a').forEach(a=>a.classList.toggle('active',a.hash==='#'+topic));
  document.body.classList.remove('menu-open');document.querySelector('#menu').setAttribute('aria-expanded','false');
  if(anchor)requestAnimationFrame(()=>document.getElementById(anchor)?.scrollIntoView());else window.scrollTo(0,0);
}
function search(){const q=query.value.trim().toLowerCase(),box=document.querySelector('#results');if(!q){box.innerHTML='<div class="empty">输入概念、算法、参数或接口关键词<br>Enter 打开第一个结果 · Esc 关闭</div>';document.querySelector('#search-status').textContent='全文检索 · 完全离线';return;}const terms=q.split(/\s+/);const matches=DOCS.search.map(s=>({s,rank:(s.heading.toLowerCase().includes(q)?10:0)+(s.title.toLowerCase().includes(q)?5:0)})).filter(({s})=>terms.every(t=>(s.title+' '+s.heading+' '+s.text).toLowerCase().includes(t))).sort((a,b)=>b.rank-a.rank);document.querySelector('#search-status').textContent=`找到 ${matches.length} 个章节${matches.length>60?'，显示前 60 个':''}`;box.innerHTML=matches.slice(0,60).map(({s})=>{let at=s.text.toLowerCase().indexOf(terms[0]);const snippet=s.text.slice(Math.max(0,at-45),Math.max(0,at-45)+180);return `<a href="#${s.page}/${s.anchor}"><small>${esc(s.title)}</small><b>${esc(s.heading)}</b><p>${esc(snippet)}</p></a>`;}).join('')||'<div class="empty">没有匹配结果。试试更短的关键词。</div>';box.querySelectorAll('a').forEach(a=>a.onclick=()=>dialog.close());}
function openSearch(){dialog.showModal();query.focus();search();}document.querySelector('#search-open').onclick=openSearch;document.querySelector('#close-search').onclick=()=>dialog.close();let timer;query.oninput=()=>{clearTimeout(timer);timer=setTimeout(search,100);};query.onkeydown=e=>{if(e.key==='Enter'){clearTimeout(timer);search();document.querySelector('#results a')?.click();}};document.addEventListener('keydown',e=>{if((e.ctrlKey||e.metaKey)&&e.key.toLowerCase()==='k'){e.preventDefault();if(!dialog.open)openSearch();}});dialog.addEventListener('click',e=>{if(e.target===dialog)dialog.close();});document.querySelector('#menu').onclick=()=>{const open=document.body.classList.toggle('menu-open');document.querySelector('#menu').setAttribute('aria-expanded',String(open));};document.querySelector('#theme').onclick=()=>{const dark=document.body.classList.toggle('dark');try{localStorage.setItem('pure-nav-docs-theme',dark?'dark':'light');}catch{}};try{document.body.classList.toggle('dark',localStorage.getItem('pure-nav-docs-theme')==='dark');}catch{}window.addEventListener('hashchange',render);render();
