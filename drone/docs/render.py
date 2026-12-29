"""Run from drone/ with Python Markdown and Beautiful Soup installed."""
from pathlib import Path as P
import markdown, os, html, re
from bs4 import BeautifulSoup
from urllib.parse import unquote
d=P('docs')
pages=[d/'README.md',d/'handbook.md',d/'inventory.md']
pages+=sorted(p for p in d.glob('*/*md') if p not in pages)
pages+=sorted(p for p in d.rglob('*.md') if p not in pages)
ids={p:'page-'+str(i) for i,p in enumerate(pages)}
nav=''; articles=''
for p,key in ids.items():
 soup=BeautifulSoup(markdown.markdown(p.read_text(),extensions=['tables','fenced_code','toc'],extension_configs={'toc':{'slugify':lambda s,sep:s.lower().replace(' ','-')}}),'html.parser')
 title=soup.h1.get_text() if soup.h1 else p.stem
 if p.parent.name=='reference':title='原件副本　'+title
 nav+=f'<a href="#{key}">{html.escape(title)}</a>\n'
 for el in soup.find_all(id=True):el['id']=key+'-'+el['id']
 for a in soup.find_all(['a','img']):
  att='href' if a.name=='a' else 'src'
  t=a[att]
  if t.startswith(('http:', 'https:','data:')):continue
  path,sep,anchor=t.partition('#')
  tgt=P(os.path.normpath(p.parent/unquote(path))) if path else p
  if tgt in ids:a[att]='#'+ids[tgt]+('-'+anchor if anchor else '')
  else:a[att]=os.path.relpath(tgt,d)+sep+anchor
 for tbl in soup.find_all('table'):tbl.wrap(soup.new_tag('div',attrs={'class':'scroll'}))
 for im in soup.find_all('img'):im['loading']='lazy'
 # Keep links from the one-page guide stable when more chapters are added.
 anchor = title.split()[0] if re.match(r'^(?:D\d{2}|ADR-\d{3})\s', title) else {
     '03-decisions/README.md': 'D05',
     '11-onboarding/handover-checklist.md': 'exercises',
 }.get(p.relative_to(d).as_posix())
 if anchor:
  soup.h1['id'] = anchor
 articles+=f'<article id="{key}"{"" if p==pages[0] else " hidden"}><div class="path">{p}</div>{soup}</article>'
doc="""<!doctype html><html lang="zh-Hant"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>倉儲無人機｜工程交接手冊</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f3f6f7;color:#1c3547;font:16px/1.75 system-ui,sans-serif}
header{position:sticky;top:0;background:#103550;color:white;padding:13px 4vw;display:flex;align-items:center;gap:20px;z-index:2}
header b{font-size:18px}header a{color:white;font-size:14px}header a:last-child{margin-left:auto;color:#9ee7de}
a{color:#066962;text-underline-offset:3px}a:hover{color:#cc6137}main{max-width:1550px;margin:auto;display:grid;grid-template-columns:275px minmax(0,1fr);gap:22px;padding:24px 3vw}
aside{position:sticky;top:86px;align-self:start}input{width:100%;padding:12px;border:1px solid #b4c8cc;font:inherit;border-radius:6px}
nav{max-height:calc(100vh - 200px);overflow:auto;margin-top:8px}nav a{display:block;color:#385364;text-decoration:none;padding:7px 10px;font-size:14px;border-left:3px solid transparent}nav a[aria-current]{color:#005b57;background:#d6ebeb;border-color:#128d86;font-weight:bold}
[hidden]{display:none!important}article{background:white;padding:32px 4vw;min-width:0;border:1px solid #dbe8ea;overflow-wrap:anywhere;border-radius:8px}h1,h2,h3{line-height:1.4;color:#143854;scroll-margin-top:88px}h1{font-size:29px;margin:8px 0 22px}h2{margin-top:32px;padding-top:20px;border-top:1px solid #dce8ec;font-size:22px}
.path,small{color:#537481;font-size:13px}img{max-width:100%}pre{background:#113550;color:#ebf2f4;overflow:auto;padding:15px;border-radius:4px}code{font-size:14px}table{border-collapse:collapse;width:100%;font-size:15px}td,th{text-align:left;vertical-align:top;padding:10px 13px;min-width:80px}td{border-bottom:1px solid #dce7eb}tr:nth-child(even){background:#f4f8f9}th{background:#175260;color:white}.scroll{overflow:auto}
@media(max-width:850px){main{display:block;padding:12px}aside{position:static;margin-bottom:14px}nav{max-height:145px}article{padding:20px}header{gap:10px;flex-wrap:wrap;padding:10px 14px}header b{font-size:15px}header a{font-size:13px}h1{font-size:24px}td,th{min-width:110px}}
</style>
<header><b>倉儲無人機</b><a href="#page-0">索引</a><a href="#page-1">流程</a><a href="#page-2">清冊</a><a href="../outputs/handover-20261229/Drone_Knowledge_Audit.xlsx">Excel 查核表</a></header>
<main><aside><input type="search" placeholder="搜尋文件、編號或關鍵字" aria-label="搜尋文件"><small></small><nav>"""+nav+"""</nav></aside>"""+articles+"""</main>
<script>
const input=document.querySelector('input'),items=[...document.querySelectorAll('nav a')],pages=[...document.querySelectorAll('article')];
function search(){const q=input.value.trim().toLowerCase();let count=0;items.forEach((a,i)=>{a.hidden=!pages[i].textContent.toLowerCase().includes(q);if(!a.hidden)count++});document.querySelector('small').textContent='顯示 '+count+' / '+items.length+' 份文件　2026-12-29'}
function show(){const el=document.getElementById(decodeURIComponent(location.hash.slice(1)))||pages[0],page=el.closest('article');if(!page)return;
pages.forEach((p,i)=>{p.hidden=p!==page;items[i].toggleAttribute('aria-current',p===page)});
if(el===page){window.scrollTo(0,0);if(innerWidth<=850&&location.hash)window.scrollTo(0,page.offsetTop-64)}else el.scrollIntoView()}
input.addEventListener('input',search);addEventListener('hashchange',show);search();show()
</script></html>"""
(d/'index.html').write_text(doc)
print(len(pages))
