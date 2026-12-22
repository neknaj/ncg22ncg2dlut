"""Render a board dump (NCG_BOARD_DUMP=DIR) as a single HTML file.

    python3 scripts/board_view.py DIR OUT.html

Prints a space summary and writes a self-contained page: the board image
coloured by cell use, tile rectangles with hover details, and per-row and
per-column profiles of tile and wire cells.
"""
import base64
import json
import struct
import sys
import zlib
from pathlib import Path

src, out = Path(sys.argv[1]), Path(sys.argv[2])
meta = json.loads((src / 'board.json').read_text())
w, h = meta['width'], meta['height']
cells = (src / 'board.cells').read_bytes()
assert len(cells) == w * h, 'board.cells does not match board.json'

# Value = directions driven (0..4) + 8 inside a tile.
counts = [cells.count(bytes([v])) for v in range(16)]
empty = counts[0]
wire = sum(counts[1:5])
inside = sum(counts[8:13])
area = w * h
row_tile, row_wire, col_tile, col_wire = [], [], [0] * w, [0] * w
for y in range(h):
    row = cells[y * w:(y + 1) * w]
    t = w - sum(row.count(bytes([v])) for v in range(5))
    e = row.count(b'\0')
    row_tile.append(t)
    row_wire.append(w - t - e)
# Columns: transpose cheaply by striding.
for x in range(w):
    col = cells[x::w]
    t = h - sum(col.count(bytes([v])) for v in range(5))
    col_tile[x] = t
    col_wire[x] = h - t - col.count(b'\0')
no_tile_rows = sum(1 for v in row_tile if v == 0)
no_tile_cols = sum(1 for v in col_tile if v == 0)
if meta['tiles']:
    x0 = min(t[1] for t in meta['tiles'])
    y0 = min(t[2] for t in meta['tiles'])
    x1 = max(t[1] + t[3] for t in meta['tiles'])
    y1 = max(t[2] + t[4] for t in meta['tiles'])
else:
    x0 = y0 = x1 = y1 = 0
summary = {
    'area': area,
    'tile_cells': inside,
    'wire_cells': wire,
    'empty_cells': empty,
    'rows_without_tiles': no_tile_rows,
    'cols_without_tiles': no_tile_cols,
    'tile_bbox': [x0, y0, x1 - x0, y1 - y0],
}
pct = lambda v: f'{100 * v / area:.1f}%'
print(f'board {w}x{h} area={area}: tiles {inside} ({pct(inside)}), '
      f'wires {wire} ({pct(wire)}), empty {empty} ({pct(empty)})')
print(f'rows without tiles {no_tile_rows}/{h}, columns without tiles '
      f'{no_tile_cols}/{w}, tile bbox {x1 - x0}x{y1 - y0} at ({x0},{y0})')

palette = bytes.fromhex(
    '0d1117'                                  # 0 empty
    '1f3b5c' '2f6690' '4aa3c8' '9be3f0'      # 1..4 wire directions
    '000000' '000000' '000000'
    '3b2f1f'                                  # 8 tile, idle cell
    '7a5a24' 'b98a2e' 'efb54a' 'ffe08a'      # 9..12 tile, 1..4 directions
)


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))


raw = b''.join(b'\0' + cells[y * w:(y + 1) * w] for y in range(h))
png = (b'\x89PNG\r\n\x1a\n'
       + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 3, 0, 0, 0))
       + chunk(b'PLTE', palette)
       + chunk(b'IDAT', zlib.compress(raw, 6))
       + chunk(b'IEND', b''))
data = dict(meta, summary=summary, row_tile=row_tile, row_wire=row_wire,
            col_tile=col_tile, col_wire=col_wire)

page = """<!doctype html><html lang="ja"><meta charset="utf-8">
<title>Board __W__x__H__</title>
<style>
:root{color-scheme:dark}
body{margin:0;background:#0b0e13;color:#d7dde5;font:13px/1.5 system-ui,sans-serif;display:grid;grid-template-columns:300px 1fr;height:100vh}
aside{padding:14px 16px;overflow:auto;background:#121821;border-right:1px solid #232c38}
h1{font-size:15px;font-weight:600;margin:0 0 8px}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
td{padding:2px 0}td+td{text-align:right}
.k{display:inline-block;width:10px;height:10px;margin-right:6px;vertical-align:-1px;border-radius:2px}
#view{position:relative;overflow:hidden;cursor:grab}
#stage{position:absolute;transform-origin:0 0}
#stage img{image-rendering:pixelated;display:block}
#stage svg{position:absolute;left:0;top:0;overflow:visible}
rect.t{fill:none;stroke:#ffcf6a;stroke-opacity:.35}
rect.t:hover,rect.t.sel{stroke:#fff;stroke-opacity:1;fill:#fff;fill-opacity:.12}
.lbl{font-weight:700;fill:#fff;paint-order:stroke;stroke:#0b0e13;stroke-width:1.4px;stroke-linejoin:round;text-anchor:middle;pointer-events:none}
.lbl.small{font-size:3.2px}
.coord{font-size:2.7px;fill:#dbeafe;paint-order:stroke;stroke:#0b0e13;stroke-width:1px;stroke-linejoin:round;text-anchor:middle;pointer-events:none}
.leader{stroke:#ffcf6a;stroke-width:.35;stroke-opacity:.8;pointer-events:none}
#info{white-space:pre-line}
#tip{position:fixed;pointer-events:none;background:#1b2430;border:1px solid #33415a;padding:4px 8px;border-radius:4px;display:none;white-space:pre}
small{color:#8b98a8}button{background:#1c2633;border:1px solid #33415a;color:inherit;padding:3px 8px;border-radius:4px;cursor:pointer}
input{width:100%;box-sizing:border-box;background:#0f141b;border:1px solid #33415a;color:inherit;padding:4px;border-radius:4px}
</style>
<aside>
<h1>Board __W__ × __H__</h1>
<table id="sum"></table>
<p><small>ホイールで拡大、ドラッグで移動。右の縦帯は行ごと、下の横帯は列ごとの使用率（橙＝区画、青＝配線）。</small></p>
<p><span class="k" style="background:#0d1117;outline:1px solid #333"></span>空白
<br><span class="k" style="background:#2f6690"></span>配線（出力方向 1→4 で明るく）
<br><span class="k" style="background:#b98a2e"></span>区画内セル</p>
<p><input id="find" placeholder="区画名で検索（例: B12）"></p>
<p><button id="fit">全体表示</button></p>
<div id="info"><small>区画にカーソルを合わせると詳細を表示</small></div>
</aside>
<div id="view"><div id="stage"><img id="img" width="__W__" height="__H__"><svg id="svg"></svg></div></div>
<div id="tip"></div>
<script>
const D=__DATA__;
document.getElementById('img').src='data:image/png;base64,__PNG__';
const W=D.width,H=D.height,S=D.summary,A=S.area,P=v=>(100*v/A).toFixed(1)+'%';
const rows=[['面積',A.toLocaleString(),''],['区画セル',S.tile_cells.toLocaleString(),P(S.tile_cells)],
 ['配線セル',S.wire_cells.toLocaleString(),P(S.wire_cells)],['空白',S.empty_cells.toLocaleString(),P(S.empty_cells)],
 ['区画のない行',S.rows_without_tiles+' / '+H,''],['区画のない列',S.cols_without_tiles+' / '+W,''],
 ['区画の外接矩形',S.tile_bbox[2]+'×'+S.tile_bbox[3],''],['周期',D.period.toLocaleString()+' tick',''],['有向辺',D.edges.toLocaleString(),''],['区画数',D.tiles.length,'']];
document.getElementById('sum').innerHTML=rows.map(r=>`<tr><td>${r[0]}</td><td>${r[1]}</td><td><small>${r[2]}</small></td></tr>`).join('');
const NS='http://www.w3.org/2000/svg',svg=document.getElementById('svg');
const G=24,B=160; // profile gap and band size, in board cells
svg.setAttribute('width',W+G+B);svg.setAttribute('height',H+G+B);
let html='';
for(const [n,x,y,w,h] of D.tiles){
  html+=`<rect class="t" data-n="${n}" x="${x}" y="${y}" width="${w}" height="${h}" vector-effect="non-scaling-stroke"/>`;
  const cx=x+w/2,cy=y+h/2;
  if(w>=14&&h>=4){
    html+=`<text class="lbl" x="${cx}" y="${cy-1}" font-size="${Math.min(6,Math.max(3.4,Math.min(w/10,h/3)))}">${n}</text>`;
    if(w>=30&&h>=9)html+=`<text class="coord" x="${cx}" y="${cy+5}">(${x},${y}) ${w}×${h}</text>`;
  }else{
    const lx=x+w+3,ly=cy+1.2;
    html+=`<line class="leader" x1="${x+w}" y1="${cy}" x2="${lx-1.2}" y2="${cy}"/>`;
    html+=`<text class="lbl small" x="${lx}" y="${ly}" text-anchor="start">${n}</text>`;
  }
}
const prof=(vals,len,horiz,color)=>{let d='';vals.forEach((v,i)=>{const s=B*v/len;if(s>0)d+=horiz?`M${i} ${H+G+B}v${-s}`:`M${W+G} ${i}h${s}`});
 return `<path d="${d}" stroke="${color}" stroke-width="1" fill="none" shape-rendering="crispEdges"/>`};
const sum=(a,b)=>a.map((v,i)=>v+b[i]);
html+=prof(sum(D.row_tile,D.row_wire),W,false,'#2f6690')+prof(D.row_tile,W,false,'#e0a23c');
html+=prof(sum(D.col_tile,D.col_wire),H,true,'#2f6690')+prof(D.col_tile,H,true,'#e0a23c');
html+=`<rect x="${W+G}" y="0" width="${B}" height="${H}" fill="none" stroke="#33415a" vector-effect="non-scaling-stroke"/>`;
html+=`<rect x="0" y="${H+G}" width="${W}" height="${B}" fill="none" stroke="#33415a" vector-effect="non-scaling-stroke"/>`;
svg.innerHTML=html;
const byName=new Map(D.tiles.map(t=>[t[0],t]));
const view=document.getElementById('view'),stage=document.getElementById('stage');
let z=1,tx=0,ty=0;const apply=()=>stage.style.transform=`translate(${tx}px,${ty}px) scale(${z})`;
const fit=()=>{const r=view.getBoundingClientRect();z=Math.min(r.width/(W+G+B),r.height/(H+G+B))*0.98;tx=4;ty=4;apply()};
fit();document.getElementById('fit').onclick=fit;window.onresize=fit;
view.addEventListener('wheel',e=>{e.preventDefault();const r=view.getBoundingClientRect(),mx=e.clientX-r.left,my=e.clientY-r.top;
 const k=Math.exp(-e.deltaY*0.0015);tx=mx-(mx-tx)*k;ty=my-(my-ty)*k;z*=k;apply()},{passive:false});
let drag=null;view.onpointerdown=e=>{drag=[e.clientX-tx,e.clientY-ty];view.setPointerCapture(e.pointerId);view.style.cursor='grabbing'};
view.onpointermove=e=>{if(drag){tx=e.clientX-drag[0];ty=e.clientY-drag[1];apply()}};
view.onpointerup=()=>{drag=null;view.style.cursor='grab'};
const tip=document.getElementById('tip'),info=document.getElementById('info');
const describe=t=>`${t[0]}  ${t[3]}×${t[4]} @ (${t[1]},${t[2]})\\n${t[5]} tick  入力 ${t[6]}  出力 ${t[7]}`;
svg.addEventListener('mousemove',e=>{const n=e.target.dataset&&e.target.dataset.n;if(!n){tip.style.display='none';return}
 tip.textContent=describe(byName.get(n));tip.style.display='block';tip.style.left=e.clientX+14+'px';tip.style.top=e.clientY+14+'px'});
svg.addEventListener('mouseleave',()=>tip.style.display='none');
document.getElementById('find').oninput=e=>{svg.querySelectorAll('.sel').forEach(r=>r.classList.remove('sel'));
 const t=byName.get(e.target.value.trim().toUpperCase());if(!t){info.innerHTML='<small>該当なし</small>';return}
 svg.querySelector(`[data-n="${t[0]}"]`).classList.add('sel');info.textContent=describe(t);
 const r=view.getBoundingClientRect();z=Math.min(r.width,r.height)/Math.max(t[3],t[4])/8;tx=r.width/2-(t[1]+t[3]/2)*z;ty=r.height/2-(t[2]+t[4]/2)*z;apply()};
</script>
"""
page = (page.replace('__W__', str(w)).replace('__H__', str(h))
        .replace('__DATA__', json.dumps(data, separators=(',', ':')))
        .replace('__PNG__', base64.b64encode(png).decode()))
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(page, encoding='utf8')
print(f'wrote {out} ({len(page) // 1024} KiB)')
