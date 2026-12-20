"""Show which part of the hand-placed CPU each board cell belongs to, as an SVG.

    python3 hand/scripts/region_view.py DIR OUT.svg [OUT.html]

DIR is a dump from the board_dump example: board.json, board.cells,
regions.json and regions.cells. Like scripts/region_view.py for the compiled
CPU, but per cell: the ROM is coloured by the micro-routine whose word each
cell holds, the other blocks by function, and routing between blocks is left
as the dimmed board image.
"""
import base64
import json
import struct
import sys
import zlib
from collections import deque
from pathlib import Path

src = Path(sys.argv[1])
out_svg = Path(sys.argv[2])
out_html = Path(sys.argv[3]) if len(sys.argv) > 3 else None

meta = json.loads((src / 'board.json').read_text())
W, H = meta['width'], meta['height']
cells = (src / 'board.cells').read_bytes()
reg = (src / 'regions.cells').read_bytes()
regions = json.loads((src / 'regions.json').read_text())
assert len(cells) == W * H and len(reg) == W * H


def esc(s):
    return s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))


# Background: the board image, dimmed (same classes as board_view.py).
palette = bytes.fromhex(
    '0b0e13' '1b2a3a' '24405a' '2f5876' '3b7090'
    '000000' '000000' '000000'
    '2a2418' '3d3220' '4f4128' '615030' '735f38')
raw = b''.join(b'\0' + cells[y * W:(y + 1) * W] for y in range(H))
png = (b'\x89PNG\r\n\x1a\n'
       + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 3, 0, 0, 0))
       + chunk(b'PLTE', palette)
       + chunk(b'IDAT', zlib.compress(raw, 6))
       + chunk(b'IEND', b''))

used = sum(1 for v in reg if v != 255)
wire = sum(1 for v in reg if v == 0)
count = [0] * (len(regions) + 1)
for v in reg:
    if v != 255:
        count[v] += 1
rom_ids = [i + 1 for i, r in enumerate(regions) if r[3] == 'rom']
rom_cells = sum(count[i] for i in rom_ids)


def components(rid):
    seen = set()
    for k, v in enumerate(reg):
        if v != rid or k in seen:
            continue
        comp, q = [], deque([k])
        seen.add(k)
        while q:
            c = q.popleft()
            comp.append(c)
            x, y = c % W, c // W
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if 0 <= nx < W and 0 <= ny < H:
                    n = ny * W + nx
                    if n not in seen and reg[n] == rid:
                        seen.add(n)
                        q.append(n)
        yield comp


S = 6  # SVG units per cell
font = 3.2 * S
LEGEND = 150 * S
parts = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W * S + LEGEND} {max(H * S, 1020)}" '
         f'width="{W * S + LEGEND}" height="{max(H * S, 1020)}" font-family="system-ui,sans-serif">',
         f'<rect width="100%" height="100%" fill="#0b0e13"/>',
         f'<image id="bg" href="data:image/png;base64,{base64.b64encode(png).decode()}" '
         f'width="{W * S}" height="{H * S}" style="image-rendering:pixelated"/>',
         '<g id="regions" fill-opacity=".85">']
candidates = []
for i, (name, desc, colour, kind) in enumerate(regions):
    rid = i + 1
    d = []
    for y in range(H):
        x = 0
        while x < W:
            if reg[y * W + x] == rid:
                x1 = x
                while x1 < W and reg[y * W + x1] == rid:
                    x1 += 1
                d.append(f'M{x * S} {y * S}h{(x1 - x) * S}v{S}h-{(x1 - x) * S}z')
                x = x1
            else:
                x += 1
    if not d:
        continue
    parts.append(f'<path fill="{colour}" d="{"".join(d)}"><title>{esc(name)}: {esc(desc)} '
                 f'({count[rid]:,} セル)</title></path>')
    comps = sorted(components(rid), key=len, reverse=True)
    c = comps[0]
    mx = sum(k % W for k in c) / len(c)
    my = sum(k // W for k in c) / len(c)
    a = min(c, key=lambda k: (k % W - mx) ** 2 + (k // W - my) ** 2)
    candidates.append((len(c), (a % W + .5) * S, (a // W + .5) * S, name))
labels, boxes = [], []
for size, cx, cy, name in sorted(candidates, key=lambda c: -c[0]):
    if size < 6:
        continue
    half = len(name) * font * .55
    box = (cx - half, cy - font, cx + half, cy + font * .3)
    if any(box[0] < b[2] and b[0] < box[2] and box[1] < b[3] and b[1] < box[3] for b in boxes):
        continue
    boxes.append(box)
    labels.append((cx, cy, name))
parts.append('</g><g id="labels" text-anchor="middle" paint-order="stroke" '
             'stroke="#0b0e13" stroke-width="5" stroke-linejoin="round">')
for cx, cy, name in labels:
    parts.append(f'<text x="{cx:.0f}" y="{cy + font * .35:.0f}" font-size="{font:.0f}" '
                 f'font-weight="700" fill="#fff">{esc(name)}</text>')
parts.append('</g>')

lx, ly = W * S + 30, 40
row = font * 2.5
parts.append(f'<g font-size="{font * .75:.0f}" fill="#d7dde5">'
             f'<text x="{lx}" y="{ly}" font-size="{font * 1.1:.0f}" font-weight="700">'
             f'手配置 CPU {W}×{H} の機能分布</text>')
ly += font * 1.5
parts.append(f'<text x="{lx}" y="{ly}" fill="#8b98a8">使用セル {used:,}（うち ROM {rom_cells:,} = '
             f'{100 * rom_cells / used:.0f}%、ブロック間の配線 {wire:,} = {100 * wire / used:.0f}%）</text>')
ly += font * 1.2
parts.append(f'<text x="{lx}" y="{ly}" fill="#8b98a8">ROM のセルは、そこに入っているマイクロ命令の担当で色分け</text>')
ly += font * 1.6
for i, (name, desc, colour, kind) in enumerate(regions):
    rid = i + 1
    if not count[rid]:
        continue
    if kind == 'block' and regions[i - 1][3] == 'rom':
        parts.append(f'<text x="{lx}" y="{ly:.0f}" font-weight="700" fill="#8b98a8">ROM 以外の回路</text>')
        ly += font * 1.3
    if i == 0:
        parts.append(f'<text x="{lx}" y="{ly:.0f}" font-weight="700" fill="#8b98a8">'
                     f'マイクロ ROM（命令ごとの動作）</text>')
        ly += font * 1.3
    parts.append(f'<rect x="{lx}" y="{ly - font * .7:.0f}" width="{font * .8:.0f}" '
                 f'height="{font * .8:.0f}" fill="{colour}"/>'
                 f'<text x="{lx + font * 1.2:.0f}" y="{ly:.0f}" font-weight="700">{esc(name)}'
                 f'<tspan font-weight="400" fill="#b8c2ce"> {count[rid]:,} セル '
                 f'({100 * count[rid] / used:.1f}%)</tspan></text>'
                 f'<text x="{lx + font * 1.2:.0f}" y="{ly + font * .9:.0f}" fill="#8b98a8">'
                 f'{esc(desc)}</text>')
    ly += row
parts.append(f'<rect x="{lx}" y="{ly - font * .7:.0f}" width="{font * .8:.0f}" height="{font * .8:.0f}" '
             f'fill="#2f5876"/><text x="{lx + font * 1.2:.0f}" y="{ly:.0f}" font-weight="700">'
             f'ブロック間の配線<tspan font-weight="400" fill="#b8c2ce"> {wire:,} セル '
             f'({100 * wire / used:.1f}%)</tspan></text>')
parts.append('</g></svg>\n')
svg = '\n'.join(parts)
out_svg.write_text(svg)
print(f'wrote {out_svg} ({len(svg) // 1024} KiB)')
for i, (name, _, _, _) in enumerate(regions):
    if count[i + 1]:
        print(f'  {name:<16} {count[i + 1]:>6} ({100 * count[i + 1] / used:.1f}%)')
print(f'  {"ブロック間の配線":<16} {wire:>6} ({100 * wire / used:.1f}%)')

if out_html:
    page = """<!doctype html><html lang="ja"><meta charset="utf-8"><title>手配置 CPU の機能分布</title>
<style>body{margin:0;background:#0b0e13;color:#d7dde5;font:13px system-ui,sans-serif;height:100vh;overflow:hidden}
#bar{position:fixed;top:8px;left:8px;z-index:1;background:#121821cc;padding:6px 10px;border-radius:6px}
#view{width:100vw;height:100vh;cursor:grab}#view svg{transform-origin:0 0;display:block}
label{margin-right:10px}</style>
<div id="bar"><label><input type="checkbox" id="c-bg" checked>背景</label>
<label><input type="checkbox" id="c-regions" checked>領域</label>
<label><input type="checkbox" id="c-labels" checked>文字</label>
<small>ホイールで拡大、ドラッグで移動、領域にカーソルで名前</small></div>
<div id="view">__SVG__</div>
<script>
const v=document.getElementById('view'),s=v.querySelector('svg');
for(const id of ['bg','regions','labels'])document.getElementById('c-'+id).onchange=e=>{document.getElementById(id).style.display=e.target.checked?'':'none'};
let k=Math.min(innerWidth/s.width.baseVal.value,innerHeight/s.height.baseVal.value),x=0,y=0,drag=null;
const put=()=>s.style.transform=`translate(${x}px,${y}px) scale(${k})`;put();
v.onwheel=e=>{e.preventDefault();const f=Math.exp(-e.deltaY*.0015);x=e.clientX-(e.clientX-x)*f;y=e.clientY-(e.clientY-y)*f;k*=f;put()};
v.onmousedown=e=>drag=[e.clientX-x,e.clientY-y];onmouseup=()=>drag=null;
onmousemove=e=>{if(drag){x=e.clientX-drag[0];y=e.clientY-drag[1];put()}};
</script>"""
    out_html.write_text(page.replace('__SVG__', svg))
    print(f'wrote {out_html}')
