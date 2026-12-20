"""Show which part of the CPU each board region computes, as an SVG.

    python3 scripts/region_view.py DIR OUT.svg [OUT.html]

DIR is a board dump (NCG_BOARD_DUMP) that also holds `tiles.src` (source
gates per tile, written with the dump) and `units.tsv` (where each module
or func sits among the source gates, from `cli/examples/provenance.rs`).
Each source gate takes the smallest listed unit containing it; each tile
takes the unit of most of its gates (register tiles: of the gates that
drive them). The board image is the background, wires are left out of the
overlay, and the area around each unit's tiles is filled and labelled.
"""
import base64
import json
import struct
import sys
import zlib
from collections import Counter, deque
from pathlib import Path

src = Path(sys.argv[1])
out_svg = Path(sys.argv[2])
out_html = Path(sys.argv[3]) if len(sys.argv) > 3 else None

# Declaration (last path segment) -> group. A gate takes the smallest
# listed declaration containing it; unlisted gates fall back to "other".
GROUPS = {
    # key: (label, description, colour)
    'fetch': ('命令フェッチ', 'PC から命令語を選んで取り込む', '#4e79a7'),
    'boot': ('ブートROM', '0x0–0x7f の起動命令', '#17becf'),
    'pc': ('PC 計算', '相対 PC と物理 PC の変換', '#59a14f'),
    'issue': ('発行・完了', '命令窓、完了パルス、停止判定', '#9c755f'),
    'dispatch': ('結果の選択', '実行部の結果・次 PC・書き込み要求を選ぶ', '#bab0ac'),
    'base': ('基本命令', 'ADDI・SD・JAL・SLLI など', '#edc948'),
    'control': ('分岐・ジャンプ', 'AUIPC・Bxx・JALR', '#f28e2b'),
    'load': ('LD', '64 ビットロードとアドレス検査', '#e15759'),
    'subword': ('部分アクセス', 'LB/LH と SB/SH/SW', '#ff9da7'),
    'logic': ('XOR・SLTU', '', '#b07aa1'),
    'alu': ('ALU', '加減算・論理演算・シフト', '#d37295'),
    'store': ('SD 書き込み許可', 'ストア先のアドレス判定', '#8cd17d'),
    'mul': ('乗算器', 'MUL・MULHU の逐次乗算', '#499894'),
    'ram': ('RAM 周辺', 'アドレス変換と書き込み時刻（本体は別）', '#bcbd22'),
    'uart': ('UART・MMIO', '受信とポート選択', '#a0cbe8'),
    'other': ('その他', 'バス選択など', '#79706e'),
}
UNITS = {
    'uart-firmware-machine': 'fetch',
    'uart-app-fetch-address': 'fetch',
    'uart-boot-fetch': 'boot',
    'uart-pc-offset': 'pc',
    'uart-absolute-pc': 'pc',
    'firmware-engine': 'issue',
    'instruction-window': 'issue',
    'firmware-retire': 'issue',
    'firmware-dispatch': 'dispatch',
    'execute-boot': 'base',
    'execute-control': 'control',
    'execute-load': 'load',
    'execute-subword': 'subword',
    'execute-logic': 'logic',
    'execute-alu': 'alu',
    'firmware-full-store-access': 'store',
    'firmware-multiply': 'mul',
    'uart-ram': 'ram',
    'uart-boot-mmio': 'uart',
}

meta = json.loads((src / 'board.json').read_text())
W, H = meta['width'], meta['height']
cells = (src / 'board.cells').read_bytes()
assert len(cells) == W * H, 'board.cells does not match board.json'
tile_src = (src / 'tiles.src').read_text().split('\n')
assert len(tile_src) >= len(meta['tiles']), 'tiles.src does not match board.json'

total = 0
spans = []
for line in (src / 'units.tsv').read_text().splitlines():
    name, n, starts = line.split('\t')
    if name == '#total':
        total = int(n)
        continue
    group = UNITS.get(name.rsplit('::', 1)[-1])
    if group:
        spans += [(int(n), int(s), group) for s in starts.split(',')]
label = ['other'] * total
for n, s, group in sorted(spans, reverse=True):  # smaller spans win
    label[s:s + n] = [group] * n

tiles = []
for (name, x, y, w, h, ticks, nin, nout), line in zip(meta['tiles'], tile_src):
    mix = Counter(label[int(g)] for g in line.split() if int(g) < total)
    group = mix.most_common(1)[0][0] if mix else None
    tiles.append(dict(name=name, x=x, y=y, w=w, h=h, ticks=ticks, group=group,
                      mix=mix, reg=name.startswith('R')))

# Regions: a coarse grid. Each grid cell with tiles takes the group with
# the most tile area there; cells next to it are filled too so that
# neighbouring tiles of one group join into one region.
G = max(16, round(max(W, H) / 70))
gw, gh = (W + G - 1) // G, (H + G - 1) // G
weight = {}
for t in tiles:
    if t['group'] is None:
        continue
    k = ((t['x'] + t['w'] // 2) // G, (t['y'] + t['h'] // 2) // G)
    weight.setdefault(k, Counter())[t['group']] += t['w'] * t['h']
owner = {k: c.most_common(1)[0][0] for k, c in weight.items()}
grown = dict(owner)
for (cx, cy), g in owner.items():
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            k = (cx + dx, cy + dy)
            if k in owner or not (0 <= k[0] < gw and 0 <= k[1] < gh):
                continue
            votes = Counter(owner[n] for n in [(k[0] + a, k[1] + b) for a in (-1, 0, 1)
                                                for b in (-1, 0, 1)] if n in owner)
            grown[k] = votes.most_common(1)[0][0]


def components(group):
    todo = {k for k, g in grown.items() if g == group}
    while todo:
        first = todo.pop()
        comp, queue = [first], deque([first])
        while queue:
            cx, cy = queue.popleft()
            for k in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                if k in todo:
                    todo.remove(k)
                    comp.append(k)
                    queue.append(k)
        yield comp


# Background: the board, dimmed, so the overlay stays readable.
palette = bytes.fromhex('000000' + '262a30' * 4 + '000000' * 3 + '5a5f68' * 5)
raw = b''.join(b'\0' + cells[y * W:(y + 1) * W] for y in range(H))


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))


png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 3, 0, 0, 0))
       + chunk(b'PLTE', palette) + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))

esc = lambda s: s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
stats = {g: dict(tiles=0, regs=0, cells=0, gates=0, box=None) for g in GROUPS}
for g in label:
    stats[g]['gates'] += 1
for t in tiles:
    if t['group'] is None:
        continue
    s = stats[t['group']]
    s['regs' if t['reg'] else 'tiles'] += 1
    s['cells'] += t['w'] * t['h']
    b = (t['x'], t['y'], t['x'] + t['w'], t['y'] + t['h'])
    s['box'] = b if s['box'] is None else (min(s['box'][0], b[0]), min(s['box'][1], b[1]),
                                            max(s['box'][2], b[2]), max(s['box'][3], b[3]))

LEGEND = 620  # legend column width, in board cells
font = max(18, round(H / 90))
parts = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W + LEGEND} {H}" '
         f'width="{W + LEGEND}" height="{H}" font-family="system-ui,sans-serif">',
         f'<rect width="{W + LEGEND}" height="{H}" fill="#0b0e13"/>',
         f'<image id="bg" href="data:image/png;base64,{base64.b64encode(png).decode()}" '
         f'width="{W}" height="{H}" style="image-rendering:pixelated"/>',
         '<g id="regions" fill-opacity=".30">']
candidates = []
for g, (name, desc, colour) in GROUPS.items():
    comps = list(components(g))
    if not comps:
        continue
    d = ''.join(f'M{cx * G} {cy * G}h{G}v{G}h-{G}z' for c in comps for cx, cy in c)
    parts.append(f'<path fill="{colour}" d="{d}"><title>{esc(name)}</title></path>')
    comps.sort(key=len, reverse=True)
    for rank, c in enumerate(comps[:3]):
        if rank and len(c) < 4:
            break
        # Anchor on the region's own cell nearest its centroid.
        mx = sum(k[0] for k in c) / len(c)
        my = sum(k[1] for k in c) / len(c)
        ax, ay = min(c, key=lambda k: (k[0] - mx) ** 2 + (k[1] - my) ** 2)
        candidates.append((len(c), rank, ax * G + G / 2, ay * G + G / 2, name,
                           desc if rank == 0 else ''))
# Larger regions first; drop a label that would overlap one already placed.
labels, boxes = [], []
for size, rank, cx, cy, name, desc in sorted(candidates, key=lambda c: (c[1], -c[0])):
    half = max(len(name) * font, len(desc) * font * .62) / 2
    box = (cx - half, cy - font, cx + half, cy + (font * 1.3 if desc else font * .3))
    if any(box[0] < b[2] and b[0] < box[2] and box[1] < b[3] and b[1] < box[3] for b in boxes):
        continue
    boxes.append(box)
    labels.append((cx, cy, name, desc))
parts.append('</g><g id="tiles">')
for t in tiles:
    colour = GROUPS[t['group']][2] if t['group'] else '#444'
    mix = ', '.join(f'{GROUPS[g][0]} {n}' for g, n in t['mix'].most_common(3))
    kind = 'レジスタ' if t['reg'] else '論理区画'
    dash = ' stroke="#fff" stroke-width="1" stroke-dasharray="2 2"' if t['reg'] else ''
    parts.append(f'<rect x="{t["x"]}" y="{t["y"]}" width="{t["w"]}" height="{t["h"]}" '
                 f'fill="{colour}"{dash}><title>{t["name"]} {kind} {t["w"]}×{t["h"]}'
                 f'\n{esc(mix)}</title></rect>')
parts.append('</g><g id="labels" text-anchor="middle" paint-order="stroke" '
             'stroke="#0b0e13" stroke-width="6" stroke-linejoin="round">')
for cx, cy, name, desc in labels:
    parts.append(f'<text x="{cx:.0f}" y="{cy:.0f}" font-size="{font}" font-weight="700" '
                 f'fill="#fff">{esc(name)}</text>')
    if desc:
        parts.append(f'<text x="{cx:.0f}" y="{cy + font * 1.1:.0f}" font-size="{font * .62:.0f}" '
                     f'fill="#e6e6e6">{esc(desc)}</text>')
parts.append('</g>')

# Legend: per group, tiles, cells and how far its tiles spread.
lx, ly, row = W + 30, 40, font * 2.6
parts.append(f'<g font-size="{font * .7:.0f}" fill="#d7dde5">'
             f'<text x="{lx}" y="{ly}" font-size="{font:.0f}" font-weight="700">'
             f'盤面 {W}×{H} の機能分布（配線は省略）</text>')
ly += font * 1.6
parts.append(f'<text x="{lx}" y="{ly}" fill="#8b98a8">点線枠はレジスタ。広がり = その機能の区画を囲む矩形の面積 / 盤面</text>')
ly += font * 1.4
for g, (name, desc, colour) in GROUPS.items():
    s = stats[g]
    if not s['tiles'] and not s['regs']:
        continue
    b = s['box']
    spread = (b[2] - b[0]) * (b[3] - b[1]) / (W * H)
    parts.append(f'<rect x="{lx}" y="{ly - font * .7:.0f}" width="{font * .8:.0f}" '
                 f'height="{font * .8:.0f}" fill="{colour}"/>'
                 f'<text x="{lx + font * 1.2:.0f}" y="{ly:.0f}" font-weight="700">{esc(name)}'
                 f'<tspan font-weight="400" fill="#8b98a8"> {esc(desc)}</tspan></text>'
                 f'<text x="{lx + font * 1.2:.0f}" y="{ly + font * .9:.0f}" fill="#b8c2ce">'
                 f'NOR {s["gates"]:,} · 区画 {s["tiles"]} · レジスタ {s["regs"]} · '
                 f'セル {s["cells"]:,} · 広がり {spread:.0%}</text>')
    ly += row
parts.append('</g></svg>\n')
svg = '\n'.join(parts)
out_svg.write_text(svg)
print(f'wrote {out_svg} ({len(svg) // 1024} KiB)')

if out_html:
    page = """<!doctype html><html lang="ja"><meta charset="utf-8"><title>機能分布</title>
<style>body{margin:0;background:#0b0e13;color:#d7dde5;font:13px system-ui,sans-serif;height:100vh;overflow:hidden}
#bar{position:fixed;top:8px;left:8px;z-index:1;background:#121821cc;padding:6px 10px;border-radius:6px}
#view{width:100vw;height:100vh;cursor:grab}#view svg{transform-origin:0 0;display:block}
label{margin-right:10px}</style>
<div id="bar"><label><input type="checkbox" id="c-bg" checked>背景</label>
<label><input type="checkbox" id="c-regions" checked>領域</label>
<label><input type="checkbox" id="c-tiles" checked>区画</label>
<label><input type="checkbox" id="c-labels" checked>文字</label>
<small>ホイールで拡大、ドラッグで移動、区画にカーソルで内訳</small></div>
<div id="view">__SVG__</div>
<script>
const v=document.getElementById('view'),s=v.querySelector('svg');
for(const id of ['bg','regions','tiles','labels'])document.getElementById('c-'+id).onchange=e=>{document.getElementById(id).style.display=e.target.checked?'':'none'};
let k=Math.min(innerWidth/s.width.baseVal.value,innerHeight/s.height.baseVal.value),x=0,y=0,drag=null;
const put=()=>s.style.transform=`translate(${x}px,${y}px) scale(${k})`;put();
v.onwheel=e=>{e.preventDefault();const f=Math.exp(-e.deltaY*.0015);x=e.clientX-(e.clientX-x)*f;y=e.clientY-(e.clientY-y)*f;k*=f;put()};
v.onmousedown=e=>drag=[e.clientX-x,e.clientY-y];onmouseup=()=>drag=null;
onmousemove=e=>{if(drag){x=e.clientX-drag[0];y=e.clientY-drag[1];put()}};
</script>"""
    out_html.write_text(page.replace('__SVG__', svg))
    print(f'wrote {out_html}')
for g, (name, _, _) in GROUPS.items():
    s = stats[g]
    if s['tiles'] or s['regs']:
        b = s['box']
        print(f'  {name:<10} NOR {s["gates"]:>6}  tiles {s["tiles"]:>3}  regs {s["regs"]:>3}  '
              f'cells {s["cells"]:>6}  bbox {b[2] - b[0]}x{b[3] - b[1]}')
