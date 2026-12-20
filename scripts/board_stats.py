#!/usr/bin/env python3
"""Where the board area goes, from an output directory of the CLI.

  ncg22ncg2dlut --profile release --join 16 --split 128 PROJECT.toml DIR
  scripts/board_stats.py DIR

Prints the cell classes, the use of the four output directions, routed
length against the half perimeter of every signal, the signal classes by
driver and load, and the signals crossing each board midline.
Tiles: B logic block, S shift-register chain, R register, X board edge.
"""
import collections, re, struct, sys
import numpy as np

D = sys.argv[1]
N, E, S, W = 1, 2, 4, 8

def lut(path):
    b = open(path, 'rb').read()
    w, h = struct.unpack_from('<QQ', b, 16)
    return np.frombuffer(b, dtype='<u8', count=w * h, offset=64).reshape(h, w)

def wires(s):
    return re.findall(r'(?:Input|Gate|Constant)\([^)]*\)', s)

def ports(s):
    return [(m[0], int(m[1])) for m in re.findall(r'side: (\w+), offset: (\d+)', s)]

L, tiles, storage, chains, fused = {}, [], [], [], set()
for line in open(D + '/ports.txt'):
    k = line.split(' ', 1)[0]
    if k == 'block':
        m = re.match(r'block (\d+) ticks \d+ in (\[.*?\]) (\[.*?\]) out (\[.*?\]) (\[.*\])', line)
        a = lut(f'{D}/block-{m[1]}.ncg2dlut')
        tiles.append(dict(kind='B', w=a.shape[1], h=a.shape[0], luts=a,
                          ins=[(*p, w) for p, w in zip(ports(m[3]), wires(m[2]))],
                          outs=[(*p, w) for p, w in zip(ports(m[5]), wires(m[4]))]))
    elif k == 'storage':
        m = re.match(r'storage \d+ (\w+).*read (\d+)\.\.(\d+) drive (\d+)\.\.(\d+)', line)
        storage.append((m[1], *map(int, m.groups()[1:])))
    elif k == 'chain' and (m := re.match(r'chain (\d+) (\d+) (\d+) (\S+) (\S+)', line)):
        chains.append((int(m[2]), int(m[3]), m[4], m[5]))
    elif k == 'fused':
        fused = set(wires(line))
    elif k in ('outputs', 'north', 'south') and '[' in line:
        L[k] = wires(line)
    elif k in ('north_x', 'south_x'):
        L[k] = [int(v) for v in re.findall(r'\d+', line)]
    elif k == 'origins':
        L[k] = [(int(a), int(b)) for a, b in re.findall(r'\((\d+), (\d+)\)', line)]
for w, h, d, q in chains:
    # Data enters at the top; the state leaves below an odd stack count.
    end = 'South' if w == 2 or (w // 2) % 2 else 'North'
    tiles.append(dict(kind='S', w=w, h=h, ins=[('North', 1, d)], outs=[(end, w - 1, q)]))
for kind, r0, r1, d0, d1 in storage:
    if kind != 'Latch':
        continue
    drive = L['outputs'][d0:d1]
    kept = [(d, f'Input({i})') for d, i in zip(drive, range(r0, r1)) if f'Input({i})' not in fused]
    for c in range(0, len(kept), 8):
        part = kept[c:c + 8]
        tiles.append(dict(kind='R', w=len(part) + 1, h=4,
                          ins=[('North', 0, drive[-1])] + [('North', x + 1, d) for x, (d, _) in enumerate(part)],
                          outs=[('South', x + 1, q) for x, (_, q) in enumerate(part)]))
assert len(tiles) == len(L['origins']), (len(tiles), len(L['origins']))
for t, (x, y) in zip(tiles, L['origins']):
    t['x'], t['y'] = x, y
board = lut(D + '/board.ncg2dlut')
H, Wd = board.shape

def pin(t, side, off):
    x, y, w, h = t['x'], t['y'], t['w'], t['h']
    return {'North': (x + off, y - 1), 'South': (x + off, y + h),
            'West': (x - 1, y + off), 'East': (x + w, y + off)}[side]

nets = collections.defaultdict(lambda: dict(src=None, loads=[]))
for i, t in enumerate(tiles):
    for s, o, w in t['outs']:
        nets[w]['src'] = (i, pin(t, s, o))
    for s, o, w in t['ins']:
        if not w.startswith('Constant'):
            nets[w]['loads'].append((i, pin(t, s, o)))
for w, x in zip(L['north'], L['north_x']):
    if nets[w]['src'] is None:
        nets[w]['src'] = (-1, (x, 0))
for w, x in zip(L['south'], L['south_x']):
    if not w.startswith('Constant'):
        nets[w]['loads'].append((-1, (x, H - 1)))
nets = {w: n for w, n in nets.items() if n['src'] is not None and n['loads']}

def used(a):
    """Directions that some input pattern drives HIGH."""
    o = np.zeros(a.shape, dtype=np.uint8)
    for p in range(16):
        o |= ((a >> np.uint64(4 * p)) & np.uint64(15)).astype(np.uint8)
    return o

ones = np.array([bin(i).count('1') for i in range(16)])
o = used(board)
inside = np.zeros(board.shape, bool)
for t in tiles:
    inside[t['y']:t['y'] + t['h'], t['x']:t['x'] + t['w']] = True
out = ~inside
area = Wd * H
kinds = collections.Counter(t['kind'] for t in tiles)
print(f'board {Wd}x{H} = {area}; tiles {dict(kinds)}; signals {len(nets)}')
logic = wire = 0
projections = {0xAAAA, 0xCCCC, 0xF0F0, 0xFF00}
for t in tiles:
    if t['kind'] != 'B':
        continue
    for v in map(int, t['luts'].ravel()):
        if v:
            f = [sum(((v >> (4 * p + d)) & 1) << p for p in range(16)) for d in range(4)]
            if all(x == 0 or x in projections for x in f):
                wire += 1
            else:
                logic += 1
pct = lambda v: f'{v} ({100 * v / area:.2f}%)'
print('cells: inside tiles', pct(int(inside.sum())), '| outside wires', pct(int((out & (o != 0)).sum())),
      '| outside empty', pct(int((out & (o == 0)).sum())))
print(f'blocks: logic cells {logic}, wire cells {wire}')
hz, vt = (o & (E | W)) != 0, (o & (N | S)) != 0
print('outside wires: horizontal only', int((out & hz & ~vt).sum()), '| vertical only', int((out & vt & ~hz).sum()),
      '| both axes', int((out & hz & vt).sum()))
slots = int(ones[o[out]].sum())
print(f'direction slots used outside: {slots} of {4 * int(out.sum())} = {slots / out.sum():.2f} per cell')

rows = collections.defaultdict(lambda: [0, 0, 0])
hx = hy = 0
cx, cy = np.zeros(Wd + 1, int), np.zeros(H + 1, int)
for n in nets.values():
    pts = [n['src'][1]] + [l[1] for l in n['loads']]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    dx, dy = max(xs) - min(xs), max(ys) - min(ys)
    hx += dx
    hy += dy
    cx[min(xs)] += 1
    cx[max(xs)] -= 1
    cy[min(ys)] += 1
    cy[max(ys)] -= 1
    kind = lambda i: 'X' if i < 0 else tiles[i]['kind']
    r = rows[(kind(n['src'][0]), ''.join(sorted({kind(l[0]) for l in n['loads']})))]
    r[0] += 1
    r[1] += len(n['loads'])
    r[2] += dx + dy
print(f'half perimeter: x {hx} ({hx / Wd:.0f} board widths), y {hy} ({hy / H:.0f} board heights); '
      f'routed {slots} = {slots / (hx + hy):.2f} x')
print('signals by (driver, loads): count, pins, half perimeter')
for k, v in sorted(rows.items(), key=lambda x: -x[1][2]):
    print(f'  {k[0]}->{k[1]:<3} {v[0]:>5} {v[1]:>6} {v[2]:>8} {100 * v[2] / (hx + hy):5.1f}%')
cx, cy = np.cumsum(cx), np.cumsum(cy)
print(f'signals crossing a vertical line: middle {cx[Wd // 2]}, max {cx.max()}; '
      f'a horizontal line: middle {cy[H // 2]}, max {cy.max()}')
