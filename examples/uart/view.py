"""Generate a local placement viewer from --system UART output."""
from pathlib import Path
import ast
import json
import re
import struct
import sys
import zlib

src, dst = map(Path, sys.argv[1:3])
dst.mkdir(parents=True, exist_ok=True)
text = (src / 'ports.txt').read_text(encoding='utf8')
def line(key):
    return re.search('^' + key + ' (.*)', text, re.M)[1]
def ints(s):
    return list(map(int, re.findall(r'\d+', s)))
def pins(s):
    return re.findall(r'(?:Gate|Input)\(\d+\)', s)

w,h,period,observe,clock,top,ram,left = ints(line('system'))
bw,bh = ints(line('board'))[:2]
origins = iter(ast.literal_eval(line('origins')))
items = []
def tile(name, a,b, reads, writes, ticks):
    x,y = next(origins)
    items.append([name,x+left,y+top,a,b,reads,writes,ticks])

for i,t,r,q in re.findall(r'^block (\d+) ticks (\d+) in \[(.*?)\] .*? out \[(.*?)\]', text, re.M):
    with (src / f'block-{i}.ncg2dlut').open('rb') as f:
        a,b = struct.unpack('<QQ',f.read(32)[16:])
    tile(f'B{i}',a,b,pins(r),pins(q),int(t))
folded = '\ncone ' in text
for i,d,a,b,n,signals in re.findall(r'^cone (\d+) (\d+) (\d+) (\d+) (\d+) (.*)',text,re.M):
    tile(f'L{i}',int(a),int(b),pins(signals),[f'Gate({i})'],int(d))
for i,r,t in re.findall(r'^nor (\d+) (\S+) (\S+)',text,re.M):
    if folded:
        break
    tile(f'N{i}',1,4,[r,t],[f'Gate({i})'],1)
for q,r,t in re.findall(r'^timed (\S+) (\S+) (\S+)',text,re.M):
    tile('T'+str(ints(q)[0]),1,4,[r,t],[q],1)
outputs = ast.literal_eval(re.sub(r'(\w+\(\w+\))',r'"\1"',line('outputs')))
for k,(n,a,b,d,q) in enumerate(re.findall(r'^chain (\d+) (\d+) (\d+) (\S+) (\S+)',text,re.M)):
    tile(f'S{k}x{n}',int(a),int(b),pins(d),pins(q),0)
fused = set(pins(line('fused'))) if '\nfused ' in text else set()
mem = []
for row in re.findall(r'^storage .*',text,re.M):
    i,*_,lo,hi,start,end = ints(row)
    data = outputs[start:end]
    if 'Ram' in row:
        mem.append((i,data,[f'Input({j})' for j in range(lo,hi)]))
        continue
    kept = [(d,f'Input({n})') for d,n in zip(data,range(lo,hi)) if f'Input({n})' not in fused]
    for j in range(0,len(kept),8):
        part = kept[j:j+8]
        tile(f'R{i}.{j//8}',len(part)+1,4,[d for d,_ in part]+data[-1:],[q for _,q in part],0)
assert next(origins,None) is None
names = ['Register file','Program RAM','Tail RAM','Mailbox','Stack RAM']
rings = 'memory circulating' in text
def bank_height(words,bits):
    if not rings:
        return words*3
    first = 5+(words+6)//5
    for j in reversed(range(words.bit_length()-1)):
        if 1<<j >= first:
            first += 1+((1<<j)-first)//(3*bits+1)
    return first
for row in re.findall(r'^bank (.*)',text,re.M):
    device,base,n,x,a = ints(row)
    i,d,q = mem[device]
    items.append([f'{names[device]} · {base}–{base+n-1}',x,ram,a,bank_height(n,len(q)),d,q,-1])
ports = ['uart-ready','uart-error','commit','stopped']
for j,name in enumerate(ports):
    items.append([name,left+ast.literal_eval(line('south_x'))[j],h-1,1,1,[outputs[j]],[],-2])
items.append(['RX',left+ast.literal_eval(line('north_x'))[0],0,1,1,[],['Input(0)'],-2])
data = dict(w=w,h=h,period=period,observe=observe,clock=clock,top=top,ram=ram,left=left,bw=bw,bh=bh,items=items,rings=rings)
(dst/'data.js').write_text('const layout='+json.dumps(data)+';',encoding='utf8')
def chunk(tag,s):
    return struct.pack('>I',len(s))+tag+s+struct.pack('>I',zlib.crc32(tag+s))
def color(v):
    if not v:
        return 0
    v |= v>>32
    v |= v>>16
    v |= v>>8
    v |= v>>4
    return (v&15).bit_count()

palette = bytes.fromhex('10151e 496689 48bdba f3b755 f48178')
with (src/'system.ncg2dlut').open('rb') as f:
    f.seek(64)
    for y in range(0,h,2048):
        size = min(2048,h-y)
        raw = bytearray()
        for _ in range(size):
            raw.append(0)
            raw.extend(color(v) for v, in struct.iter_unpack('<Q',f.read(w*8)))
        header = struct.pack('>IIBBBBB',w,size,8,3,0,0,0)
        (dst/f'{y}.png').write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',header)+chunk(b'PLTE',palette)+chunk(b'IDAT',zlib.compress(raw,2))+chunk(b'IEND',b''))
page = Path(__file__).with_name('view.html').read_text(encoding='utf8')
if rings:
    page = page.replace("CPU-04","CPU-06").replace("論理 B","NOR N").replace("B12、","N12、").replace("配置試作","循環RAM")
if folded:
    page=page.replace('CPU-06','CPU-07').replace('NOR N','LUT L').replace('N12、','L12、')
if '\nboundary ' in text:
    page=page.replace('CPU-06','CPU-07B').replace('NOR N','論理 B・制御 T').replace('N12、','B12、')
if '\nsouth_reads ' in text or len(ast.literal_eval(line('north_x'))) == 3 and rings and '\nboundary ' in text:
    page=page.replace('RAM応答保持・分配','クロック分配').replace('アドレス・書込・読出','RAM応答保持・双方向バス')
if re.fullmatch(r'CPU-\d+[A-Z]?',dst.name):
    page=re.sub(r'CPU-\d+[A-Z]?',dst.name,page)
(dst/'index.html').write_text(page,encoding='utf8')
