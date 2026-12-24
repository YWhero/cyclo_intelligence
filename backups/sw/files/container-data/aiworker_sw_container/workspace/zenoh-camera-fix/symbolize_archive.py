import io,struct,json,sys
sys.path.insert(0,'/workspace/zenoh-camera-fix/pytools')
from elftools.elf.elffile import ELFFile
base='/opt/ros/jazzy/opt/zenoh_cpp_vendor/lib/libzenohc'
# Old load base derived from exported ze_advanced_publisher_put and its .so offset.
import re
pcs=sorted({int(x,16)-0xffffbc6c0000 for x in re.findall(r'0x([0-9a-f]+) in .*?libzenohc.so',open('/workspace/zenoh-camera-fix/incident-stack.txt').read())})

def norm(data):
 out=[]
 for (x,) in struct.iter_unpack('<I',data[:len(data)//4*4]):
  if x&0x7c000000==0x14000000:x&=0xfc000000 # B/BL relocation
  elif x&0x9f000000 in (0x90000000,0x10000000):x&=0x9f00001f # ADR/P
  out.append(x)
 return struct.pack('<'+'I'*len(out),*out)
with open(base+'.so','rb') as f:
 elf=ELFFile(f);sec=elf.get_section_by_name('.text');data=sec.data();addr=sec['sh_addr']
 patterns={p:norm(data[p-addr-32:p-addr]) for p in pcs}
ar=open(base+'.a','rb').read();pos=8;matches={hex(p):[] for p in pcs}
while pos+60<=len(ar):
 hdr=ar[pos:pos+60];size=int(hdr[48:58]);raw=ar[pos+60:pos+60+size];pos+=60+size+(size%2)
 if not raw.startswith(b'\x7fELF'):continue
 try:e=ELFFile(io.BytesIO(raw))
 except Exception:continue
 for sec in e.iter_sections():
  if not sec['sh_flags']&4 or sec['sh_size']<32:continue
  normalized=norm(sec.data())
  for p,pat in patterns.items():
   at=normalized.find(pat)
   if at>=0:matches[hex(p)].append({'section':sec.name,'return_offset':at+32})
print(json.dumps(matches,indent=2))
