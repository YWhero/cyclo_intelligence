import hashlib,json,pathlib,sys
m=pathlib.Path(sys.argv[1])
d=json.load(open('/tmp/guided-sw-blobs.json'))
hashes={}
for item in d['siblings']:
 name=item['rfilename']
 f=m/name
 assert f.stat().st_size==item['size'], name
 if 'lfs' not in item:
    data=f.read_bytes()
    assert hashlib.sha1(b'blob %d\0'%len(data)+data).hexdigest()==item['blobId'], name
    sha=hashlib.sha256(data).hexdigest()
 else:
    sha=item['lfs']['sha256']
 if (name.endswith('.py') or name.startswith('processor/') or name in ('config.json','retained.json','vlm.safetensors','da3.safetensors') or name.endswith('/sha256.json')):
    hashes[name]=sha
for step in (7000,10000):
 for f,h in json.load(open(m/f'checkpoint-{step}/sha256.json')).items():
    assert h==next(x['lfs']['sha256'] for x in d['siblings'] if x['rfilename']==f'checkpoint-{step}/{f}')
pathlib.Path('runtime/guidedvla_sha256.json').write_text(json.dumps(hashes,indent=2,sort_keys=True)+'\n')
print(d['sha'],len(hashes),flush=True)
for item in d['siblings']:
 if 'lfs' in item:
    s=hashlib.sha256()
    with open(m/item['rfilename'],'rb') as fp:
        for buf in iter(lambda:fp.read(4194304),b''):s.update(buf)
    assert s.hexdigest()==item['lfs']['sha256'],item
print('Verified',len(d['siblings']))
