from pathlib import Path
import json, os, shutil, urllib.request, hashlib
stage = Path('/root/ttg-sw-20261217')
web = stage/'ui/build'
live = Path('/usr/share/nginx/html')
prior = stage/'previous-ui'
previous = Path('/root/led-mode-7080/web')
for rel in ('asset-manifest.json', 'index.html', 'cyclo-config.js'):
    assert (live/rel).read_bytes() == (previous/rel).read_bytes(), rel
assert (web/'cyclo-config.js').read_bytes() == (live/'cyclo-config.js').read_bytes()
manifest=json.loads((web/'asset-manifest.json').read_text())['files']
js=''.join((web/url.lstrip('/')).read_text() for url in manifest.values() if url.endswith('.js'))
for label in ['ttg_threshold_frames','/groot/ttg','/mnt/ssd/models','Control mode: ', 'Model download progress', '/control/status', '/huggingface/download_progress','Current TTG']:
    assert label in js, label
prior.mkdir(exist_ok=True)
for name in ('asset-manifest.json','index.html','cyclo-config.js'):
    shutil.copy2(live/name,prior/name)
added=[]
for src in (web/'static').rglob('*'):
    if src.is_file():
        rel=src.relative_to(web)
        dest=live/rel
        if not dest.exists():
            dest.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(src,dest)
            dest.chmod(0o644)
            added.append(str(rel))
        assert src.read_bytes()==dest.read_bytes(), str(rel)
(stage/'added-assets.txt').write_text('\n'.join(added))
def fetch(url):
    with urllib.request.urlopen('http://127.0.0.1:7080'+url, timeout=8) as r:
        return r.read()
for url in manifest.values():
    if url.startswith('/static/'):
        assert fetch(url)==(web/url.lstrip('/')).read_bytes(),url
for name in ('asset-manifest.json','index.html'):
    temp=live/(name+'.ttg-next')
    shutil.copyfile(web/name,temp)
    temp.chmod(0o644)
    os.replace(temp,live/name)
assert fetch('/')==(web/'index.html').read_bytes()
assert fetch('/asset-manifest.json')==(web/'asset-manifest.json').read_bytes()
assert manifest['main.js'] in fetch('/').decode()
print('Verified HTTP 7080',manifest['main.js'],manifest['main.css'],len(added),'new files')
