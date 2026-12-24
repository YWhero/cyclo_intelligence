from pathlib import Path
import datetime, json, urllib.request, urllib.parse, xml.etree.ElementTree as ET, re
base='http://127.0.0.1:7080/api/navigation/missions/map_1201'
def api(suffix='',body=None,**kwargs):
    url=base+suffix+'?'+urllib.parse.urlencode(dict(mission_name='BGF_Final',**kwargs))
    req=urllib.request.Request(url,**({} if body is None else {'data':json.dumps(body).encode(),'method':'PUT','headers':{'Content-Type':'application/json'}}))
    with urllib.request.urlopen(req,timeout=10) as res:
        return json.load(res)
manifest=api()
revision=manifest['revision']
wp={i:next(w for w in manifest['waypoints'] if w['label']==f'Waypoint {i}') for i in (1,2,3)}
def fetch(i):
    data=api('/bt',path=wp[i]['local_bt'])
    assert data['revision']==revision and data['exists'] and data['path']==f'locals/waypoint_{i}/main.xml'
    return data['content']
def main(doc):
    root=ET.fromstring(doc)
    assert root.get('main_tree_to_execute')=='MainTree'
    return root.find('./BehaviorTree[@ID="MainTree"]/Sequence')
def names(seq):
    return [e.get('name') for e in seq]
def section(xml):
    found=re.findall(r'^      <Sequence name="Inference"[^>]*>.*?^      </Sequence>\n',xml,flags=re.M|re.S)
    assert len(found)==1
    return found[0]
xml={i:fetch(i) for i in wp}
old=['ArucoDock_1','JointControl_2','JointControl_4','DockRetreat_1']
new=old[:2]+['Inference']+old[2:]
assert names(main(xml[1]))==new
src=section(xml[1])
seq=ET.fromstring(src)
assert len(list(seq.iter()))==7 and [n.get('command',n.tag) for n in seq]==['LOAD','RESUME','ArmStateGate','RESUME','ArmStateGate','STOP']
backup=Path(__file__).parent/f'before-r{revision}'
backup.mkdir(exist_ok=True)
(backup/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
for i,text in xml.items():
    (backup/f'waypoint_{i}.xml').write_text(text)
proposed={}
for i in (2,3):
    if names(main(xml[i]))==new and section(xml[i])==src:continue
    assert names(main(xml[i]))==old
    where='      <JointControl name="JointControl_4"'
    assert xml[i].count(where)==1
    proposed[i]=xml[i].replace(where,src+where)
    assert names(main(proposed[i]))==new and proposed[i].replace(src,'')==xml[i]
    assert len(list(ET.fromstring(proposed[i]).iter()))==len(list(ET.fromstring(xml[i]).iter()))+7
for i,text in proposed.items():
    assert fetch(1)==xml[1] and fetch(i)==xml[i]
    result=api('/bt',dict(waypoint_id=wp[i]['id'],path=wp[i]['local_bt'],content=text,expected_revision=revision))
    assert result['revision']==revision+1
    revision=result['revision']
    assert fetch(i)==text
    print(f'Waypoint {i}: saved and read back, revision {revision}')
for i in wp:
    text=fetch(i)
    assert section(text)==src and names(main(text))==new
    assert (text if i==1 else text.replace(src,''))==xml[i] or text==xml[i]
    print(i, names(main(text)), 'marker',main(text)[0].get('marker_id'), 'pending',len(ET.fromstring(text).findall('BehaviorTree'))-1)
current=api()
assert current['revision']==revision
assert {**manifest,'revision':revision}==current
print('Identical inference subtrees, manifest unchanged except revision. Backup',backup)
