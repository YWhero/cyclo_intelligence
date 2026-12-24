"""Read-only v2.1 adapter for the exact existing Molmo train/validation split."""
import json
from pathlib import Path
import cv2
import numpy as np
import pyarrow.parquet as pq
import torch
from sh5_data import SH5Arrays, SH5WindowDataset, anchors_for, build_image_cache, compute_normalization_stats
from sh5_model import JOINT_LOWER, JOINT_UPPER
from training_common import atomic_json, atomic_torch_save, sha256

ROOT = Path(__file__).resolve().parent.parent
WORK = ROOT.parents[2]
DATA = WORK / 'Isaac-GR00T-ttg/datasets/task905_943'
RUN = ROOT / 'run'
JOINTS = [f'arm_{s}_joint{i}' for s in ('l','r') for i in range(1,8)] + [f'finger_{s}_joint{i}' for s in ('l','r') for i in range(1,21)]
CAMERA = 'observation.images.rgb.cam_left_head'

class Arrays(SH5Arrays):
    @classmethod
    def load(cls, root):
        root = Path(root)
        info = json.loads((root/'meta/info.json').read_text())
        assert info['fps'] == 30 and info['robot_type'] == 'ffw_sh5_rev1'
        assert info['features']['action']['names'] == JOINTS
        assert info['features']['observation.state']['names'] == JOINTS
        states=[]; actions=[]; touch=[]; episodes=[]; frames=[]; tasks=[]; videos=[]; counts=[]; ranges={}
        cursor=0
        for ep in range(info['total_episodes']):
            p=root/info['data_path'].format(episode_chunk=ep//1000,episode_index=ep)
            d=pq.read_table(p).to_pydict(); n=len(d['frame_index'])
            assert np.array_equal(d['frame_index'],np.arange(n)) and set(d['episode_index'])=={ep}
            assert set(d['task_index']) <= {0,1} and len(set(d['task_index']))==1
            assert np.allclose(d['timestamp'],np.arange(n)/30,atol=.002)
            states.append(np.asarray(d['observation.state'],np.float32));actions.append(np.asarray(d['action'],np.float32))
            touch.append(np.concatenate((d['observation.tactile.left'],d['observation.tactile.right']),axis=1).astype(np.float32))
            episodes.extend(d['episode_index']);frames.extend(d['frame_index']);tasks.extend(d['task_index'])
            v=root/info['video_path'].format(episode_chunk=ep//1000,episode_index=ep,video_key=CAMERA)
            cap=cv2.VideoCapture(str(v)); header=(int(cap.get(cv2.CAP_PROP_FRAME_COUNT)),cap.get(cv2.CAP_PROP_FPS),int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)));cap.release()
            assert header==(n,30.,1280,720),(v,header,n)
            videos.append(v);counts.append(n);ranges[ep]=(cursor,cursor+n);cursor+=n
        st=np.concatenate(states);ac=np.concatenate(actions);ta=np.concatenate(touch)
        assert st.shape==ac.shape==(info['total_frames'],54) and ta.shape==(len(st),90)
        assert all(np.isfinite(x).all() for x in (st,ac,ta))
        obj=cls(root,st,ac,ta,np.zeros_like(ta),np.asarray(episodes),np.asarray(frames),ranges,videos,counts)
        obj.tasks=np.asarray(tasks,dtype=np.int64)
        obj.raw_action=ac.copy()
        # Explicit, audited target projection; source Parquet is never modified.
        obj.action=np.maximum(JOINT_LOWER.numpy()+1e-5,np.minimum(JOINT_UPPER.numpy()-1e-5,ac))
        return obj

    def pressure(self, indices):
        # Keep the recorded raw values. No invented free-space calibration.
        return self.tactile_raw[indices]

class Dataset(SH5WindowDataset):
    def __getitem__(self,index):
        b=super().__getitem__(index)
        a=int(self.anchors[index]); task=int(self.arrays.tasks[a])
        b['task_id']=torch.tensor(task)
        b['task_onehot']=torch.nn.functional.one_hot(b['task_id'],2).float()
        raw=self.arrays.tactile_raw[a+np.arange(18)]
        dynamic=(np.abs(raw-self.arrays.tactile_raw[a])>5).reshape(18,2,45).sum(-1)>=3
        b['tactile_contact_mask']=torch.from_numpy(dynamic)
        return b

def load_datasets(augment=True):
    stats=torch.load(RUN/'normalization_stats.pt',weights_only=True)
    ds=[]
    for split in ('train','validation'):
        a=Arrays.load(DATA/split)
        ds.append(Dataset(a,list(a.episode_ranges),stats,RUN/f'cache/{split}.uint8',augment=augment and split=='train'))
    return *ds,stats

def prepare():
    for d in ('cache','checkpoints','provenance','contracts','logs'):(RUN/d).mkdir(parents=True,exist_ok=True)
    arrays={s:Arrays.load(DATA/s) for s in ('train','validation')}
    sources={}
    for s in arrays:
        receipt=json.loads((DATA/s/'conversion_receipt.json').read_text())
        sources[s]=[x['source'] for x in receipt['source_episode_mapping']]
        assert len(sources[s])==len(set(sources[s]))
    assert not set(sources['train']) & set(sources['validation']), 'source episode leakage'
    fingerprint={str(p.relative_to(DATA)):sha256(p) for s in arrays for p in sorted((DATA/s).rglob('*.parquet'))}
    for s in arrays:
        for name in ('meta/info.json','meta/tasks.jsonl','conversion_receipt.json'):
            fingerprint[f'{s}/{name}']=sha256(DATA/s/name)
    fp=RUN/'provenance/dataset_fingerprint.json'
    if fp.exists():assert json.loads(fp.read_text())==fingerprint,'data changed'
    else:atomic_json(fp,fingerprint)
    stats,counts=compute_normalization_stats(arrays['train'],list(arrays['train'].episode_ranges))
    sp=RUN/'normalization_stats.pt'
    if sp.exists():
        old=torch.load(sp,weights_only=True);assert all(torch.equal(old[k],v) for k,v in stats.items())
    else:atomic_torch_save(stats,sp)
    atomic_json(RUN/'normalization_stats.json',{'counts':counts,'fit_split':'train_only','std_floor':{'state_action':.01,'tactile':1.},'tensors':{k:v.tolist() for k,v in stats.items()}})
    report={}
    for s,a in arrays.items():
        an=anchors_for(a,list(a.episode_ranges))
        assert len(an)>0 and np.array_equal(a.episode_index[an-17],a.episode_index[an+99])
        diff=np.abs(a.action-a.raw_action)
        actual=(a.raw_action<JOINT_LOWER.numpy())|(a.raw_action>JOINT_UPPER.numpy())
        report[s]={'episodes':len(a.episode_ranges),'frames':len(a.state),'anchors':len(an),
            'anchors_by_task':{str(i):int((a.tasks[an]==i).sum()) for i in (0,1)},
            'raw_target_out_of_urdf_values':int(actual.sum()),'projected_values_including_numerical_margin':int((diff>0).sum()),
            'max_target_projection_rad':float(diff.max()),'affected_joints':[JOINTS[i] for i in np.where(actual.any(0))[0]],
            'tactile_saturation_fraction_per_taxel':(a.tactile_raw==255).mean(0).tolist(),
            'window_inside_episode':True}
        build_image_cache(a,RUN/f'cache/{s}.uint8')
    report.update({'source_unchanged':True,'train_validation_source_disjoint':True,'all_videos_decoded':True,
        'target_projection':'explicit clamp to URDF with 1e-5 inward margin; measured state remains raw',
        'tactile':'raw values plus delta from window first row; no calibrated contact labels available',
        'data_timing_limitations':'causal 30Hz grid, source camera ~15Hz repeated; receipt tactile sample age up to ~346ms',
        'normalization_sha256':sha256(sp)})
    atomic_json(RUN/'provenance/dataset_validation.json',report)
    atomic_json(RUN/'contracts/source_split.json',sources)
    print('[prepared]',json.dumps(report),flush=True)

if __name__=='__main__':prepare()
