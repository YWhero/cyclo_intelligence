import React, { useEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { useSelector } from 'react-redux';
import { CYCLO_WEB_VIDEO_SERVER_PORT } from '../../config/runtimeConfig';
import { useNavigationRosTopic } from '../../hooks/useNavigationRosTopic';
import './DockTeaching.css';

const labels = {
  xy_mm: 'XY tolerance · mm', yaw_deg: 'Yaw tolerance · °', speed: 'Max speed · m/s',
  yaw_rate: 'Max yaw · rad/s', settle_s: 'Settle · s', x_mm: 'Forward · mm',
  y_mm: 'Left · mm', offset_deg: 'Turn CCW · °',
};
const tools = { area: 'Area', point: 'Corner', line: 'Line', ring: 'Ring', exclude: 'Ignore' };
const fixed = x => Number(x).toFixed(2);
const project = ([x,y]) => [400-y*72,400-x*72];

async function request(path, body) {
  const response = await fetch('/api/docking/'+path, body === undefined ? {} : {
    method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(body),
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.detail || 'Teaching request failed');
  return data;
}

function Live({vision}) {
  const host = useSelector(state => state.ros.rosHost);
  const {topicData} = useNavigationRosTopic(vision ? null : '/scan', { throttleMs: 180, staleMs: 1200 });
  const [error, setError] = useState(false);
  if (vision && !error) return <img alt="Live head camera" onError={() => setError(true)}
    src={`http://${host || window.location.hostname}:${CYCLO_WEB_VIDEO_SERVER_PORT}/stream?quality=60&type=ros_compressed&default_transport=compressed&topic=/zed/zed_node/left/image_rect_color`} />;
  const m = topicData?.data;
  if (!m?.ranges) return <p>Waiting for {vision ? 'head camera' : '/scan'} · Try Capture when stationary.</p>;
  const points = [];
  m.ranges.forEach((r,i) => {
    const a = m.angle_min+i*m.angle_increment;
    if (Number.isFinite(r) && r > 0) points.push([r*Math.cos(a), r*Math.sin(a)]);
  });
  return <Scan view={{points, lines:[]}} selection={[]} />;
}

function Scan({view, selection, pick, quality}) {
  return <svg viewBox="0 0 800 800" aria-label="Laser scan">
    {[1,2,3,4,5].map(r => <circle key={r} cx="400" cy="400" r={72*r} fill="none" stroke="#334155" />)}
    <path d="M400 0V800 M0 400H800" stroke="#334155" />
    <path d="M400 380L388 411L400 405L412 411Z" fill="#fff" />
    <text x="422" y="400" fill="#94a3b8">1 m / ring</text>
    {view.points.map((p,i) => <circle key={i} cx={project(p)[0]} cy={project(p)[1]} r="2" fill="#cedae4" />)}
    {view.lines.map((line,i) => <polyline key={i} points={line.ends.map(project).join(' ')}
      onClick={() => pick?.(i)} strokeWidth="10" strokeLinecap="round" style={{cursor:pick?'pointer':'default'}}
      stroke={selection.includes(i)?'#ffc65b':'#4997cd'}><title>{fixed(line.span)} m</title></polyline>)}
    {quality?.lines?.map((line,i) => <polyline key={i} points={line.map(project).join(' ')}
      strokeWidth="5" stroke="#45eac4" />)}
  </svg>;
}

function Region({region}) {
  const {type,xy:[x,y,u,v]} = region;
  const props = { stroke:type==='exclude'?'#fb7185':'#ffc65b', strokeWidth:3, fill:'#ffc65b22' };
  if (type==='line') return <line {...props} x1={x} y1={y} x2={u} y2={v}/>;
  if (type==='point') return <circle {...props} cx={x} cy={y} r={32}/>;
  if (type==='ring') return <ellipse {...props} cx={(x+u)/2} cy={(y+v)/2} rx={Math.abs(u-x)/2} ry={Math.abs(v-y)/2}/>;
  return <rect {...props} x={Math.min(x,u)} y={Math.min(y,v)} width={Math.abs(x-u)} height={Math.abs(y-v)}/>;
}

function Photo({view, selection, pick, tool, pixels, quality}) {
  const [drag, setDrag] = useState(null);
  const point = e => {
    const el = e.currentTarget;
    const p = new DOMPoint(e.clientX,e.clientY).matrixTransform(el.getScreenCTM().inverse());
    return [p.x,p.y].map((x,i) => Math.max(0,Math.min(Math.round(x),(i?view.height:view.width)-1)));
  };
  return <svg viewBox={`0 0 ${view.width} ${view.height}`} style={{touchAction:'none',cursor:pick?'crosshair':'default'}}
    onPointerDown={e => {
      if (!pick) return;
      e.currentTarget.setPointerCapture(e.pointerId);
      const start = point(e);
      setDrag({type:tool, xy:[...start,...start]});
    }}
    onPointerCancel={() => setDrag(null)}
    onPointerMove={e => drag && setDrag({...drag,xy:[...drag.xy.slice(0,2),...point(e)]})}
    onPointerUp={e => {
      if (!drag) return;
      pick?.({...drag, xy:[...drag.xy.slice(0,2),...point(e)]});
      setDrag(null);
    }}>
    <image href={view.image} width={view.width} height={view.height} />
    {pick && view.corners.map(([x,y],i) => <circle key={i} cx={x} cy={y} r="4" fill="#67e8f9"/>)}
    {selection.map((r,i) => <Region key={i} region={r}/>)}
    {drag && <Region region={drag}/>}
    {(quality?.projected || pixels || []).map(([x,y],i) => <circle key={i} cx={x} cy={y} r="5" fill="none" stroke="#4ade80" strokeWidth="2"/>)}
    {quality?.observed?.map(([x,y],i) => <circle key={i} cx={x} cy={y} r="2.4" fill="#ffcf53"/>)}
  </svg>;
}

function release(kind, tokens) {
  if (tokens.token || tokens.capture) {
    // The supervisor also expires abandoned sessions if the tab loses connectivity.
    request(kind+'/release', tokens).catch(() => {});
  }
}

function Studio({kind, current, limits, close, saved}) {
  const vision = kind==='VisionDock';
  const [name,setName] = useState(current?.name || '');
  const [settings,setSettings] = useState(current?.settings || Object.fromEntries(Object.entries(limits).map(([k,v]) => [k,v[0]])));
  const fixedRates = Object.entries(limits).filter(([, [,min,max]]) => min === max);
  const oldRates = fixedRates.some(([key,[rate]]) => settings[key] !== rate);
  const [draft,setDraft] = useState(null);
  const [shot,setShot] = useState(null);
  const [selection,select] = useState([]);
  const [tool,setTool] = useState('area');
  const [result,setResult] = useState(null);
  const [busy,setBusy] = useState('');
  const [error,setError] = useState('');
  const held = useRef(null);
  useEffect(() => {
    const session = {};
    held.current = session;
    if (current) {
      setBusy('Opening');
      request(kind+'/open',{id: current.id}).then(d => {
        if (held.current !== session) return release(kind, {token:d.token});
        session.token = d.token;
        setDraft(d);
      }).catch(e => held.current === session && setError(e.message))
        .finally(() => held.current === session && setBusy(''));
    }
    return () => { held.current = null; release(kind, session); };
  },[kind,current]);
  const run = async (op,extra={}) => {
    const session = held.current;
    setBusy(op); setError(''); setResult(null);
    try {
      const data = await request(kind+'/'+op,{token:draft?.token,capture:shot?.token,
        settings,selection,name,...extra});
      if (held.current !== session) return release(kind, {token:data.token});
      if (op==='capture') {session.capture=data.token;setShot(data);select([]);}
      if (op==='teach' || op==='approach') {
        session.capture = undefined;
        session.token = data.token;
        setDraft({...data,view:shot.view,selection,approach:op==='approach'});
        setShot(null);
      }
      if (op==='validate') setResult(data);
      if (op==='save') {session.token=undefined;saved(data);}
    } catch(e) {if (held.current === session) setError(e.message);}
    finally {if (held.current === session) setBusy('');}
  };
  const view = result?.view || shot?.view || draft?.view;
  const pick = !shot || busy ? null : item => select(old => vision ? [...old,item] :
    old.includes(item) ? old.filter(x => x!==item) : [...old.slice(-1),item]);
  const selected = shot ? selection : result ? [] : draft?.selection || [];
  const ready = vision ? selection.length>0 : selection.length===2;
  return createPortal(<div className="dock-backdrop" onKeyDown={e => {e.stopPropagation();if(e.key==='Escape' && !busy) close();}}>
    <section className="dock-studio" role="dialog" aria-modal="true" aria-label="Docking studio">
      <header><strong>{vision?'Vision':'LiDAR'} Docking</strong>
        <span>Teaching · No motion</span><button disabled={!!busy} onClick={close}>Close</button></header>
      <div className="dock-content">
        <main>
          <div className="dock-view">
            {!view ? <Live vision={vision}/> : vision ?
              <Photo {...{view,tool,pick}} selection={selected} quality={result?.quality} pixels={!shot && draft?.pixels}/> :
              <Scan {...{view,pick}} selection={selected} quality={result?.quality}/>}
          </div>
          <div className="dock-tools">
            <button disabled={!!busy} onClick={() => run('capture')}>{view?'Recapture':'Capture'}</button>
            {shot && vision && Object.entries(tools).map(([k,v]) => <button key={k} aria-pressed={tool===k} onClick={() => setTool(k)}>{v}</button>)}
            {shot && <><button disabled={!!busy} onClick={() => select(selection.slice(0,-1))}>Undo</button>
              <button disabled={!!busy} onClick={() => select([])}>Reset</button>
              {draft && <button disabled={!!busy} onClick={() => {
                release(kind, {capture:shot.token});
                held.current.capture = undefined;
                setShot(null);
              }}>Cancel capture</button>}</>}
          </div>
          <p>{!view ? 'Stop at the desired final pose, then capture.' : shot ? vision ?
            'Drag over fixed texture or click corners. Cyan dots suggest features. Spread selections across the image.' :
            'Choose two non-parallel blue segments on fixed surfaces. Selected lines turn amber.' :
            result ? (vision ? 'Green rings show projections. Amber dots show observations.' : 'Green lines show matching faces.') :
            'Reference saved in draft. Validate with fresh observations before saving.'}</p>
          {shot && <div className="dock-tools">
            <button className="primary" disabled={!!busy || !ready} onClick={() => run('teach')}>{draft?'Replace goal in draft':'Set current as goal'}</button>
            {vision && draft && <button disabled={!!busy || !ready} onClick={() => run('approach')}>Add approach view</button>}
          </div>}
          {result && <div className="dock-metrics">
            <strong>{result.stable?'Stable':'Unstable'} · {result.quality.approach?'Approach':'Goal'}</strong>
            <div>X {fixed(result.error[0])} mm · Y {fixed(result.error[1])} mm · Yaw {fixed(result.error[2])}°</div>
            <div>{result.quality.support} matches · Residual {result.quality.residual} {result.quality.unit}</div>
            <div>Spread over 4 frames · {fixed(result.spread[0])} mm / {fixed(result.spread[1])}°</div>
          </div>}
          {busy && <p role="status">{busy}…</p>}{error && <p role="alert">{error}</p>}
        </main>
        <aside><label>Target name<input value={name} maxLength={64} onChange={e => setName(e.target.value)}/></label>
          <p>{draft?.approach ? 'Two-stage approach' : 'Single goal'} · Saves a new version.</p>
          {oldRates && <button disabled={!!busy} onClick={() => {
            setSettings({...settings,...Object.fromEntries(fixedRates.map(([key,[rate]]) => [key,rate]))});
            setResult(null);
          }}>Use SG2 steps (0.10 m/s, 0.10 rad/s) in this copy</button>}
          <div className="dock-grid">{Object.entries(limits).map(([key,[,min,max]]) =>
            <label key={key}>{labels[key]}<input type="number" min={min} max={max} step="any"
              disabled={!!busy || min===max} value={settings[key]} onChange={e => {
                setSettings({...settings,[key]:e.target.value});setResult(null);
              }} /></label>)}</div>
          <button disabled={oldRates || !draft || !!shot || !!busy} onClick={() => run('validate')}>Validate · No motion</button>
          <button className="primary" disabled={!name.trim() || !result?.stable || !!busy} onClick={() => run('save')}>Save &amp; use target</button>
        </aside>
      </div>
    </section>
  </div>,document.body);
}

export default function DockTeaching({kind,value,onChange}) {
  const [catalog,setCatalog] = useState(null);
  const [edit,setEdit] = useState(false);
  const [note,setNote] = useState('');
  useEffect(() => {
    let active = true;
    request('targets/'+kind).then(data => active && setCatalog(data)).catch(e => active && setNote(e.message));
    return () => {active = false;};
  },[kind]);
  const current = catalog?.targets.find(t => t.id===value);
  return <div className="dock-target">
    <select aria-label="Docking target" value={value || ''} onChange={e => {onChange(e.target.value);setNote('');}}>
      <option value="">Choose target</option>
      {value && !current && <option value={value}>{value} · unavailable</option>}
      {catalog?.targets.map(t => <option key={t.id} value={t.id}>{t.name} · {t.id.slice(-6)}</option>)}
    </select>
    <div className="dock-tools">
      <button disabled={!catalog} onClick={() => setEdit('new')}>+ New</button>
      <button disabled={!current} onClick={() => setEdit('edit')}>Edit / Copy</button>
    </div>
    {note && <p>{note}</p>}
    {edit && <Studio kind={kind} current={edit==='edit'?current:null} limits={catalog.limits}
      close={() => setEdit(false)} saved={row => {
        setCatalog({...catalog,targets:[row,...catalog.targets]});onChange(row.id);setEdit(false);
        setNote('Target saved. Save the task to keep this selection.');
      }}/>}
  </div>;
}
