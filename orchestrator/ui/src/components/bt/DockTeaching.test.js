import React from 'react';
import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import DockTeaching from './DockTeaching';
import { FALLBACK_CATALOG } from '../../constants/btNodeCatalogFallback';

jest.mock('react-redux', () => ({ useSelector: fn => fn({ros:{rosHost:'localhost'}}) }));
jest.mock('../../hooks/useNavigationRosTopic', () => ({ useNavigationRosTopic: () => ({}) }));

const original = global.fetch;
afterEach(() => {global.fetch = original;});
const id = 'dock_'+'a'.repeat(32);
const row = {name:'Kitchen', id, settings:{xy_mm:10}};
const view = {points:[], lines:[{ends:[[1,0],[1,1]],span:1},{ends:[[0,2],[1,2]],span:1}]};

test.each(['LidarDock','VisionDock'])('%s selects a target without creating another task',async kind => {
  const change = jest.fn();
  global.fetch = jest.fn(async () => ({ok:true,json:async()=>({targets:[row]})}));
  render(<DockTeaching kind={kind} value="" onChange={change}/>);
  await screen.findByText(/Kitchen/);
  fireEvent.change(screen.getByLabelText('Docking target'),{target:{value:id}});
  expect(change).toHaveBeenCalledWith(id);
  expect(global.fetch).toHaveBeenCalledTimes(1);
  expect(FALLBACK_CATALOG.filter(n=>n.tag===kind)).toHaveLength(1);
});

test('closing the editor releases both the draft and its pending recapture',async () => {
  const responses = {LidarDock:{targets:[row],limits:{}},open:{token:'draft',view},capture:{token:'shot',view}};
  global.fetch = jest.fn(async url => ({ok:true,json:async()=>responses[url.split('/').pop()]}));
  render(<DockTeaching kind="LidarDock" value={id}/>);
  await screen.findByText(/Kitchen/);
  fireEvent.click(screen.getByText('Edit / Copy'));
  fireEvent.click(await screen.findByText('Recapture'));
  await screen.findByText('Cancel capture');
  fireEvent.click(screen.getByText('Close'));
  const [path,req] = global.fetch.mock.calls.at(-1);
  expect(path).toBe('/api/docking/LidarDock/release');
  expect(JSON.parse(req.body)).toEqual({token:'draft',capture:'shot'});
});

test('a new LiDAR target needs two faces and a stable validation before save', async () => {
  const change = jest.fn();
  const responses = {LidarDock:{targets:[],limits:{xy_mm:[10,3,30]}},
    capture:{token:'capture',view}, teach:{token:'draft'}, save:row,
    validate:{stable:true,error:[0,0,0],spread:[0,0],quality:{support:2,residual:0,unit:'°'},view}};
  global.fetch = jest.fn(async url => ({ok:true,json:async()=>responses[url.split('/').pop()]}));
  render(<DockTeaching kind="LidarDock" value="" onChange={change}/>);
  const add = screen.getByText('+ New');
  await waitFor(() => expect(add.disabled).toBe(false));
  fireEvent.click(add);
  fireEvent.change(screen.getByLabelText('Target name'), {target:{value:'Kitchen'}});
  fireEvent.click(screen.getByText('Capture'));
  const teach = await screen.findByText('Set current as goal');
  expect(teach.disabled).toBe(true);
  screen.getAllByText('1.00 m').forEach(el=>fireEvent.click(el));
  fireEvent.click(teach);
  const validate = screen.getByText('Validate · No motion');
  await waitFor(()=>expect(validate.disabled).toBe(false));
  const save = screen.getByText('Save & use target');
  expect(save.disabled).toBe(true);
  fireEvent.click(validate);
  await screen.findByText('Stable · Goal');
  fireEvent.click(save);
  await waitFor(()=>expect(change).toHaveBeenCalledWith(id));
  expect(global.fetch.mock.calls.map(([path])=>path)).toEqual([
    '/api/docking/targets/LidarDock','/api/docking/LidarDock/capture',
    '/api/docking/LidarDock/teach','/api/docking/LidarDock/validate','/api/docking/LidarDock/save']);
});

test('legacy caps require an explicit edit before revalidation',async () => {
  const old = {...row,settings:{speed:0.05,yaw_rate:0.1}};
  const responses = {LidarDock:{targets:[old],limits:{speed:[0.1,0.1,0.1],yaw_rate:[0.1,0.1,0.1]}},
    open:{token:'draft',view}};
  global.fetch = jest.fn(async url => ({ok:true,json:async()=>responses[url.split('/').pop()]}));
  render(<DockTeaching kind="LidarDock" value={id}/>);
  await screen.findByText(/Kitchen/);
  fireEvent.click(screen.getByText('Edit / Copy'));
  await screen.findByText('Recapture');
  const validate = screen.getByText('Validate · No motion');
  expect(validate.disabled).toBe(true);
  fireEvent.click(screen.getByText(/Use SG2 steps/));
  expect(validate.disabled).toBe(false);
  expect(screen.getByLabelText(/Max speed/).value).toBe('0.1');
  expect(old.settings.speed).toBe(0.05);
  expect(screen.getByText('Save & use target').disabled).toBe(true);
});
