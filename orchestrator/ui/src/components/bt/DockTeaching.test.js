import React from 'react';
import { fireEvent, render, screen, waitFor } from '@testing-library/react';
import DockTeaching from './DockTeaching';
import { parseBTXml } from '../../utils/btTreeParser';
import { FALLBACK_CATALOG } from '../../constants/btNodeCatalogFallback';

jest.mock('react-redux', () => ({ useSelector: fn => fn({ros:{rosHost:'localhost'}}) }));
jest.mock('../../hooks/useNavigationRosTopic', () => ({ useNavigationRosTopic: () => ({}) }));

const original = global.fetch;
afterEach(() => {global.fetch = original;});
const id = 'dock_'+'a'.repeat(32);
const row = {name:'Kitchen', id, settings:{xy_mm:10}};
const view = {points:[], lines:[{ends:[[1,0],[1,1]],span:1},{ends:[[0,2],[1,2]],span:1}]};

test.each(['LidarDock','VisionDock'])('%s saves a standalone test tree with a pinned target',async kind => {
  global.fetch = jest.fn(async () => ({ok:true,json:async()=>({targets:[row]}),text:async()=>'{}'}));
  render(<DockTeaching kind={kind} value={id} timeout="74" />);
  await screen.findByText(/Kitchen/);
  fireEvent.click(screen.getByText('Create test task'));
  await screen.findByText(/Action Canvas/);
  const [endpoint,req] = global.fetch.mock.calls[1];
  expect(endpoint).toBe('/api/bt/trees');
  const xml = JSON.parse(req.body).content;
  expect(parseBTXml(xml).nodes[1].data).toMatchObject({nodeType:kind,params:{target:id,timeout:'74'}});
  expect(FALLBACK_CATALOG.filter(n=>n.tag===kind)).toHaveLength(1);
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
