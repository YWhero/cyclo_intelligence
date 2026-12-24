import { snapshotBtSubtree, pasteBtSubtree } from './missionBtEdits';
import { groupSequenceChildren, uniqueBlockName } from './missionBtEdits';
import { serializeFromGraph } from '../../../utils/btXmlSerializer';
import { parseBTXml } from '../../../utils/btTreeParser';
import { layoutVisibleOnly } from '../../btEditor/lib/btGraph';

const nodes = [
  { id: 'root', type: 'btControl', position: { x: 0, y: 0 },
    data: { label: 'Root', nodeType: 'Sequence', params: {} } },
  ...['a', 'b', 'c', 'd'].map((id, index) => ({
    id, type: 'btAction', position: { x: index * 200, y: 100 },
    data: { label: id, nodeType: 'Wait', params: { duration: String(index + 1) } },
  })),
];
const edges = ['a', 'b', 'c', 'd'].map((id) => ({
  id: `edge_root_${id}`, source: 'root', target: id,
}));
const data = new Map(nodes.map((node) => [node.id, {
  tag: node.data.nodeType, name: node.data.label, params: node.data.params,
}]));

test('wraps only adjacent Sequence children while retaining their run order and parameters', () => {
  const grouped = groupSequenceChildren(nodes, edges, data, ['b', 'c'], 'group');
  expect(grouped).not.toBeNull();
  expect(grouped.nodeDataMap.get('group')).toEqual({
    tag: 'Sequence', name: 'Sequence_group', params: {}, collapsed: true,
  });
  const xml = serializeFromGraph(grouped.nodes, grouped.edges, grouped.nodeDataMap);
  const tree = new DOMParser().parseFromString(xml, 'application/xml');
  const root = tree.querySelector('BehaviorTree[ID="MainTree"] Sequence');
  expect([...root.children].map((child) => child.getAttribute('name')))
    .toEqual(['a', 'Sequence_group', 'd']);
  expect([...root.children[1].children].map((child) => child.getAttribute('name')))
    .toEqual(['b', 'c']);
  expect(root.children[1].children[1].getAttribute('duration')).toBe('3');
});

test('rejects nonadjacent blocks and produces a unique copied block name', () => {
  expect(groupSequenceChildren(nodes, edges, data, ['a', 'c'], 'group')).toBeNull();
  const names = new Map(data);
  names.set('copy', { name: 'b_copy' });
  expect(uniqueBlockName('b_copy', names)).toBe('b_copy_2');
});

test('opening a middle group does not move it to the end of its Sequence', () => {
  const grouped = groupSequenceChildren(nodes, edges, data, ['b', 'c'], 'group');
  const expanded = layoutVisibleOnly(grouped.nodes.map((node) => node.id === 'group'
    ? { ...node, data: { ...node.data, collapsed: false } } : node), grouped.edges,
  { anchorNodeId: 'group', preserveOrder: true });
  const xml = serializeFromGraph(expanded, grouped.edges, grouped.nodeDataMap);
  const tree = new DOMParser().parseFromString(xml, 'application/xml');
  const root = tree.querySelector('BehaviorTree[ID="MainTree"] Sequence');
  expect([...root.children].map((child) => child.getAttribute('name')))
    .toEqual(['a', 'Sequence_group', 'd']);
  const collapsedAgain = layoutVisibleOnly(expanded.map((node) => node.id === 'group'
    ? { ...node, data: { ...node.data, collapsed: true } } : node), grouped.edges,
  { anchorNodeId: 'group', preserveOrder: true });
  const savedAgain = serializeFromGraph(collapsedAgain, grouped.edges, grouped.nodeDataMap);
  const treeAgain = new DOMParser().parseFromString(savedAgain, 'application/xml');
  expect([...treeAgain.querySelector('BehaviorTree[ID="MainTree"] Sequence').children]
    .map((child) => child.getAttribute('name')))
    .toEqual(['a', 'Sequence_group', 'd']);
});

test('loading a saved middle group keeps the same Sequence order', () => {
  const grouped = groupSequenceChildren(nodes, edges, data, ['b', 'c'], 'group');
  const saved = serializeFromGraph(grouped.nodes, grouped.edges, grouped.nodeDataMap);
  const loaded = parseBTXml(saved);
  const xml = serializeFromGraph(loaded.nodes, loaded.edges, loaded.nodeDataMap);
  const tree = new DOMParser().parseFromString(xml, 'application/xml');
  const root = tree.querySelector('BehaviorTree[ID="MainTree"] Sequence');
  expect([...root.children].map((child) => child.getAttribute('name')))
    .toEqual(['a', 'Sequence_group', 'd']);
});

test('copy and paste a subtree with independent IDs, names, parameters and edge order', () => {
  const entries = new Map([
    ['root', { tag: 'Sequence', name: 'Main', params: {}, collapsed: false }],
    ['a', { tag: 'Wait', name: 'Wait_1', params: { duration: '2' } }],
    ['b', { tag: 'Wait', name: 'Wait_2', params: { duration: '3' } }],
  ]);
  const nodes = [...entries].map(([id, entry], index) => ({ id,
    type: id === 'root' ? 'btControl' : 'btAction', position: { x: index * 100, y: 0 },
    data: { nodeType: entry.tag, params: entry.params } }));
  const edges = [{ id: 'e1', source: 'root', target: 'a' }, { id: 'e2', source: 'root', target: 'b' }];
  const snapshot = snapshotBtSubtree(nodes, edges, entries, 'root');
  entries.get('a').params.duration = '99';
  let next = 0;
  const result = pasteBtSubtree(snapshot, entries, () => `copied_${++next}`);
  expect(result.nodes).toHaveLength(3);
  expect(result.edges.map(edge => edge.target)).toEqual(['copied_2', 'copied_3']);
  expect(result.entries.get('copied_2').params.duration).toBe('2');
  expect(result.entries.get(result.rootId).name).toBe('Main_copy');
  expect(new Set(result.nodes.map(node => node.id)).size).toBe(3);
  result.entries.get('copied_2').params.duration = '7';
  expect(snapshot.nodes.find(node => node.id === 'a').entry.params.duration).toBe('2');
});
