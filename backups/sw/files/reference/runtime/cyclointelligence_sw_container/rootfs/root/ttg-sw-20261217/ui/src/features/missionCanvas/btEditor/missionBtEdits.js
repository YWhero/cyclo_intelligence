import { layoutVisibleOnly } from '../../btEditor/lib/btGraph';

export function uniqueBlockName(base, entries) {
  const names = new Set([...entries.values()].map((entry) => entry.name));
  if (!names.has(base)) return base;
  let suffix = 2;
  while (names.has(`${base}_${suffix}`)) suffix += 1;
  return `${base}_${suffix}`;
}

// Only contiguous children of one Sequence can be wrapped without changing
// the behavior of a Fallback, Parallel, or Loop parent.
export function groupSequenceChildren(nodes, edges, nodeDataMap, selectedIds, groupId,
  shouldLayout = true) {
  const selected = new Set(selectedIds);
  if (selected.size < 2) return null;
  const byId = new Map(nodes.map((node) => [node.id, node]));
  const incoming = edges.filter((edge) => selected.has(edge.target));
  if (incoming.length !== selected.size) return null;
  const parentId = incoming[0]?.source;
  if (!parentId || incoming.some((edge) => edge.source !== parentId)) return null;
  if (nodeDataMap.get(parentId)?.tag !== 'Sequence') return null;

  const siblings = edges.filter((edge) => edge.source === parentId)
    .map((edge) => edge.target)
    .sort((a, b) => byId.get(a).position.x - byId.get(b).position.x);
  const indices = siblings.flatMap((id, index) => selected.has(id) ? [index] : []);
  if (indices.length !== selected.size || indices.at(-1) - indices[0] + 1 !== selected.size) {
    return null;
  }

  const first = byId.get(siblings[indices[0]]);
  const groupName = uniqueBlockName('Sequence_group', nodeDataMap);
  const groupNode = {
    id: groupId,
    type: 'btControl',
    position: { ...first.position },
    data: { label: groupName, nodeType: 'Sequence', params: {}, collapsed: true },
  };
  const nextEdges = [
    ...edges.filter((edge) => !(edge.source === parentId && selected.has(edge.target))),
    { id: `edge_${parentId}_${groupId}`, source: parentId, target: groupId, type: 'smoothstep' },
    ...siblings.slice(indices[0], indices.at(-1) + 1).map((id) => ({
      id: `edge_${groupId}_${id}`, source: groupId, target: id, type: 'smoothstep',
    })),
  ];
  const preparedNodes = [...nodes.map((node) => ({
    ...node, selected: false,
  })), { ...groupNode, selected: true }];
  const nextNodes = shouldLayout
    ? layoutVisibleOnly(preparedNodes, nextEdges, { anchorNodeId: parentId })
    : preparedNodes;
  const nextMap = new Map(nodeDataMap);
  nextMap.set(groupId, { tag: 'Sequence', name: groupName, params: {}, collapsed: true });
  return { nodes: nextNodes, edges: nextEdges, nodeDataMap: nextMap, groupName };
}

// Snapshot the selected block and descendants without retaining live graph data.
export function snapshotBtSubtree(nodes, edges, entries, rootId) {
  const ids = new Set([rootId]);
  const pending = [rootId];
  while (pending.length) {
    const id = pending.pop();
    edges.filter(edge => edge.source === id).forEach(({ target }) => {
      if (!ids.has(target)) { ids.add(target); pending.push(target); }
    });
  }
  const selected = nodes.filter(node => ids.has(node.id));
  if (!selected.length || selected.some(node => !entries.has(node.id))) return null;
  return JSON.parse(JSON.stringify({ rootId,
    nodes: selected.map(node => ({ ...node, entry: entries.get(node.id) })),
    edges: edges.filter(edge => ids.has(edge.source) && ids.has(edge.target)),
  }));
}

export function pasteBtSubtree(snapshot, existingEntries, makeId) {
  const entries = new Map(existingEntries);
  const ids = new Map(snapshot.nodes.map(node => [node.id, makeId()]));
  const nodes = snapshot.nodes.map(original => {
    const entry = JSON.parse(JSON.stringify(original.entry));
    entry.name = uniqueBlockName(`${entry.name}_copy`, entries);
    const id = ids.get(original.id);
    entries.set(id, entry);
    return { id, type: original.type,
      selected: original.id === snapshot.rootId,
      position: { x: original.position.x + 60, y: original.position.y + 80 },
      data: { label: entry.name, nodeType: entry.tag, params: entry.params,
        ...(original.type === 'btControl' ? { collapsed: Boolean(entry.collapsed) } : {}) },
    };
  });
  const edges = snapshot.edges.map(edge => ({ ...edge,
    id: makeId(), source: ids.get(edge.source), target: ids.get(edge.target), selected: false,
  }));
  return { nodes, edges, entries, rootId: ids.get(snapshot.rootId) };
}
