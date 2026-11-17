// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Seongwoo Kim

import { applyDagreLayout } from '../../../utils/btTreeParser';

export function collectDescendants(rootId, edges) {
  const out = new Set();
  const queue = [rootId];
  while (queue.length) {
    const id = queue.shift();
    for (const e of edges) {
      if (e.source === id && !out.has(e.target)) {
        out.add(e.target);
        queue.push(e.target);
      }
    }
  }
  return out;
}

// Walk the graph and return the set of node ids that should be rendered
// hidden because some ancestor Control node is collapsed.
export function computeHiddenIds(nodes, edges) {
  const hidden = new Set();
  for (const n of nodes) {
    if (n.type === 'btControl' && n.data && n.data.collapsed) {
      for (const id of collectDescendants(n.id, edges)) hidden.add(id);
    }
  }
  return hidden;
}

// Run dagre over just the visible slice of the tree, then splice the
// resulting positions back into the full nodes array. Hidden nodes keep
// their old coords so they sit ready underneath the collapsed parent for
// when the user expands it again.
// Dagre can move a wide expanded subtree past its next sibling. The XML
// serializer reads sibling order from x, so keep the pre-layout order while
// making room for the expanded subtree and its ancestors.
function preserveSiblingOrder(before, after, edges, anchorNodeId) {
  const oldById = new Map(before.map((node) => [node.id, node]));
  const byId = new Map(after.map((node) => [node.id, node]));
  const children = new Map(before.map((node) => [node.id, []]));
  const parent = new Map();
  edges.forEach(({ source, target }) => {
    children.get(source)?.push(target);
    parent.set(target, source);
  });
  const hidden = computeHiddenIds(after, edges);
  const descendants = (rootId) => {
    const ids = [rootId];
    for (let index = 0; index < ids.length; index += 1) {
      ids.push(...(children.get(ids[index]) || []));
    }
    return ids;
  };
  const bounds = (rootId) => {
    const visible = descendants(rootId).filter((id) => !hidden.has(id));
    return {
      left: Math.min(...visible.map((id) => byId.get(id).position.x)),
      right: Math.max(...visible.map((id) =>
        byId.get(id).position.x + (byId.get(id).measured?.width || 200))),
    };
  };
  const shift = (rootId, dx) => {
    if (dx === 0) return;
    descendants(rootId).forEach((id) => {
      const node = byId.get(id);
      byId.set(id, { ...node, position: { ...node.position, x: node.position.x + dx } });
    });
  };

  let current = anchorNodeId;
  while (parent.has(current)) {
    const siblings = [...(children.get(parent.get(current)) || [])]
      .sort((a, b) => oldById.get(a).position.x - oldById.get(b).position.x);
    const anchorIndex = siblings.indexOf(current);
    for (let i = anchorIndex + 1; i < siblings.length; i += 1) {
      const previous = bounds(siblings[i - 1]);
      const next = bounds(siblings[i]);
      shift(siblings[i], Math.max(0, previous.right + 40 - next.left));
    }
    for (let i = anchorIndex - 1; i >= 0; i -= 1) {
      const previous = bounds(siblings[i]);
      const next = bounds(siblings[i + 1]);
      shift(siblings[i], Math.min(0, next.left - 40 - previous.right));
    }
    current = parent.get(current);
  }
  return after.map((node) => byId.get(node.id));
}

export function layoutVisibleOnly(nodes, edges,
  { anchorNodeId = null, preserveOrder = false } = {}) {
  const hidden = computeHiddenIds(nodes, edges);
  const visibleNodes = nodes.filter((n) => !hidden.has(n.id));
  const visibleEdges = edges.filter(
    (e) => !hidden.has(e.source) && !hidden.has(e.target)
  );
  const laid = applyDagreLayout(visibleNodes, visibleEdges, {
    respectStored: false,
    anchorNodeId,
  });
  const byId = new Map(laid.nodes.map((n) => [n.id, n]));
  const result = nodes.map((n) => (byId.has(n.id) ? byId.get(n.id) : n));
  return preserveOrder && anchorNodeId
    ? preserveSiblingOrder(nodes, result, edges, anchorNodeId)
    : result;
}

export function catalogEntryToParams(entry) {
  return Object.fromEntries(
    (entry?.ports || []).map((port) => [port.name, port.default]),
  );
}
