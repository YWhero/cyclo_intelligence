import { useCallback, useState } from 'react';
import toast from 'react-hot-toast';
import { groupSequenceChildren, snapshotBtSubtree, pasteBtSubtree } from './missionBtEdits';

let copiedBlock = null;
const newId = () => `bt_${Date.now()}_${Math.random().toString(36).slice(2, 9)}`;

export default function useMissionBtEdits({ graph, captureHistory, selectedNodeId,
  setSelectedNodeId, enabled }) {
  const { nodesRef, edgesRef, nodeDataMapRef, setNodes, setEdges, setNodeDataMap } = graph;
  const [hasCopiedBlock, setHasCopiedBlock] = useState(Boolean(copiedBlock));

  const copyBlock = useCallback(() => {
    if (!enabled || !selectedNodeId) return;
    const node = nodesRef.current.find((entry) => entry.id === selectedNodeId);
    const entry = nodeDataMapRef.current.get(selectedNodeId);
    if (!node || !entry) return;
    copiedBlock = snapshotBtSubtree(nodesRef.current, edgesRef.current,
      nodeDataMapRef.current, selectedNodeId);
    if (!copiedBlock) return;
    setHasCopiedBlock(true);
    toast.success(`${entry.name} copied`);
  }, [enabled, selectedNodeId, nodesRef, edgesRef, nodeDataMapRef]);

  const pasteBlock = useCallback(() => {
    if (!enabled || !copiedBlock) return;
    const pasted = pasteBtSubtree(copiedBlock, nodeDataMapRef.current, newId);
    captureHistory();
    setNodes(previous => [...previous.map(node => ({ ...node, selected: false })), ...pasted.nodes]);
    setEdges(previous => [...previous, ...pasted.edges]);
    setNodeDataMap(pasted.entries);
    setSelectedNodeId(pasted.rootId);
    toast.success('Block pasted; connect it to run');
  }, [enabled, nodeDataMapRef, captureHistory, setNodes, setEdges, setNodeDataMap, setSelectedNodeId]);

  const selectedIds = graph.nodes.filter((node) => node.selected).map((node) => node.id);
  const canGroup = enabled && Boolean(groupSequenceChildren(
    graph.nodes, graph.edges, graph.nodeDataMap, selectedIds, '__preview__', false,
  ));
  const groupBlocks = useCallback(() => {
    if (!enabled) return;
    const ids = nodesRef.current.filter((node) => node.selected).map((node) => node.id);
    const result = groupSequenceChildren(nodesRef.current, edgesRef.current,
      nodeDataMapRef.current, ids, newId());
    if (!result) {
      toast.error('Select two or more adjacent blocks in one Sequence (Shift-click)');
      return;
    }
    captureHistory();
    setNodes(result.nodes);
    setEdges(result.edges);
    setNodeDataMap(result.nodeDataMap);
    const group = result.nodes.find((node) => node.data.label === result.groupName);
    setSelectedNodeId(group?.id || null);
  }, [enabled, nodesRef, edgesRef, nodeDataMapRef, captureHistory,
    setNodes, setEdges, setNodeDataMap, setSelectedNodeId]);

  return { copyBlock, pasteBlock, groupBlocks, hasCopiedBlock, canGroup };
}
