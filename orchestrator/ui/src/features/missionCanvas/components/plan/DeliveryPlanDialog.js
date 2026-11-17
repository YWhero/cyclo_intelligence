import { useEffect, useRef, useState } from "react";
import { planNavigationMission } from "../../../../utils/navigationMissionsApi";
import { missionWaypointsFromSpots } from "../../../mapWorkspace/lib/missionSpots";
import { localBtPathsForSpot, localBtPathForSpot } from "../../../mapWorkspace/lib/missionBtFiles";

const inputStyle = { color: "var(--mc-text)", backgroundColor: "var(--mc-surface-2)",
  border: "1px solid var(--mc-border-strong)", borderRadius: 8, padding: "6px 9px", minWidth: 0 };
const buttonStyle = { ...inputStyle, fontWeight: 600 };

export default function DeliveryPlanDialog({ definition, spots, mapName, disabled, onApply, onClose }) {
  const dialogRef = useRef(null);
  const generation = useRef(0);
  const [draft, setDraft] = useState(() => ({
    version: 2, enabled: true, object_name: "", source_id: spots[0]?.id || "",
    capacity: 2, strategy: "round_trip", task_mode: "by_arms", single_arm: "right", task_variants: {}, return_to_source: true,
    ...definition,
    ...(definition?.version === 1 && definition?.task_mode === "per_item" && definition.capacity <= 2
      ? { version: 2, task_mode: "by_arms" } : {}),
    goals: definition?.goals?.map((goal) => ({ ...goal })) || [{ waypoint_id: spots[1]?.id || "", quantity: 1 }],
  }));
  const [preview, setPreview] = useState(null);
  const [error, setError] = useState("");
  const [loading, setLoading] = useState(false);
  useEffect(() => {
    dialogRef.current.showModal();
    return () => { generation.current += 1; };
  }, []);
  const update = (patch) => {
    generation.current += 1;
    setLoading(false);
    setDraft((current) => ({ ...current, ...patch }));
    setPreview(null);
    setError("");
  };
  const updateGoal = (index, patch) => update({ goals: draft.goals.map((goal, i) => i === index ? { ...goal, ...patch } : goal) });
  const generate = async () => {
    const request = ++generation.current;
    setLoading(true);
    setError("");
    try {
      const result = await planNavigationMission(mapName, {
        definition: { ...draft, enabled: true, object_name: draft.object_name.trim() },
        waypoints: missionWaypointsFromSpots(spots),
      });
      if (request === generation.current) setPreview(result);
    } catch (failure) {
      if (request === generation.current) setError(failure.message || "Unable to generate plan");
    } finally {
      if (request === generation.current) setLoading(false);
    }
  };
  const waypointOptions = spots.map((spot) => <option key={spot.id} value={spot.id}>{spot.label || spot.id}</option>);
  const labels = Object.fromEntries(spots.map((spot) => [spot.id, spot.label || spot.id]));
  const armTasks = draft.task_mode === "by_arms";
  const singleArm = draft.single_arm || "right";
  const taskSpots = spots.filter((spot) => spot.id === draft.source_id || draft.goals.some((goal) => goal.waypoint_id === spot.id));
  const modes = draft.capacity === 1 ? [singleArm] : draft.strategy === "multi_stop" ? ["both", "right", "left"] : ["both", singleArm];
  const armLabel = (mode) => mode === "both" ? "Both arms" : mode === "left" ? "Left arm" : "Right arm";
  const missing = preview?.visits.filter((visit) => visit.task_repeats > 0 && visit.arm_mode && !visit.task_path) || [];
  return (
    <dialog ref={dialogRef} aria-labelledby="delivery-plan-title" onCancel={(event) => { event.preventDefault(); onClose(); }}
      className="p-0 w-[min(680px,94vw)] max-h-[88vh] rounded-2xl shadow-2xl backdrop:bg-black/40"
      style={{ color: "var(--mc-text)", backgroundColor: "var(--mc-surface)", border: "1px solid var(--mc-border-strong)" }}>
      <div className="p-5 grid gap-4 text-xs">
        <div className="flex items-center justify-between gap-3">
          <h2 id="delivery-plan-title" className="text-base font-bold">Plan</h2>
          <button type="button" aria-label="Close Plan" onClick={onClose} style={buttonStyle}>✕</button>
        </div>
        <p style={{ color: "var(--mc-text-muted)" }}>Set delivery goals. Plan calculates loads and waypoint visits, then Run executes each waypoint's task.</p>
        <div className="grid grid-cols-2 gap-3">
          <label className="grid gap-1">Object<input aria-label="Plan object" value={draft.object_name} maxLength={128} onChange={(event) => update({ object_name: event.target.value })} style={inputStyle} /></label>
          <label className="grid gap-1">Pickup waypoint<select aria-label="Pickup waypoint" value={draft.source_id} onChange={(event) => update({ source_id: event.target.value })} style={inputStyle}><option value="">Select waypoint</option>{waypointOptions}</select></label>
        </div>
        <div className="grid gap-2">
          <div className="flex justify-between items-center"><span className="font-semibold">Delivery goals</span>
            <button type="button" style={buttonStyle} disabled={draft.goals.length >= spots.length - 1} onClick={() => update({ goals: [...draft.goals, { waypoint_id: spots.find((spot) => spot.id !== draft.source_id && !draft.goals.some((goal) => goal.waypoint_id === spot.id))?.id || "", quantity: 1 }] })}>+ Destination</button></div>
          {draft.goals.map((goal, index) => (
            <div key={index} className="grid grid-cols-[1fr_85px_32px] gap-2">
              <select aria-label={`Destination ${index + 1}`} value={goal.waypoint_id} onChange={(event) => updateGoal(index, { waypoint_id: event.target.value })} style={inputStyle}>
                <option value="">Select destination</option>{spots.filter((spot) => spot.id !== draft.source_id).map((spot) => <option key={spot.id} value={spot.id}>{spot.label || spot.id}</option>)}
              </select>
              <input aria-label={`Quantity ${index + 1}`} type="number" min={1} max={10000} step={1} value={goal.quantity} onChange={(event) => updateGoal(index, { quantity: event.target.value === "" ? "" : Number(event.target.value) })} style={inputStyle} />
              <button type="button" aria-label={`Remove destination ${index + 1}`} disabled={draft.goals.length === 1} onClick={() => update({ goals: draft.goals.filter((_, i) => i !== index) })} style={buttonStyle}>−</button>
            </div>
          ))}
        </div>
        <label className="flex justify-between items-center gap-3">Items per load<input aria-label="Items per load" type="number" min={1} max={armTasks ? 2 : 100} step={1} value={draft.capacity} onChange={(event) => update({ capacity: event.target.value === "" ? "" : Number(event.target.value) })} style={{ ...inputStyle, width: 85 }} /></label>
        {armTasks && <details className="rounded-lg p-3" style={{ backgroundColor: "var(--mc-surface-2)" }}>
          <summary className="cursor-pointer font-semibold">Manipulation tasks · 2 items = both arms · 1 item = {singleArm} arm</summary>
          <div className="grid gap-3 mt-3">
            <label className="flex justify-between items-center gap-2">Single-item arm<select aria-label="Single-item arm" value={singleArm} onChange={(event) => update({ single_arm: event.target.value })} style={inputStyle}><option value="right">Right</option><option value="left">Left</option></select></label>
            <p style={{ color: "var(--mc-text-muted)" }}>Save inference tasks as separate XML files in Edit Task, then assign them here. The same hand keeps its item until delivery. Each visit runs its assigned task once.</p>
            {taskSpots.map((spot) => <div key={spot.id} className="grid gap-1.5">
              <span className="font-semibold">{spot.label || spot.id} · {spot.id === draft.source_id ? "Pickup" : "Delivery"}</span>
              <div className="grid gap-2" style={{ gridTemplateColumns: `repeat(${modes.length}, minmax(0, 1fr))` }}>
                {modes.map((mode) => <label key={mode} className="grid gap-1">{armLabel(mode)}<select aria-label={`${spot.label || spot.id} ${mode} task`} value={draft.task_variants?.[spot.id]?.[mode] || ""}
                  onChange={(event) => update({ task_variants: { ...draft.task_variants, [spot.id]: { ...draft.task_variants?.[spot.id], [mode]: event.target.value } } })} style={inputStyle}>
                  <option value="">Select task</option><option value="@default">Default · {localBtPathForSpot(spot).split("/").pop()}</option>
                  {localBtPathsForSpot(spot).map((path) => <option key={path} value={path.split("/").pop()}>{path.split("/").pop()}</option>)}
                </select></label>)}
              </div>
            </div>)}
          </div>
        </details>}
        <details className="rounded-lg p-3" style={{ backgroundColor: "var(--mc-surface-2)" }}>
          <summary className="cursor-pointer font-semibold">Options</summary>
          <div className="grid gap-3 mt-3">
            <label className="grid gap-1">Delivery strategy<select aria-label="Delivery strategy" value={draft.strategy} onChange={(event) => update({ strategy: event.target.value })} style={inputStyle}>
              <option value="round_trip">One destination per load · listed order</option><option value="multi_stop">Multiple destinations per load · nearest first</option></select></label>
            <label className="grid gap-1">Waypoint task execution<select aria-label="Waypoint task execution" value={draft.task_mode} onChange={(event) => update({ task_mode: event.target.value })} style={inputStyle}>
              <option value="by_arms">Select both / single-arm inference task · once per visit</option>
              <option value="per_item">Repeat task once per item</option><option value="per_visit">Run task once per visit (task handles full load)</option></select></label>
            <label className="flex items-center gap-2"><input type="checkbox" checked={draft.return_to_source} onChange={(event) => update({ return_to_source: event.target.checked })} />Return to pickup after the last delivery (navigation only)</label>
            <p style={{ color: "var(--mc-text-muted)" }}>Per-visit tasks can use {"{{plan.quantity}}"} for the load quantity. Nearest first uses straight-line distances, not obstacle-aware path costs.</p>
          </div>
        </details>
        <p style={{ color: "var(--mc-text-muted)" }}>{armTasks ? "Two items use the both-arm task once; one item uses its assigned single-arm task once." : "Use Edit Task to set pickup and delivery actions."} Counts follow successful tasks and do not verify physical objects.</p>
        {error && <div role="alert" className="break-words" style={{ color: "var(--mc-danger)" }}>{error}</div>}
        {preview && <div className="grid gap-2 rounded-xl p-3" style={{ border: "1px solid var(--mc-border)" }} aria-label="Plan preview">
          <div className="font-semibold">{preview.total_quantity} items · {preview.trip_count} loads · {preview.visits.length} visits</div>
          <div className="flex flex-wrap gap-2">{preview.goals.map((goal) => <span key={goal.waypoint_id} className="rounded-md px-2 py-1" style={{ backgroundColor: "var(--mc-accent-soft)" }}>{goal.label}: {goal.quantity} items / {goal.visit_count} visits</span>)}</div>
          <details><summary className="cursor-pointer">View route · ≈ {preview.estimated_distance_m.toFixed(1)} m straight-line</summary>
            <ol className="grid gap-1 mt-2 max-h-40 overflow-auto">{preview.visits.map((visit, index) => <li key={visit.visit_id}>{index + 1}. {labels[visit.waypoint_id]} · {visit.role}{visit.quantity ? ` ×${visit.quantity}` : ""}{visit.arm_mode && visit.arm_mode !== "none" ? ` · ${armLabel(visit.arm_mode)}` : ""} · task ×{visit.task_repeats}</li>)}</ol>
          </details>
          {missing.length > 0 && <span style={{ color: "var(--mc-warning)" }}>Assign {new Set(missing.map((visit) => `${visit.waypoint_id}:${visit.arm_mode}`)).size} missing arm tasks under Manipulation tasks before Run.</span>}
        </div>}
        <div className="flex flex-wrap justify-end gap-2 pt-1">
          {definition?.enabled && <button type="button" disabled={disabled} onClick={() => { onApply({ ...definition, enabled: false }); onClose(); }} style={buttonStyle}>Use manual route</button>}
          <button type="button" disabled={loading || disabled} onClick={generate} style={buttonStyle}>{loading ? "Planning…" : "Generate"}</button>
          <button type="button" disabled={!preview || loading || disabled} onClick={() => { onApply({ ...draft, object_name: draft.object_name.trim(), enabled: true }, preview); onClose(); }} style={{ ...buttonStyle, color: "var(--mc-accent-fg)", backgroundColor: "var(--mc-accent)" }}>Apply Plan</button>
        </div>
      </div>
    </dialog>
  );
}
