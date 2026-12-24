import { localBtPathForSpot, localBtPathsForSpot } from "./missionBtFiles";
import { isEmptyBt } from "../../../hooks/missionRunnerCore";

export function deliveryExecutionSpots(spots, plan) {
  const byId = new Map(spots.map((spot) => [spot.id, spot]));
  return plan.visits.map((visit) => {
    const spot = byId.get(visit.waypoint_id);
    if (!spot) throw new Error(`Plan waypoint ${visit.waypoint_id} no longer exists`);
    return { ...spot, planVisit: visit };
  });
}

export function requireDeliveryTasks(spots, plan, btFiles) {
  deliveryExecutionSpots(spots, plan).forEach((spot) => {
    if (spot.planVisit.task_repeats === 0) return;
    const path = deliveryTaskPath(spot);
    if (!path || !localBtPathsForSpot(spot).includes(path)) {
      throw new Error(`Select the ${spot.planVisit.arm_mode || "transfer"} arms ${spot.planVisit.role} task for ${spot.label || spot.id} in Plan.`);
    }
    if (isEmptyBt(btFiles[path])) {
      throw new Error(`Plan needs a ${spot.planVisit.role} task at ${spot.label || spot.id}. Use Edit Task in Design.`);
    }
  });
}

export function deliveryTaskPath(spot) {
  return spot?.planVisit?.arm_mode
    ? spot.planVisit.task_path || "" : localBtPathForSpot(spot);
}

// Return visits only navigate. All other visits reuse the authored local task.
// Optional placeholders let a batch task consume the planned load quantity.
export function deliveryTaskXml(spot, btFiles) {
  if (spot?.planVisit?.role === "return") return "";
  const xml = spot ? btFiles[deliveryTaskPath(spot)] || "" : "";
  if (!spot?.planVisit) return xml;
  const values = { ...spot.planVisit,
    arms: spot.planVisit.arms?.join(",") || "",
    quantity: spot.planVisit.quantity / spot.planVisit.task_repeats };
  const escape = (value) => String(value).replace(/&/g, "&amp;").replace(/</g, "&lt;")
    .replace(/>/g, "&gt;").replace(/"/g, "&quot;").replace(/'/g, "&apos;");
  return xml.replace(/\{\{plan\.(quantity|object_name|role|trip|waypoint_id|visit_id|arm_mode|arms)\}\}/g,
    (_, key) => escape(values[key]));
}

export function deliveryGoalProgress(plan, progress) {
  return plan.goals.map((goal) => ({ ...goal, completed: progress.reduce((sum, entry) => (
    entry.planVisit?.role === "delivery" && entry.id === goal.waypoint_id
      ? sum + (entry.completedUnits || 0) : sum
  ), 0) }));
}
