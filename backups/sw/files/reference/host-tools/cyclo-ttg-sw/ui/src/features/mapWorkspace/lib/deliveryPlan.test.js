import { deliveryExecutionSpots, deliveryTaskXml, deliveryGoalProgress, requireDeliveryTasks } from "./deliveryPlan";

const task = '<root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree"><Wait duration="{{plan.quantity}}" name="{{plan.object_name}}"/></BehaviorTree></root>';
const spots = [{ id: "S", linked_bt_tree: "locals/S/main.xml", pose: { x: 0, y: 0 } },
  { id: "A", linked_bt_tree: "locals/A/main.xml", pose: { x: 1, y: 0 } }];
const files = { "locals/S/main.xml": task, "locals/A/main.xml": task };
const plan = { goals: [{ waypoint_id: "A", quantity: 3 }], visits: [
  { visit_id: "v1", waypoint_id: "S", role: "pickup", quantity: 2, task_repeats: 2 },
  { visit_id: "v2", waypoint_id: "A", role: "delivery", quantity: 2, task_repeats: 2, object_name: 'pad & "bag"' },
  { visit_id: "v3", waypoint_id: "S", role: "return", quantity: 0, task_repeats: 0 },
] };

test("preserves repeated waypoint visits without modifying authoring spots", () => {
  const execution = deliveryExecutionSpots(spots, plan);
  expect(execution.map((spot) => spot.id)).toEqual(["S", "A", "S"]);
  expect(execution[0].planVisit.visit_id).not.toBe(execution[2].planVisit.visit_id);
  expect(spots[0].planVisit).toBeUndefined();
  expect(deliveryTaskXml(execution[2], files)).toBe("");
});

test("binds per-item quantity and escapes XML; supports full-load task mode", () => {
  const spot = deliveryExecutionSpots(spots, plan)[1];
  expect(deliveryTaskXml(spot, files)).toContain('duration="1"');
  expect(deliveryTaskXml(spot, files)).toContain('name="pad &amp; &quot;bag&quot;"');
  expect(deliveryTaskXml({ ...spot, planVisit: { ...spot.planVisit, task_repeats: 1 } }, files)).toContain('duration="2"');
});

test("empty pickup or delivery tasks cannot start; return is navigation-only", () => {
  expect(() => requireDeliveryTasks(spots, plan, files)).not.toThrow();
  expect(() => requireDeliveryTasks(spots, plan, { ...files, "locals/A/main.xml": "" })).toThrow("delivery task");
});

test("delivered progress ignores pickup and counts only completed units", () => {
  const progress = deliveryExecutionSpots(spots, plan).map((spot, i) => ({ id: spot.id, planVisit: spot.planVisit, completedUnits: i === 0 ? 2 : i === 1 ? 1 : 0 }));
  expect(deliveryGoalProgress(plan, progress)[0].completed).toBe(1);
});

test("selects both-arm or single-arm task without repeating a two-item inference", () => {
  const armSpot = { ...spots[1], local_bt_files: ["locals/A/both.xml", "locals/A/right.xml"], planVisit: {
    ...plan.visits[1], task_repeats: 1, arm_mode: "both", arms: ["right", "left"], task_path: "locals/A/both.xml",
  } };
  const armFiles = { ...files, "locals/A/both.xml": '<Wait duration="{{plan.quantity}}" name="{{plan.arm_mode}}"/>',
    "locals/A/right.xml": '<Wait name="{{plan.arms}}" duration="1"/>' };
  expect(deliveryTaskXml(armSpot, armFiles)).toBe('<Wait duration="2" name="both"/>');
  expect(deliveryTaskXml({ ...armSpot, planVisit: { ...armSpot.planVisit, quantity: 1,
    arm_mode: "right", arms: ["right"], task_path: "locals/A/right.xml" } }, armFiles)).toBe('<Wait name="right" duration="1"/>');
  const incomplete = { visits: [{ ...armSpot.planVisit, waypoint_id: "A", task_path: "" }] };
  expect(() => requireDeliveryTasks(spots, incomplete, files)).toThrow("Select the both arms");
});
