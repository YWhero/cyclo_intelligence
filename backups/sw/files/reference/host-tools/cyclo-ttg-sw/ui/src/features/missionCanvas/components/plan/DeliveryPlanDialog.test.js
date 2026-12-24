import RunSessionPanel from '../run/RunSessionPanel';
import DesignStageSidebar from '../stages/DesignStageSidebar';
import { fireEvent, render, screen, waitFor } from "@testing-library/react";
import DeliveryPlanDialog from "./DeliveryPlanDialog";
import { planNavigationMission } from "../../../../utils/navigationMissionsApi";

jest.mock("../../../../utils/navigationMissionsApi", () => ({ planNavigationMission: jest.fn() }));
const spots = ["S", "A"].map((id, i) => ({ id, label: id, pose: { x: i, y: 0 } }));
const result = { total_quantity: 3, trip_count: 3, estimated_distance_m: 6,
  goals: [{ waypoint_id: "A", label: "A", quantity: 3, visit_count: 3 }], visits: [] };

beforeAll(() => { HTMLDialogElement.prototype.showModal = function showModal() { this.setAttribute("open", ""); }; });
beforeEach(() => { planNavigationMission.mockResolvedValue(result); });

test("previews without applying, invalidates edited previews, then applies goals", async () => {
  const onApply = jest.fn();
  render(<DeliveryPlanDialog spots={spots} mapName="factory" onApply={onApply} onClose={jest.fn()} />);
  fireEvent.change(screen.getByLabelText("Plan object"), { target: { value: "pad" } });
  fireEvent.change(screen.getByLabelText("Quantity 1"), { target: { value: "3" } });
  fireEvent.click(screen.getByText("Generate"));
  await screen.findByLabelText("Plan preview");
  expect(onApply).not.toHaveBeenCalled();
  expect(planNavigationMission.mock.calls[0][1].definition.goals).toEqual([{ waypoint_id: "A", quantity: 3 }]);
  fireEvent.change(screen.getByLabelText("Items per load"), { target: { value: "1" } });
  expect(screen.queryByLabelText("Plan preview")).toBeNull();
  expect(screen.getByText("Apply Plan")).toBeDisabled();
  fireEvent.click(screen.getByText("Generate"));
  await waitFor(() => expect(screen.getByText("Apply Plan")).toBeEnabled());
  fireEvent.click(screen.getByText("Apply Plan"));
  expect(onApply).toHaveBeenCalledWith(expect.objectContaining({ enabled: true, object_name: "pad", capacity: 1 }), result);
});

test("manual route selection retains the saved goal definition", () => {
  const definition = { enabled: true, object_name: "pad", source_id: "S", goals: [{ waypoint_id: "A", quantity: 3 }] };
  const onApply = jest.fn();
  render(<DeliveryPlanDialog spots={spots} mapName="factory" definition={definition} onApply={onApply} onClose={jest.fn()} />);
  fireEvent.click(screen.getByText("Use manual route"));
  expect(onApply).toHaveBeenCalledWith({ ...definition, enabled: false });
});

test("new plans default to both/single-arm tasks and store separate inference bindings", async () => {
  const onApply = jest.fn();
  render(<DeliveryPlanDialog spots={spots.map((spot) => ({ ...spot, local_bt_files: ["locals/both.xml", "locals/right.xml"] }))} mapName="factory" onApply={onApply} onClose={jest.fn()} />);
  fireEvent.change(screen.getByLabelText("Plan object"), { target: { value: "pad" } });
  fireEvent.click(screen.getByText(/Manipulation tasks ·/));
  fireEvent.change(screen.getByLabelText("S both task"), { target: { value: "both.xml" } });
  fireEvent.change(screen.getByLabelText("S right task"), { target: { value: "right.xml" } });
  fireEvent.click(screen.getByText("Generate"));
  await waitFor(() => expect(screen.getByText("Apply Plan")).toBeEnabled());
  fireEvent.click(screen.getByText("Apply Plan"));
  expect(onApply).toHaveBeenCalledWith(expect.objectContaining({ version: 2, capacity: 2,
    task_mode: "by_arms", single_arm: "right", task_variants: { S: { both: "both.xml", right: "right.xml" } } }), result);
});

test("opening a legacy one/two-item plan prepares arm-based tasks without saving automatically", () => {
  const onApply = jest.fn();
  render(<DeliveryPlanDialog spots={spots} mapName="factory" definition={{ version: 1, capacity: 2,
    task_mode: "per_item", source_id: "S", object_name: "pad", goals: [{ waypoint_id: "A", quantity: 3 }] }}
    onApply={onApply} onClose={jest.fn()} />);
  expect(screen.getByLabelText("Waypoint task execution")).toHaveValue("by_arms");
  expect(onApply).not.toHaveBeenCalled();
});


test("Design repeat selector persists Forever as zero", () => {
  const change = jest.fn();
  render(<DesignStageSidebar designDocumentReady designPanelSpots={[]} designPanelBehaviorNodes={[]}
    designPanelRouteSpots={[]} missionFlowEdges={[]} onRouteRepeatCountChange={change} />);
  fireEvent.change(screen.getByLabelText("Repeat route"), { target: { value: "forever" } });
  expect(change).toHaveBeenCalledWith(0);
  expect(planNavigationMission).not.toHaveBeenCalled();
});

test("Run displays confirmed delivered quantity and route pass", () => {
  render(<RunSessionPanel mapName="factory" missionNames={[]} runner={{
    total: 1, currentIndex: 0, status: 'failed', repeatCount: 3, iteration: 2,
    deliveryPlan: { object_name: 'pad', trip_count: 2,
      goals: [{ waypoint_id: 'A', label: 'Destination', quantity: 3 }] },
    progress: [{ id: 'A', label: 'Destination', state: 'failed', completedUnits: 1,
      planVisit: { waypoint_id: 'A', role: 'delivery', quantity: 3 } }],
  }} />);
  expect(screen.getByLabelText('Delivery progress')).toHaveTextContent('1 / 3');
  expect(screen.getByText('2 / 3')).toBeInTheDocument();
});
