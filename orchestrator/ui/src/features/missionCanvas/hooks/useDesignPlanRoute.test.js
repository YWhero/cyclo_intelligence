import { act, renderHook, waitFor } from "@testing-library/react";
import useDesignPlanRoute from "./useDesignPlanRoute";
import { planNavigationMission } from "../../../utils/navigationMissionsApi";

jest.mock("../../../utils/navigationMissionsApi", () => ({ planNavigationMission: jest.fn() }));
const spots = ["S", "A"].map((id, x) => ({ id, label: id, pose: { x, y: 0 } }));
const definition = { version: 2, enabled: true, object_name: "pad", source_id: "S", capacity: 2,
  goals: [{ waypoint_id: "A", quantity: 3 }] };
const plan = { visits: ["S", "A", "S", "A", "S"].map((id, index) => ({
  visit_id: `v${index}`, waypoint_id: id, quantity: index < 2 ? 2 : 1,
  role: index === 4 ? "return" : index % 2 ? "delivery" : "pickup",
})) };
const options = { definition, spots, mapName: "map", missionName: "delivery", ready: true };
const deferred = () => {
  let resolve;
  const promise = new Promise((done) => { resolve = done; });
  return { promise, resolve };
};

beforeEach(() => { jest.clearAllMocks(); planNavigationMission.mockResolvedValue(plan); });

test("Apply seeds the generated route immediately without a second API calculation", () => {
  const view = renderHook((props) => useDesignPlanRoute(props), { initialProps: {
    ...options, definition: { ...definition, enabled: false },
  } });
  act(() => { view.result.current.acceptPreview(definition, plan); });
  view.rerender(options);
  expect(view.result.current.routeView.treeSpots.map((spot) => spot.id)).toEqual(["S", "A", "S", "A", "S"]);
  expect(view.result.current.loading).toBe(false);
  expect(planNavigationMission).not.toHaveBeenCalled();
});

test("reload regenerates Plan; Manual then Plan reuses it without losing the definition", async () => {
  const view = renderHook((props) => useDesignPlanRoute(props), { initialProps: options });
  await waitFor(() => expect(view.result.current.loading).toBe(false));
  expect(planNavigationMission).toHaveBeenCalledTimes(1);
  view.rerender({ ...options, definition: { ...definition, enabled: false } });
  view.rerender(options);
  expect(view.result.current.routeView.routeEdges).toHaveLength(4);
  expect(planNavigationMission).toHaveBeenCalledTimes(1);
  expect(definition.goals).toEqual([{ waypoint_id: "A", quantity: 3 }]);
});

test("a changed waypoint recalculates the plan and hides the previous arrows while loading", async () => {
  const next = deferred();
  planNavigationMission.mockResolvedValueOnce(plan).mockReturnValueOnce(next.promise);
  const view = renderHook((props) => useDesignPlanRoute(props), { initialProps: options });
  await waitFor(() => expect(view.result.current.loading).toBe(false));
  view.rerender({ ...options, spots: spots.map((spot) => ({ ...spot, pose: { ...spot.pose, x: 10 } })) });
  expect(view.result.current.loading).toBe(true);
  expect(view.result.current.routeView.routeEdges).toEqual([]);
  await act(async () => { next.resolve(plan); });
  expect(view.result.current.routeView.treeSpots[0].pose.x).toBe(10);
  expect(planNavigationMission).toHaveBeenCalledTimes(2);
});

test("late responses from a previous mission cannot replace the current route", async () => {
  const old = deferred();
  const fresh = { visits: [{ visit_id: "new", waypoint_id: "A", quantity: 4 }] };
  planNavigationMission.mockReturnValueOnce(old.promise).mockResolvedValueOnce(fresh);
  const view = renderHook((props) => useDesignPlanRoute(props), { initialProps: options });
  view.rerender({ ...options, missionName: "other" });
  await waitFor(() => expect(view.result.current.loading).toBe(false));
  await act(async () => { old.resolve(plan); });
  expect(view.result.current.routeView.treeSpots.map((spot) => spot.planVisit.visit_id)).toEqual(["new"]);
});

test("a planning error shows no misleading manual arrows and can be retried by mode switching", async () => {
  planNavigationMission.mockRejectedValueOnce(new Error("Destination no longer exists"));
  const view = renderHook((props) => useDesignPlanRoute(props), { initialProps: options });
  await waitFor(() => expect(view.result.current.error).toBe("Destination no longer exists"));
  expect(view.result.current.routeView.routeEdges).toEqual([]);
  view.rerender({ ...options, definition: { ...definition, enabled: false } });
  expect(view.result.current.error).toBe("");
  view.rerender(options);
  await waitFor(() => expect(view.result.current.routeView.routeEdges).toHaveLength(4));
});
