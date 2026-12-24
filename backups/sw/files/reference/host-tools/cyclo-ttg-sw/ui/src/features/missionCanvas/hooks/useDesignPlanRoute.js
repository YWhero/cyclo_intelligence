import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { planNavigationMission } from "../../../utils/navigationMissionsApi";
import { missionWaypointsFromSpots } from "../../mapWorkspace/lib/missionSpots";
import { deriveMissionRouteView } from "../../mapWorkspace/lib/missionRouteView";

const EMPTY_PLAN = { visits: [] };

// A derived Design view; the manual flow remains owned by the route editor.
// Neither a generated preview nor switching modes writes manual nodes/edges.
export default function useDesignPlanRoute({ definition, spots, mapName, missionName, ready }) {
  const waypoints = useMemo(() => missionWaypointsFromSpots(spots), [spots]);
  const keyFor = useCallback((value) => JSON.stringify({
    mapName, missionName, definition: { ...value, enabled: true }, waypoints,
  }), [mapName, missionName, waypoints]);
  const key = keyFor(definition);
  const active = Boolean(definition?.enabled && ready);
  const cacheRef = useRef(null);
  const [snapshot, setSnapshot] = useState(null);
  const acceptPreview = useCallback((value, plan) => {
    if (!plan) return;
    const next = { key: keyFor(value), plan, error: "" };
    cacheRef.current = next;
    setSnapshot(next);
  }, [keyFor]);

  useEffect(() => {
    if (!active || (cacheRef.current?.key === key && cacheRef.current.plan)) return;
    let cancelled = false;
    setSnapshot({ key, plan: null, error: "" });
    const payload = JSON.parse(key);
    planNavigationMission(mapName, { definition: payload.definition, waypoints: payload.waypoints })
      .then((plan) => {
        if (cancelled) return;
        const next = { key, plan, error: "" };
        cacheRef.current = next;
        setSnapshot(next);
      })
      .catch((error) => {
        if (!cancelled) setSnapshot({ key, plan: null, error: error.message || "Unable to generate Plan route" });
      });
    return () => { cancelled = true; };
  }, [active, key, mapName]);

  const current = snapshot?.key === key ? snapshot : null;
  const plan = current?.plan || null;
  const routeView = useMemo(() => deriveMissionRouteView({
    spots, deliveryPlan: plan || EMPTY_PLAN,
  }), [spots, plan]);
  return {
    routeView, acceptPreview,
    loading: active && !plan && !current?.error,
    error: active ? current?.error || "" : "",
  };
}
