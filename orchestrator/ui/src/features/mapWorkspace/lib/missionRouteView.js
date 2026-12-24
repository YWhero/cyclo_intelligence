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

import {
  filterMissionFlowEdges,
  missionFlowEdgesForRouteOrder,
  missionStepSpotsFromMissionFlow,
} from "./missionFlow";
import { spotForMapDisplay } from "./missionSpots";
import { deliveryExecutionSpots } from "./deliveryPlan";

// Build one immutable view of a mission document for a specific map. Design
// and Run call this independently so a stage switch cannot make authoring
// handlers accidentally consume the read-only Run snapshot (or vice versa).
export function deriveMissionRouteView({
  spots = [],
  flowNodes = [],
  flowEdges = [],
  map = null,
  routeSourceId = "",
  deliveryPlan = null,
} = {}) {
  const visibleSpots = spots.map((spot) => spotForMapDisplay(spot, map));
  const routeEdges = filterMissionFlowEdges(deliveryPlan
    ? missionFlowEdgesForRouteOrder(deliveryPlan.visits.map((visit) => visit.waypoint_id))
    : flowEdges, visibleSpots);
  const executionSpots = deliveryPlan
    ? deliveryExecutionSpots(visibleSpots, deliveryPlan)
    : missionStepSpotsFromMissionFlow(visibleSpots, flowNodes, routeEdges);
  // Every visit is editable, including a final visit to the starting waypoint.
  const order = executionSpots.map((spot, index) => ({
    id: spot.id,
    order: index + 1,
  }));
  const sourceSpot = routeSourceId
    ? visibleSpots.find((spot) => spot.id === routeSourceId)
    : null;
  const treeSpots = executionSpots.length > 0
    ? executionSpots
    : sourceSpot ? [sourceSpot] : [];

  return {
    visibleSpots,
    routeEdges,
    orderedSpots: executionSpots,
    executionSpots,
    treeSpots,
    closed: false,
    order,
  };
}
