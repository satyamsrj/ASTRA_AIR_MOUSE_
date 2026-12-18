import { useCallback, useEffect, useState } from 'react';
import type { PlannedWaypointPin } from '@/components/map/OccupancyGridMap';

export type CockpitView = 'fly' | 'plan' | 'analyze' | 'settings';
export type DataSource = 'simulation' | 'hardware';

export interface LocalMissionPlan {
  waypoints: (PlannedWaypointPin & { z: number; note?: string })[];
  customOrigin: { x: number; y: number } | null;
}

const PLAN_KEY = 'nidar_local_mission_plan_v1';

function loadPlan(): LocalMissionPlan {
  try {
    const raw = window.localStorage.getItem(PLAN_KEY);
    if (!raw) return { waypoints: [], customOrigin: null };
    const parsed = JSON.parse(raw) as Partial<LocalMissionPlan>;
    return {
      waypoints: Array.isArray(parsed.waypoints) ? parsed.waypoints : [],
      customOrigin: parsed.customOrigin ?? null,
    };
  } catch {
    return { waypoints: [], customOrigin: null };
  }
}

export function useMissionPlan() {
  const [plan, setPlan] = useState<LocalMissionPlan>(loadPlan);

  useEffect(() => {
    try {
      window.localStorage.setItem(PLAN_KEY, JSON.stringify(plan));
    } catch {
      /* ignore storage errors */
    }
  }, [plan]);

  const addWaypoint = useCallback((x: number, y: number, z = 1.2, note?: string) => {
    setPlan((prev) => ({
      ...prev,
      waypoints: [
        ...prev.waypoints,
        { id: Date.now() + prev.waypoints.length, x: Number(x.toFixed(2)), y: Number(y.toFixed(2)), z, note },
      ],
    }));
  }, []);

  const updateWaypoint = useCallback((id: number, patch: Partial<PlannedWaypointPin & { z: number; note?: string }>) => {
    setPlan((prev) => ({
      ...prev,
      waypoints: prev.waypoints.map((w) => (w.id === id ? { ...w, ...patch } : w)),
    }));
  }, []);

  const removeWaypoint = useCallback((id: number) => {
    setPlan((prev) => ({
      ...prev,
      waypoints: prev.waypoints.filter((w) => w.id !== id),
    }));
  }, []);

  const clearWaypoints = useCallback(() => {
    setPlan((prev) => ({ ...prev, waypoints: [] }));
  }, []);

  const setCustomOrigin = useCallback((origin: { x: number; y: number } | null) => {
    setPlan((prev) => ({
      ...prev,
      customOrigin: origin ? { x: Number(origin.x.toFixed(2)), y: Number(origin.y.toFixed(2)) } : null,
    }));
  }, []);

  const replacePlan = useCallback((next: LocalMissionPlan) => {
    setPlan(next);
  }, []);

  return {
    plan,
    addWaypoint,
    updateWaypoint,
    removeWaypoint,
    clearWaypoints,
    setCustomOrigin,
    replacePlan,
  };
}
