import type { Point3D, Pose3D } from '../types/track';

export interface ViewportState {
  scale: number;
  panX: number;
  panY: number;
}

export interface ScreenPoint {
  x: number;
  y: number;
}

export const DEFAULT_GRID_SNAP_STEP = 1;

export const defaultViewport: ViewportState = {
  scale: 32,
  panX: 0,
  panY: 0,
};

export function worldToScreen(point: Point3D | Pose3D, width: number, height: number, viewport: ViewportState): ScreenPoint {
  return {
    x: width * 0.5 + viewport.panX + point.x * viewport.scale,
    y: height * 0.5 + viewport.panY - point.y * viewport.scale,
  };
}

export function screenToWorld(screen: ScreenPoint, width: number, height: number, viewport: ViewportState): Point3D {
  return {
    x: (screen.x - width * 0.5 - viewport.panX) / viewport.scale,
    y: -(screen.y - height * 0.5 - viewport.panY) / viewport.scale,
    z: 0,
  };
}

export function clampScale(scale: number): number {
  return Math.min(200, Math.max(8, scale));
}

export function sanitizeSnapStep(step: number): number {
  if (!Number.isFinite(step) || step <= 0) {
    return DEFAULT_GRID_SNAP_STEP;
  }
  return step;
}

export function snapScalar(value: number, step = DEFAULT_GRID_SNAP_STEP): number {
  const safeStep = sanitizeSnapStep(step);
  return Math.round(value / safeStep) * safeStep;
}

export function snapPoint<T extends Point3D>(point: T, step = DEFAULT_GRID_SNAP_STEP): T {
  return {
    ...point,
    x: snapScalar(point.x, step),
    y: snapScalar(point.y, step),
  };
}

export function coneRadius(size: 'big' | 'small'): number {
  return size === 'big' ? 0.45 : 0.28;
}

export function poseArrowEnd(pose: Pose3D, length = 1.5): Point3D {
  return {
    x: pose.x + Math.cos(pose.yaw) * length,
    y: pose.y + Math.sin(pose.yaw) * length,
    z: pose.z,
  };
}
