import type { Cone, PathPoint, Pose3D, TrackData } from '../types/track';

export interface TransformOrigin {
  x: number;
  y: number;
}

export type MirrorAxis = 'x' | 'y';

export interface TranslateParams {
  dx: number;
  dy: number;
}

export interface RotateParams {
  angleRad: number;
  origin?: TransformOrigin;
}

export interface ScaleParams {
  scale: number;
  origin?: TransformOrigin;
}

export interface MirrorParams {
  axis: MirrorAxis;
  origin?: TransformOrigin;
}

function normalizeAngle(angleRad: number): number {
  const twoPi = Math.PI * 2;
  let normalized = angleRad % twoPi;
  if (normalized <= -Math.PI) {
    normalized += twoPi;
  }
  if (normalized > Math.PI) {
    normalized -= twoPi;
  }
  return normalized;
}

function resolveOrigin(track: TrackData, origin?: TransformOrigin): TransformOrigin {
  return origin ?? { x: track.start_pose.x, y: track.start_pose.y };
}

function translatePoint<T extends PathPoint>(point: T, dx: number, dy: number): T {
  return {
    ...point,
    x: point.x + dx,
    y: point.y + dy,
  };
}

function rotateXY(x: number, y: number, angleRad: number, origin: TransformOrigin): { x: number; y: number } {
  const tx = x - origin.x;
  const ty = y - origin.y;
  const cosA = Math.cos(angleRad);
  const sinA = Math.sin(angleRad);
  return {
    x: origin.x + tx * cosA - ty * sinA,
    y: origin.y + tx * sinA + ty * cosA,
  };
}

function rotatePose<T extends Pose3D>(pose: T, angleRad: number, origin: TransformOrigin): T {
  const rotated = rotateXY(pose.x, pose.y, angleRad, origin);
  return {
    ...pose,
    x: rotated.x,
    y: rotated.y,
    yaw: normalizeAngle(pose.yaw + angleRad),
  };
}

function rotatePoint3D<T extends PathPoint>(point: T, angleRad: number, origin: TransformOrigin): T {
  const rotated = rotateXY(point.x, point.y, angleRad, origin);
  return {
    ...point,
    x: rotated.x,
    y: rotated.y,
  };
}

function scalePoint<T extends PathPoint>(point: T, factor: number, origin: TransformOrigin): T {
  return {
    ...point,
    x: origin.x + (point.x - origin.x) * factor,
    y: origin.y + (point.y - origin.y) * factor,
  };
}

function mirrorPoint<T extends PathPoint>(point: T, axis: MirrorAxis, origin: TransformOrigin): T {
  if (axis === 'x') {
    return {
      ...point,
      x: point.x,
      y: origin.y - (point.y - origin.y),
    };
  }

  return {
    ...point,
    x: origin.x - (point.x - origin.x),
    y: point.y,
  };
}

function mirrorPose(cone: Cone | Pose3D, axis: MirrorAxis, origin: TransformOrigin): Cone | Pose3D {
  const mirrored = mirrorPoint(cone, axis, origin);
  const nextYaw = axis === 'x' ? -cone.yaw : Math.PI - cone.yaw;
  return {
    ...mirrored,
    yaw: normalizeAngle(nextYaw),
  };
}

function mapPathPoints(track: TrackData, transform: (point: PathPoint) => PathPoint): TrackData['path'] {
  return {
    ...track.path,
    points: Object.fromEntries(Object.entries(track.path.points).map(([pointId, point]) => [pointId, transform(point)])),
    segments: track.path.segments,
    order: track.path.order,
  };
}

export function translateTrack(track: TrackData, params: TranslateParams): TrackData {
  const { dx, dy } = params;
  if (!Number.isFinite(dx) || !Number.isFinite(dy) || (dx === 0 && dy === 0)) {
    return track;
  }

  return {
    ...track,
    start_pose: translatePoint(track.start_pose, dx, dy),
    cones: track.cones.map((cone) => translatePoint(cone, dx, dy)),
    path: mapPathPoints(track, (point) => translatePoint(point, dx, dy)),
  };
}

export function rotateTrack(track: TrackData, params: RotateParams): TrackData {
  const { angleRad } = params;
  if (!Number.isFinite(angleRad) || angleRad === 0) {
    return track;
  }

  const origin = resolveOrigin(track, params.origin);
  return {
    ...track,
    start_pose: rotatePose(track.start_pose, angleRad, origin),
    cones: track.cones.map((cone) => rotatePose(cone, angleRad, origin) as Cone),
    path: mapPathPoints(track, (point) => rotatePoint3D(point, angleRad, origin)),
  };
}

export function scaleTrack(track: TrackData, params: ScaleParams): TrackData {
  const factor = params.scale;
  if (!Number.isFinite(factor) || factor <= 0 || factor === 1) {
    return track;
  }

  const origin = resolveOrigin(track, params.origin);
  return {
    ...track,
    start_pose: scalePoint(track.start_pose, factor, origin),
    cones: track.cones.map((cone) => scalePoint(cone, factor, origin)),
    path: mapPathPoints(track, (point) => scalePoint(point, factor, origin)),
  };
}

export function mirrorTrack(track: TrackData, params: MirrorParams): TrackData {
  const origin = resolveOrigin(track, params.origin);
  return {
    ...track,
    start_pose: mirrorPose(track.start_pose, params.axis, origin) as Pose3D,
    cones: track.cones.map((cone) => mirrorPose(cone, params.axis, origin) as Cone),
    path: mapPathPoints(track, (point) => mirrorPoint(point, params.axis, origin)),
  };
}
