import type { Cone, EntityTargetId, Point3D, Pose3D, TrackData } from '../types/track';
import { createDefaultCone, createDefaultMidPoint } from './defaults';

export interface IndexedTrackResult {
  track: TrackData;
  index: number;
}

export interface PositionUpdate {
  targetId: 'start_pose' | `cone:${number}` | `mid_point:${number}`;
  x: number;
  y: number;
}

export interface RotateSelectionParams {
  selectedIds: EntityTargetId[];
  angleRad: number;
  origin?: { x: number; y: number };
}

type RotatableTargetId = 'start_pose' | `cone:${number}` | `mid_point:${number}`;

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

function rotateXY(x: number, y: number, angleRad: number, origin: { x: number; y: number }): { x: number; y: number } {
  const tx = x - origin.x;
  const ty = y - origin.y;
  const cosA = Math.cos(angleRad);
  const sinA = Math.sin(angleRad);
  return {
    x: origin.x + tx * cosA - ty * sinA,
    y: origin.y + tx * sinA + ty * cosA,
  };
}

function collectSelectedWorldPoints(track: TrackData, selectedIds: EntityTargetId[]): Array<{ targetId: RotatableTargetId; x: number; y: number }> {
  const rotatableIds = selectedIds.filter((targetId): targetId is RotatableTargetId => targetId !== 'track');

  return rotatableIds.flatMap((targetId): Array<{ targetId: RotatableTargetId; x: number; y: number }> => {
    if (targetId === 'start_pose') {
      return [{ targetId, x: track.start_pose.x, y: track.start_pose.y }];
    }
    if (targetId.startsWith('cone:')) {
      const index = Number(targetId.split(':')[1]);
      const cone = track.cones[index];
      return cone ? [{ targetId, x: cone.x, y: cone.y }] : [];
    }
    if (targetId.startsWith('mid_point:')) {
      const index = Number(targetId.split(':')[1]);
      const point = track.mid_points?.[index];
      return point ? [{ targetId, x: point.x, y: point.y }] : [];
    }
    return [];
  });
}

export function cloneTrackData(track: TrackData): TrackData {
  return {
    ...track,
    start_pose: { ...track.start_pose },
    cones: track.cones.map((cone) => ({ ...cone })),
    mid_points: track.mid_points?.map((point) => ({ ...point })),
  };
}

export interface ClipboardSnapshot {
  cones: Cone[];
  midPoints: Point3D[];
}

export interface PasteClipboardResult {
  track: TrackData;
  selectedIds: EntityTargetId[];
}

export interface PasteClipboardParams {
  clipboard: ClipboardSnapshot;
  offsetX?: number;
  offsetY?: number;
}

export function copyEntities(track: TrackData, selectedIds: EntityTargetId[]): ClipboardSnapshot | null {
  const coneIndexes = selectedIds
    .filter((item): item is `cone:${number}` => item.startsWith('cone:'))
    .map((item) => Number(item.split(':')[1]));
  const midPointIndexes = selectedIds
    .filter((item): item is `mid_point:${number}` => item.startsWith('mid_point:'))
    .map((item) => Number(item.split(':')[1]));

  const cones = coneIndexes
    .map((index) => track.cones[index])
    .filter((cone): cone is Cone => Boolean(cone))
    .map((cone) => ({ ...cone }));

  const midPoints = midPointIndexes
    .map((index) => track.mid_points?.[index])
    .filter((point): point is Point3D => Boolean(point))
    .map((point) => ({ ...point }));

  if (cones.length === 0 && midPoints.length === 0) {
    return null;
  }

  return {
    cones,
    midPoints,
  };
}

export function pasteClipboard(track: TrackData, params: PasteClipboardParams): PasteClipboardResult {
  const { clipboard } = params;
  const offsetX = params.offsetX ?? 1;
  const offsetY = params.offsetY ?? -1;

  let nextTrack = track;
  const selectedIds: EntityTargetId[] = [];

  clipboard.cones.forEach((cone) => {
    const result = addCone(nextTrack, {
      ...cone,
      x: cone.x + offsetX,
      y: cone.y + offsetY,
    });
    nextTrack = result.track;
    selectedIds.push(`cone:${result.index}`);
  });

  clipboard.midPoints.forEach((point) => {
    const result = addMidPoint(nextTrack, {
      ...point,
      x: point.x + offsetX,
      y: point.y + offsetY,
    });
    nextTrack = result.track;
    selectedIds.push(`mid_point:${result.index}`);
  });

  return {
    track: nextTrack,
    selectedIds,
  };
}

export function rotateSelection(track: TrackData, params: RotateSelectionParams): TrackData {
  const { angleRad, selectedIds } = params;
  if (!Number.isFinite(angleRad) || angleRad === 0) {
    return track;
  }

  const selectedPoints = collectSelectedWorldPoints(track, selectedIds);
  if (selectedPoints.length === 0) {
    return track;
  }

  const minX = Math.min(...selectedPoints.map((item) => item.x));
  const maxX = Math.max(...selectedPoints.map((item) => item.x));
  const minY = Math.min(...selectedPoints.map((item) => item.y));
  const maxY = Math.max(...selectedPoints.map((item) => item.y));
  const origin = params.origin ?? {
    x: (minX + maxX) * 0.5,
    y: (minY + maxY) * 0.5,
  };

  const targetIds = new Set(selectedIds);

  return {
    ...track,
    start_pose: targetIds.has('start_pose')
      ? {
          ...track.start_pose,
          ...rotateXY(track.start_pose.x, track.start_pose.y, angleRad, origin),
          yaw: normalizeAngle(track.start_pose.yaw + angleRad),
        }
      : track.start_pose,
    cones: track.cones.map((cone, index) => {
      const targetId = `cone:${index}` as const;
      if (!targetIds.has(targetId)) {
        return cone;
      }
      const rotated = rotateXY(cone.x, cone.y, angleRad, origin);
      return {
        ...cone,
        x: rotated.x,
        y: rotated.y,
        yaw: normalizeAngle(cone.yaw + angleRad),
      };
    }),
    mid_points: track.mid_points?.map((point, index) => {
      const targetId = `mid_point:${index}` as const;
      if (!targetIds.has(targetId)) {
        return point;
      }
      return {
        ...point,
        ...rotateXY(point.x, point.y, angleRad, origin),
      };
    }),
  };
}

export function batchPatchCones(track: TrackData, indexes: number[], patch: Partial<Cone>): TrackData {
  if (indexes.length === 0) {
    return track;
  }
  const targetIndexes = new Set(indexes);
  let changed = false;
  const cones = track.cones.map((cone, index) => {
    if (!targetIndexes.has(index)) {
      return cone;
    }
    const nextCone = { ...cone, ...patch };
    const currentChanged = (Object.keys(patch) as Array<keyof Cone>).some((key) => nextCone[key] !== cone[key]);
    changed ||= currentChanged;
    return currentChanged ? nextCone : cone;
  });
  return changed ? { ...track, cones } : track;
}

export function batchPatchMidPoints(track: TrackData, indexes: number[], patch: Partial<Point3D>): TrackData {
  if (indexes.length === 0) {
    return track;
  }
  const midPoints = track.mid_points ?? [];
  const targetIndexes = new Set(indexes);
  let changed = false;
  const nextMidPoints = midPoints.map((point, index) => {
    if (!targetIndexes.has(index)) {
      return point;
    }
    const nextPoint = { ...point, ...patch };
    const currentChanged = (Object.keys(patch) as Array<keyof Point3D>).some((key) => nextPoint[key] !== point[key]);
    changed ||= currentChanged;
    return currentChanged ? nextPoint : point;
  });
  return changed ? { ...track, mid_points: nextMidPoints } : track;
}

export function setTrackName(track: TrackData, trackName: string): TrackData {
  if (track.track_name === trackName) {
    return track;
  }
  return {
    ...track,
    track_name: trackName,
  };
}

export function patchStartPose(track: TrackData, patch: Partial<Pose3D>): TrackData {
  const nextStartPose = { ...track.start_pose, ...patch };
  const changed = (Object.keys(patch) as Array<keyof Pose3D>).some((key) => nextStartPose[key] !== track.start_pose[key]);
  if (!changed) {
    return track;
  }
  return {
    ...track,
    start_pose: nextStartPose,
  };
}

export function patchCone(track: TrackData, index: number, patch: Partial<Cone>): TrackData {
  const currentCone = track.cones[index];
  if (!currentCone) {
    return track;
  }

  const changed = (Object.keys(patch) as Array<keyof Cone>).some((key) => patch[key] !== currentCone[key]);
  if (!changed) {
    return track;
  }

  return {
    ...track,
    cones: track.cones.map((cone, coneIndex) => (coneIndex === index ? { ...cone, ...patch } : cone)),
  };
}

export function patchMidPoint(track: TrackData, index: number, patch: Partial<Point3D>): TrackData {
  const currentPoint = track.mid_points?.[index];
  if (!currentPoint) {
    return track;
  }

  const changed = (Object.keys(patch) as Array<keyof Point3D>).some((key) => patch[key] !== currentPoint[key]);
  if (!changed) {
    return track;
  }

  return {
    ...track,
    mid_points: (track.mid_points ?? []).map((point, pointIndex) => (pointIndex === index ? { ...point, ...patch } : point)),
  };
}

export function addCone(track: TrackData, patch?: Partial<Cone>): IndexedTrackResult {
  const index = track.cones.length;
  const cone = {
    ...createDefaultCone(index),
    ...patch,
  };
  return {
    index,
    track: {
      ...track,
      cones: [...track.cones, cone],
    },
  };
}

export function addMidPoint(track: TrackData, patch?: Partial<Point3D>): IndexedTrackResult {
  const midPoints = track.mid_points ?? [];
  const index = midPoints.length;
  const point = {
    ...createDefaultMidPoint(),
    ...patch,
  };
  return {
    index,
    track: {
      ...track,
      mid_points: [...midPoints, point],
    },
  };
}

export function moveEntities(track: TrackData, updates: PositionUpdate[]): TrackData {
  let nextTrack = track;

  updates.forEach((update) => {
    if (update.targetId === 'start_pose') {
      nextTrack = patchStartPose(nextTrack, { x: update.x, y: update.y });
      return;
    }

    if (update.targetId.startsWith('cone:')) {
      const index = Number(update.targetId.split(':')[1]);
      nextTrack = patchCone(nextTrack, index, { x: update.x, y: update.y });
      return;
    }

    if (update.targetId.startsWith('mid_point:')) {
      const index = Number(update.targetId.split(':')[1]);
      nextTrack = patchMidPoint(nextTrack, index, { x: update.x, y: update.y });
    }
  });

  return nextTrack;
}

export function removeEntities(track: TrackData, selectedIds: EntityTargetId[]): TrackData {
  const targetIds = selectedIds.filter((item) => item !== 'track' && item !== 'start_pose');
  if (targetIds.length === 0) {
    return track;
  }

  const coneIndexes = new Set(
    targetIds.filter((item): item is `cone:${number}` => item.startsWith('cone:')).map((item) => Number(item.split(':')[1])),
  );
  const midPointIndexes = new Set(
    targetIds.filter((item): item is `mid_point:${number}` => item.startsWith('mid_point:')).map((item) => Number(item.split(':')[1])),
  );

  return {
    ...track,
    cones: track.cones.filter((_, itemIndex) => !coneIndexes.has(itemIndex)),
    mid_points: (track.mid_points ?? []).filter((_, itemIndex) => !midPointIndexes.has(itemIndex)),
  };
}
