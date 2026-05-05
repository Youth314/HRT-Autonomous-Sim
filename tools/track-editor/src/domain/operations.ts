import type { Cone, EntityTargetId, PathPoint, PathSegment, Pose3D, SegmentType, TrackData } from '../types/track';
import { createDefaultCone, createDefaultPathPoint } from './defaults';
import { validateSegmentPointCount } from './segments';

export interface IndexedTrackResult {
  track: TrackData;
  index: number;
}

export interface PathPointTrackResult {
  track: TrackData;
  pointId: string;
}

export interface AddPathSegmentResult {
  track: TrackData;
  segmentId?: string;
  added: boolean;
  reason?: 'invalid-point-count' | 'missing-point';
}

export interface RemovePathPointResult {
  track: TrackData;
  removed: boolean;
  reason?: 'point-not-found' | 'point-referenced';
  referencingSegmentIds: string[];
}

export interface PositionUpdate {
  targetId: 'start_pose' | `cone:${number}` | `path_point:${string}`;
  x: number;
  y: number;
}

export interface RotateSelectionParams {
  selectedIds: EntityTargetId[];
  angleRad: number;
  origin?: { x: number; y: number };
}

export interface ClipboardPathPoint {
  id: string;
  point: PathPoint;
}

export interface ClipboardPathSegment {
  id: string;
  segment: PathSegment;
}

export interface ClipboardSnapshot {
  cones: Cone[];
  pathPoints: ClipboardPathPoint[];
  pathSegments: ClipboardPathSegment[];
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

export type PathOrderMoveTarget = 'up' | 'down' | 'start' | 'end' | number;

type RotatableTargetId = 'start_pose' | `cone:${number}` | `path_point:${string}` | `path_segment:${string}`;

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

function copyPathPoint(point: PathPoint): PathPoint {
  return point.z === undefined ? { x: point.x, y: point.y } : { x: point.x, y: point.y, z: point.z };
}

function copyPathSegment(segment: PathSegment): PathSegment {
  if (segment.type === 'line') {
    return { type: segment.type, point_ids: [segment.point_ids[0], segment.point_ids[1]] };
  }
  if (segment.type === 'arc') {
    return { type: segment.type, point_ids: [segment.point_ids[0], segment.point_ids[1], segment.point_ids[2]] };
  }
  return { type: segment.type, point_ids: [segment.point_ids[0], segment.point_ids[1], ...segment.point_ids.slice(2)] };
}

function generateSequentialId(existingIds: Iterable<string>, prefix: 'point' | 'segment'): string {
  const existing = new Set(existingIds);
  let index = 1;
  let candidate = `${prefix}_${String(index).padStart(3, '0')}`;
  while (existing.has(candidate)) {
    index += 1;
    candidate = `${prefix}_${String(index).padStart(3, '0')}`;
  }
  return candidate;
}

function hasSamePatchValue<T extends object>(current: T, patch: Partial<T>): boolean {
  return !(Object.keys(patch) as Array<keyof T>).some((key) => patch[key] !== current[key]);
}

function segmentReferencesPoint(segment: PathSegment, pointId: string): boolean {
  return segment.point_ids.includes(pointId);
}

function createPathSegment(type: SegmentType, pointIds: readonly string[]): PathSegment | undefined {
  const ids = [...pointIds];
  const pointCount = validateSegmentPointCount(type, ids.length);
  if (!pointCount.valid) {
    return undefined;
  }

  if (type === 'line') {
    return { type, point_ids: [ids[0], ids[1]] };
  }

  if (type === 'arc') {
    return { type, point_ids: [ids[0], ids[1], ids[2]] };
  }

  return { type, point_ids: [ids[0], ids[1], ...ids.slice(2)] };
}

function getMinimumPointCount(type: SegmentType): number {
  return type === 'arc' ? 3 : 2;
}

function pathPointIdsForSelection(track: TrackData, selectedIds: Iterable<EntityTargetId>): Set<string> {
  const pointIds = new Set<string>();
  for (const targetId of selectedIds) {
    if (targetId.startsWith('path_point:')) {
      pointIds.add(targetId.slice('path_point:'.length));
      continue;
    }

    if (targetId.startsWith('path_segment:')) {
      const segmentId = targetId.slice('path_segment:'.length);
      const segment = track.path.segments[segmentId];
      segment?.point_ids.forEach((pointId) => pointIds.add(pointId));
    }
  }
  return pointIds;
}

function collectSelectedWorldPoints(track: TrackData, selectedIds: EntityTargetId[]): Array<{ targetId: RotatableTargetId; x: number; y: number }> {
  const selectedPathPointIds = pathPointIdsForSelection(track, selectedIds);
  const selectedPoints: Array<{ targetId: RotatableTargetId; x: number; y: number }> = [];

  selectedIds.forEach((targetId) => {
    if (targetId === 'track') {
      return;
    }
    if (targetId === 'start_pose') {
      selectedPoints.push({ targetId, x: track.start_pose.x, y: track.start_pose.y });
      return;
    }
    if (targetId.startsWith('cone:')) {
      const index = Number(targetId.split(':')[1]);
      const cone = track.cones[index];
      if (cone) {
        selectedPoints.push({ targetId, x: cone.x, y: cone.y });
      }
    }
  });

  selectedPathPointIds.forEach((pointId) => {
    const point = track.path.points[pointId];
    if (point) {
      selectedPoints.push({ targetId: `path_point:${pointId}`, x: point.x, y: point.y });
    }
  });

  return selectedPoints;
}

export function cloneTrackData(track: TrackData): TrackData {
  return {
    ...track,
    start_pose: { ...track.start_pose },
    cones: track.cones.map((cone) => ({ ...cone })),
    end_point: track.end_point ? { ...track.end_point } : undefined,
    path: {
      points: Object.fromEntries(Object.entries(track.path.points).map(([pointId, point]) => [pointId, copyPathPoint(point)])),
      segments: Object.fromEntries(Object.entries(track.path.segments).map(([segmentId, segment]) => [segmentId, copyPathSegment(segment)])),
      order: [...track.path.order],
    },
  };
}

export function copyEntities(track: TrackData, selectedIds: EntityTargetId[]): ClipboardSnapshot | null {
  const coneIndexes = selectedIds
    .filter((item): item is `cone:${number}` => item.startsWith('cone:'))
    .map((item) => Number(item.split(':')[1]));
  const selectedSegmentIds = new Set(selectedIds.filter((item): item is `path_segment:${string}` => item.startsWith('path_segment:')).map((item) => item.slice('path_segment:'.length)));
  const selectedPointIds = pathPointIdsForSelection(track, selectedIds);

  const cones = coneIndexes
    .map((index) => track.cones[index])
    .filter((cone): cone is Cone => Boolean(cone))
    .map((cone) => ({ ...cone }));

  const pathPoints = [...selectedPointIds]
    .map((pointId): ClipboardPathPoint | undefined => {
      const point = track.path.points[pointId];
      return point ? { id: pointId, point: copyPathPoint(point) } : undefined;
    })
    .filter((point): point is ClipboardPathPoint => Boolean(point));

  const orderedSegmentIds = [
    ...track.path.order.filter((segmentId) => selectedSegmentIds.has(segmentId)),
    ...[...selectedSegmentIds].filter((segmentId) => !track.path.order.includes(segmentId)),
  ];
  const pathSegments = orderedSegmentIds
    .map((segmentId): ClipboardPathSegment | undefined => {
      const segment = track.path.segments[segmentId];
      return segment ? { id: segmentId, segment: copyPathSegment(segment) } : undefined;
    })
    .filter((segment): segment is ClipboardPathSegment => Boolean(segment));

  if (cones.length === 0 && pathPoints.length === 0 && pathSegments.length === 0) {
    return null;
  }

  return {
    cones,
    pathPoints,
    pathSegments,
  };
}

export function pasteClipboard(track: TrackData, params: PasteClipboardParams): PasteClipboardResult {
  const { clipboard } = params;
  const offsetX = params.offsetX ?? 1;
  const offsetY = params.offsetY ?? -1;

  let nextTrack = track;
  const selectedIds: EntityTargetId[] = [];
  const pointIdMap = new Map<string, string>();

  clipboard.cones.forEach((cone) => {
    const result = addCone(nextTrack, {
      ...cone,
      x: cone.x + offsetX,
      y: cone.y + offsetY,
    });
    nextTrack = result.track;
    selectedIds.push(`cone:${result.index}`);
  });

  clipboard.pathPoints.forEach(({ id, point }) => {
    const result = addPathPoint(nextTrack, {
      ...point,
      x: point.x + offsetX,
      y: point.y + offsetY,
    });
    nextTrack = result.track;
    pointIdMap.set(id, result.pointId);
    selectedIds.push(`path_point:${result.pointId}`);
  });

  clipboard.pathSegments.forEach(({ segment }) => {
    const remappedPointIds = segment.point_ids.map((pointId) => pointIdMap.get(pointId)).filter((pointId): pointId is string => Boolean(pointId));
    if (remappedPointIds.length !== segment.point_ids.length) {
      return;
    }

    const result = addPathSegment(nextTrack, segment.type, remappedPointIds);
    nextTrack = result.track;
    if (result.segmentId) {
      selectedIds.push(`path_segment:${result.segmentId}`);
    }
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
  const selectedPathPointIds = pathPointIdsForSelection(track, selectedIds);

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
    path: {
      ...track.path,
      points: Object.fromEntries(
        Object.entries(track.path.points).map(([pointId, point]) => {
          if (!selectedPathPointIds.has(pointId)) {
            return [pointId, point];
          }
          return [pointId, { ...point, ...rotateXY(point.x, point.y, angleRad, origin) }];
        }),
      ),
    },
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

export function batchPatchPathPoints(track: TrackData, pointIds: string[], patch: Partial<PathPoint>): TrackData {
  if (pointIds.length === 0) {
    return track;
  }
  const targetPointIds = new Set(pointIds);
  let changed = false;
  const points = Object.fromEntries(
    Object.entries(track.path.points).map(([pointId, point]) => {
      if (!targetPointIds.has(pointId)) {
        return [pointId, point];
      }
      const nextPoint = { ...point, ...patch };
      const currentChanged = (Object.keys(patch) as Array<keyof PathPoint>).some((key) => nextPoint[key] !== point[key]);
      changed ||= currentChanged;
      return [pointId, currentChanged ? nextPoint : point];
    }),
  );
  return changed ? { ...track, path: { ...track.path, points } } : track;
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
  if (!currentCone || hasSamePatchValue(currentCone, patch)) {
    return track;
  }

  return {
    ...track,
    cones: track.cones.map((cone, coneIndex) => (coneIndex === index ? { ...cone, ...patch } : cone)),
  };
}

export function patchPathPoint(track: TrackData, pointId: string, patch: Partial<PathPoint>): TrackData {
  const currentPoint = track.path.points[pointId];
  if (!currentPoint || hasSamePatchValue(currentPoint, patch)) {
    return track;
  }

  return {
    ...track,
    path: {
      ...track.path,
      points: {
        ...track.path.points,
        [pointId]: { ...currentPoint, ...patch },
      },
    },
  };
}

export function renamePathPoint(track: TrackData, oldId: string, newId: string): TrackData {
  if (oldId === newId || newId.length === 0 || !track.path.points[oldId] || track.path.points[newId]) {
    return track;
  }

  const points = Object.fromEntries(Object.entries(track.path.points).map(([pointId, point]) => [pointId === oldId ? newId : pointId, point]));
  const segments = Object.fromEntries(
    Object.entries(track.path.segments).map(([segmentId, segment]) => {
      const pointIds = segment.point_ids.map((pointId) => (pointId === oldId ? newId : pointId));
      return [segmentId, createPathSegment(segment.type, pointIds) ?? segment];
    }),
  );

  return {
    ...track,
    path: {
      ...track.path,
      points,
      segments,
    },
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

export function addPathPoint(track: TrackData, point?: Partial<PathPoint>): PathPointTrackResult {
  const pointId = generateSequentialId(Object.keys(track.path.points), 'point');
  const nextPoint = {
    ...createDefaultPathPoint(),
    ...point,
  };

  return {
    pointId,
    track: {
      ...track,
      path: {
        ...track.path,
        points: {
          ...track.path.points,
          [pointId]: nextPoint,
        },
      },
    },
  };
}

export function removePathPoint(track: TrackData, pointId: string): RemovePathPointResult {
  if (!track.path.points[pointId]) {
    return { track, removed: false, reason: 'point-not-found', referencingSegmentIds: [] };
  }

  const referencingSegmentIds = Object.entries(track.path.segments)
    .filter(([, segment]) => segmentReferencesPoint(segment, pointId))
    .map(([segmentId]) => segmentId);
  if (referencingSegmentIds.length > 0) {
    return { track, removed: false, reason: 'point-referenced', referencingSegmentIds };
  }

  const { [pointId]: _removedPoint, ...points } = track.path.points;
  return {
    track: {
      ...track,
      path: {
        ...track.path,
        points,
      },
    },
    removed: true,
    referencingSegmentIds: [],
  };
}

export function patchPathSegment(track: TrackData, segmentId: string, patch: Partial<PathSegment>): TrackData {
  const currentSegment = track.path.segments[segmentId];
  if (!currentSegment) {
    return track;
  }

  const nextType = patch.type ?? currentSegment.type;
  const nextPointIds = patch.point_ids ?? currentSegment.point_ids;
  if (nextPointIds.some((pointId) => !track.path.points[pointId])) {
    return track;
  }

  const nextSegment = createPathSegment(nextType, nextPointIds);
  if (!nextSegment) {
    return track;
  }

  const changed = nextSegment.type !== currentSegment.type || nextSegment.point_ids.length !== currentSegment.point_ids.length || nextSegment.point_ids.some((pointId, index) => pointId !== currentSegment.point_ids[index]);
  if (!changed) {
    return track;
  }

  return {
    ...track,
    path: {
      ...track.path,
      segments: {
        ...track.path.segments,
        [segmentId]: nextSegment,
      },
    },
  };
}

export function addPathSegment(track: TrackData, type: SegmentType, pointIds?: readonly string[]): AddPathSegmentResult {
  let nextTrack = track;
  let segmentPointIds = pointIds ? [...pointIds] : [];

  if (segmentPointIds.length === 0) {
    const count = getMinimumPointCount(type);
    for (let index = 0; index < count; index += 1) {
      const result = addPathPoint(nextTrack);
      nextTrack = result.track;
      segmentPointIds.push(result.pointId);
    }
  }

  if (segmentPointIds.some((pointId) => !nextTrack.path.points[pointId])) {
    return { track, added: false, reason: 'missing-point' };
  }

  const segment = createPathSegment(type, segmentPointIds);
  if (!segment) {
    return { track, added: false, reason: 'invalid-point-count' };
  }

  const segmentId = generateSequentialId(Object.keys(nextTrack.path.segments), 'segment');
  return {
    track: {
      ...nextTrack,
      path: {
        ...nextTrack.path,
        segments: {
          ...nextTrack.path.segments,
          [segmentId]: segment,
        },
        order: [...nextTrack.path.order, segmentId],
      },
    },
    segmentId,
    added: true,
  };
}

export function removePathSegment(track: TrackData, segmentId: string): TrackData {
  if (!track.path.segments[segmentId]) {
    return track;
  }

  const { [segmentId]: _removedSegment, ...segments } = track.path.segments;
  return {
    ...track,
    path: {
      ...track.path,
      segments,
      order: track.path.order.filter((orderedSegmentId) => orderedSegmentId !== segmentId),
    },
  };
}

export function movePathOrder(track: TrackData, segmentId: string, target: PathOrderMoveTarget): TrackData {
  const currentIndex = track.path.order.indexOf(segmentId);
  if (currentIndex < 0) {
    return track;
  }

  const withoutSegment = track.path.order.filter((orderedSegmentId) => orderedSegmentId !== segmentId);
  let targetIndex: number;
  if (target === 'up') {
    targetIndex = currentIndex - 1;
  } else if (target === 'down') {
    targetIndex = currentIndex + 1;
  } else if (target === 'start') {
    targetIndex = 0;
  } else if (target === 'end') {
    targetIndex = withoutSegment.length;
  } else {
    targetIndex = target;
  }

  const clampedIndex = Math.max(0, Math.min(withoutSegment.length, targetIndex));
  if (clampedIndex === currentIndex) {
    return track;
  }

  const order = [...withoutSegment.slice(0, clampedIndex), segmentId, ...withoutSegment.slice(clampedIndex)];
  return {
    ...track,
    path: {
      ...track.path,
      order,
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

    if (update.targetId.startsWith('path_point:')) {
      const pointId = update.targetId.slice('path_point:'.length);
      nextTrack = patchPathPoint(nextTrack, pointId, { x: update.x, y: update.y });
    }
  });

  return nextTrack;
}

export function removeEntities(track: TrackData, selectedIds: EntityTargetId[]): TrackData {
  const targetIds = selectedIds.filter((item) => item !== 'track' && item !== 'start_pose');
  if (targetIds.length === 0) {
    return track;
  }

  const coneIndexes = new Set(targetIds.filter((item): item is `cone:${number}` => item.startsWith('cone:')).map((item) => Number(item.split(':')[1])));
  const segmentIds = targetIds.filter((item): item is `path_segment:${string}` => item.startsWith('path_segment:')).map((item) => item.slice('path_segment:'.length));
  const pointIds = targetIds.filter((item): item is `path_point:${string}` => item.startsWith('path_point:')).map((item) => item.slice('path_point:'.length));

  let nextTrack: TrackData = {
    ...track,
    cones: track.cones.filter((_, itemIndex) => !coneIndexes.has(itemIndex)),
  };

  segmentIds.forEach((segmentId) => {
    nextTrack = removePathSegment(nextTrack, segmentId);
  });

  pointIds.forEach((pointId) => {
    nextTrack = removePathPoint(nextTrack, pointId).track;
  });

  return nextTrack;
}
