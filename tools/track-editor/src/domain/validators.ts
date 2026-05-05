import type {
  Cone,
  ConeColor,
  ConeSize,
  PathPoint,
  PathSegment,
  Point3D,
  Pose3D,
  SegmentType,
  TrackData,
  TrackPath,
  ValidationIssue,
} from '../types/track';

const coneColors: ConeColor[] = ['blue', 'red', 'yellow'];
const coneSizes: ConeSize[] = ['big', 'small'];
const segmentTypes: SegmentType[] = ['line', 'arc', 'bezier'];

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === 'object' && value !== null && !Array.isArray(value);

const isFiniteNumber = (value: unknown): value is number =>
  typeof value === 'number' && Number.isFinite(value);

const validatePoint3D = (
  point: Partial<Point3D> | undefined,
  path: string,
  targetId: ValidationIssue['targetId'],
): ValidationIssue[] => {
  const issues: ValidationIssue[] = [];
  if (!point) {
    issues.push({ id: `${path}-missing`, path, message: '对象不存在。', severity: 'error', targetId });
    return issues;
  }
  (['x', 'y', 'z'] as const).forEach((key) => {
    if (!isFiniteNumber(point[key])) {
      issues.push({
        id: `${path}.${key}`,
        path: `${path}.${key}`,
        message: `${key} 必须是有限数字。`,
        severity: 'error',
        targetId,
      });
    }
  });
  return issues;
};

const validatePathPoint = (
  point: Partial<PathPoint> | undefined,
  path: string,
  targetId: ValidationIssue['targetId'],
): ValidationIssue[] => {
  const issues: ValidationIssue[] = [];
  if (!point) {
    issues.push({ id: `${path}-missing`, path, message: '对象不存在。', severity: 'error', targetId });
    return issues;
  }
  (['x', 'y'] as const).forEach((key) => {
    if (!isFiniteNumber(point[key])) {
      issues.push({
        id: `${path}.${key}`,
        path: `${path}.${key}`,
        message: `${key} 必须是有限数字。`,
        severity: 'error',
        targetId,
      });
    }
  });
  if ('z' in point && !isFiniteNumber(point.z)) {
    issues.push({
      id: `${path}.z`,
      path: `${path}.z`,
      message: 'z 必须是有限数字。',
      severity: 'error',
      targetId,
    });
  }
  return issues;
};

const validatePose3D = (
  pose: Partial<Pose3D> | undefined,
  path: string,
  targetId: ValidationIssue['targetId'],
): ValidationIssue[] => {
  const issues = validatePoint3D(pose, path, targetId);
  (['roll', 'pitch', 'yaw'] as const).forEach((key) => {
    if (!pose || !isFiniteNumber(pose[key])) {
      issues.push({
        id: `${path}.${key}`,
        path: `${path}.${key}`,
        message: `${key} 必须是有限数字。`,
        severity: 'error',
        targetId,
      });
    }
  });
  return issues;
};

const validateCone = (cone: Partial<Cone> | undefined, index: number): ValidationIssue[] => {
  const targetId = `cone:${index}` as const;
  const path = `cones[${index}]`;
  const issues = validatePose3D(cone, path, targetId);

  if (!cone || typeof cone.name !== 'string' || cone.name.trim().length === 0) {
    issues.push({ id: `${path}.name`, path: `${path}.name`, message: 'name 不能为空。', severity: 'error', targetId });
  }
  if (!cone || !coneColors.includes(cone.color as ConeColor)) {
    issues.push({ id: `${path}.color`, path: `${path}.color`, message: 'color 必须是 blue/red/yellow。', severity: 'error', targetId });
  }
  if (!cone || !coneSizes.includes(cone.size as ConeSize)) {
    issues.push({ id: `${path}.size`, path: `${path}.size`, message: 'size 必须是 big/small。', severity: 'error', targetId });
  }

  return issues;
};

const getExpectedPointCountMessage = (segment: Partial<PathSegment>): string | undefined => {
  if (segment.type === 'line' && segment.point_ids?.length !== 2) {
    return 'line segment 必须引用 2 个 path point。';
  }
  if (segment.type === 'arc' && segment.point_ids?.length !== 3) {
    return 'arc segment 必须引用 3 个 path point。';
  }
  if (segment.type === 'bezier' && (!segment.point_ids || segment.point_ids.length < 2)) {
    return 'bezier segment 必须至少引用 2 个 path point。';
  }
  return undefined;
};

const getSegmentEndpoints = (segment: Partial<PathSegment>): { start?: string; end?: string } => ({
  start: segment.point_ids?.[0],
  end: segment.point_ids?.[segment.point_ids.length - 1],
});

const validatePath = (pathValue: unknown): ValidationIssue[] => {
  const issues: ValidationIssue[] = [];
  if (!isRecord(pathValue)) {
    issues.push({ id: 'path-missing', path: 'path', message: 'path 为 Phase 2 必填对象。', severity: 'error', targetId: 'track' });
    return issues;
  }

  const pointsValue = pathValue.points;
  const segmentsValue = pathValue.segments;
  const orderValue = pathValue.order;
  const points = isRecord(pointsValue) ? pointsValue : undefined;
  const segments = isRecord(segmentsValue) ? segmentsValue : undefined;
  const order = Array.isArray(orderValue) ? orderValue : undefined;

  if ('closed' in pathValue) {
    issues.push({ id: 'path.closed', path: 'path.closed', message: 'closed 不应存储，需由 path.order 端点推导。', severity: 'error', targetId: 'track' });
  }

  if (!points) {
    issues.push({ id: 'path.points-type', path: 'path.points', message: 'path.points 必须是对象。', severity: 'error', targetId: 'track' });
  } else if (Object.keys(points).length === 0) {
    issues.push({ id: 'path.points-empty', path: 'path.points', message: 'path.points 至少需要 1 个 point。', severity: 'error', targetId: 'track' });
  } else {
    Object.entries(points).forEach(([pointId, point]) => {
      const targetId = `path_point:${pointId}` as const;
      if (pointId.trim().length === 0) {
        issues.push({ id: 'path.points.empty-id', path: 'path.points', message: 'path point id 不能为空。', severity: 'error', targetId });
      }
      if (!isRecord(point)) {
        issues.push({ id: `path.points.${pointId}`, path: `path.points.${pointId}`, message: 'path point 必须是对象。', severity: 'error', targetId });
        return;
      }
      issues.push(...validatePathPoint(point, `path.points.${pointId}`, targetId));
    });
  }

  if (!segments) {
    issues.push({ id: 'path.segments-type', path: 'path.segments', message: 'path.segments 必须是对象。', severity: 'error', targetId: 'track' });
  } else if (Object.keys(segments).length === 0) {
    issues.push({ id: 'path.segments-empty', path: 'path.segments', message: 'path.segments 至少需要 1 个 segment。', severity: 'error', targetId: 'track' });
  } else {
    Object.entries(segments).forEach(([segmentId, segment]) => {
      const targetId = `path_segment:${segmentId}` as const;
      const segmentPath = `path.segments.${segmentId}`;
      if (segmentId.trim().length === 0) {
        issues.push({ id: 'path.segments.empty-id', path: 'path.segments', message: 'path segment id 不能为空。', severity: 'error', targetId });
      }
      if (!isRecord(segment)) {
        issues.push({ id: segmentPath, path: segmentPath, message: 'path segment 必须是对象。', severity: 'error', targetId });
        return;
      }

      const typedSegment = segment as Partial<PathSegment>;
      if (!segmentTypes.includes(typedSegment.type as SegmentType)) {
        issues.push({ id: `${segmentPath}.type`, path: `${segmentPath}.type`, message: 'type 必须是 line/arc/bezier。', severity: 'error', targetId });
      }

      if (!Array.isArray(typedSegment.point_ids)) {
        issues.push({ id: `${segmentPath}.point_ids`, path: `${segmentPath}.point_ids`, message: 'point_ids 必须是数组。', severity: 'error', targetId });
        return;
      }

      const countMessage = getExpectedPointCountMessage(typedSegment);
      if (countMessage) {
        issues.push({ id: `${segmentPath}.point_ids.count`, path: `${segmentPath}.point_ids`, message: countMessage, severity: 'error', targetId });
      }

      typedSegment.point_ids.forEach((pointId, index) => {
        const pointPath = `${segmentPath}.point_ids[${index}]`;
        if (typeof pointId !== 'string' || pointId.trim().length === 0) {
          issues.push({ id: pointPath, path: pointPath, message: 'point id 必须是非空字符串。', severity: 'error', targetId });
          return;
        }
        if (points && !(pointId in points)) {
          issues.push({
            id: `${pointPath}.missing`,
            path: pointPath,
            message: `point_ids 引用了不存在的 path point：${pointId}。`,
            severity: 'error',
            targetId,
          });
        }
      });
    });
  }

  if (!order) {
    issues.push({ id: 'path.order-type', path: 'path.order', message: 'path.order 必须是数组。', severity: 'error', targetId: 'track' });
    return issues;
  }
  if (order.length === 0) {
    issues.push({ id: 'path.order-empty', path: 'path.order', message: 'path.order 至少需要 1 个 segment。', severity: 'error', targetId: 'track' });
  }

  const seenOrderIds = new Set<string>();
  order.forEach((segmentId, index) => {
    const orderPath = `path.order[${index}]`;
    if (typeof segmentId !== 'string' || segmentId.trim().length === 0) {
      issues.push({ id: orderPath, path: orderPath, message: 'segment id 必须是非空字符串。', severity: 'error', targetId: 'track' });
      return;
    }
    if (seenOrderIds.has(segmentId)) {
      issues.push({ id: `${orderPath}.duplicate`, path: orderPath, message: `path.order 重复引用 segment：${segmentId}。`, severity: 'error', targetId: `path_segment:${segmentId}` });
    }
    seenOrderIds.add(segmentId);
    if (segments && !(segmentId in segments)) {
      issues.push({ id: `${orderPath}.missing`, path: orderPath, message: `path.order 引用了不存在的 segment：${segmentId}。`, severity: 'error', targetId: 'track' });
    }
  });

  if (!segments) {
    return issues;
  }

  order.forEach((segmentId, index) => {
    const nextSegmentId = order[index + 1];
    if (typeof segmentId !== 'string' || typeof nextSegmentId !== 'string') {
      return;
    }
    const segment = segments[segmentId];
    const nextSegment = segments[nextSegmentId];
    if (!isRecord(segment) || !isRecord(nextSegment)) {
      return;
    }
    const currentEndpoints = getSegmentEndpoints(segment as Partial<PathSegment>);
    const nextEndpoints = getSegmentEndpoints(nextSegment as Partial<PathSegment>);
    if (currentEndpoints.end && nextEndpoints.start && currentEndpoints.end !== nextEndpoints.start) {
      issues.push({
        id: `path.order[${index + 1}].disconnected`,
        path: `path.order[${index + 1}]`,
        message: `相邻 segment 不连通：${segmentId} 结束于 ${currentEndpoints.end}，但 ${nextSegmentId} 起始于 ${nextEndpoints.start}。`,
        severity: 'error',
        targetId: `path_segment:${nextSegmentId}`,
      });
    }
  });

  return issues;
};

export const validateTrack = (track: TrackData): ValidationIssue[] => {
  const issues: ValidationIssue[] = [];
  if (track.track_name.trim().length === 0) {
    issues.push({
      id: 'track_name',
      path: 'track_name',
      message: 'track_name 不能为空。',
      severity: 'error',
      targetId: 'track',
    });
  }

  issues.push(...validatePose3D(track.start_pose, 'start_pose', 'start_pose'));

  if (!Array.isArray(track.cones)) {
    issues.push({ id: 'cones-type', path: 'cones', message: 'cones 必须是数组。', severity: 'error', targetId: 'track' });
  } else {
    if (track.cones.length === 0) {
      issues.push({ id: 'cones-empty', path: 'cones', message: '至少需要 1 个 cone。', severity: 'warning', targetId: 'track' });
    }
    track.cones.forEach((cone, index) => issues.push(...validateCone(cone, index)));
  }

  if (track.end_point) {
    issues.push(...validatePathPoint(track.end_point, 'end_point', 'track'));
  }

  issues.push(...validatePath(track.path));

  return issues;
};

const asNumber = (value: unknown, fallback = 0): number =>
  typeof value === 'number' && Number.isFinite(value) ? value : fallback;

const asString = (value: unknown, fallback: string): string =>
  typeof value === 'string' && value.trim().length > 0 ? value : fallback;

const coerceOptionalPathPoint = (value: unknown): TrackData['end_point'] | undefined => {
  if (!isRecord(value)) {
    return undefined;
  }
  return { ...value } as unknown as TrackData['end_point'];
};

const coercePathData = (value: unknown): TrackPath => {
  if (!isRecord(value)) {
    return value as TrackPath;
  }

  const points = isRecord(value.points)
    ? Object.fromEntries(Object.entries(value.points).map(([pointId, point]) => [pointId, isRecord(point) ? { ...point } : point]))
    : value.points;
  const segments = isRecord(value.segments)
    ? Object.fromEntries(
        Object.entries(value.segments).map(([segmentId, segment]) => [
          segmentId,
          isRecord(segment)
            ? {
                ...segment,
                point_ids: Array.isArray(segment.point_ids) ? [...segment.point_ids] : segment.point_ids,
              }
            : segment,
        ]),
      )
    : value.segments;
  const order = Array.isArray(value.order) ? [...value.order] : value.order;

  return {
    points: points as TrackPath['points'],
    segments: segments as TrackPath['segments'],
    order: order as TrackPath['order'],
  };
};

export const coerceTrackData = (input: unknown): TrackData => {
  const track = typeof input === 'object' && input !== null ? (input as Record<string, unknown>) : {};
  if (track.path === undefined) {
    throw new Error('Phase 2 track data is missing required top-level path. Old mid_points-only files are not supported.');
  }

  const startPose = (track.start_pose as Record<string, unknown> | undefined) ?? {};
  const cones = Array.isArray(track.cones) ? track.cones : [];
  const coercedTrack: TrackData = {
    track_name: asString(track.track_name, 'untitled_track'),
    start_pose: {
      x: asNumber(startPose.x),
      y: asNumber(startPose.y),
      z: asNumber(startPose.z, 0.24),
      roll: asNumber(startPose.roll),
      pitch: asNumber(startPose.pitch),
      yaw: asNumber(startPose.yaw),
    },
    cones: cones.map((cone, index) => {
      const item = typeof cone === 'object' && cone !== null ? (cone as Record<string, unknown>) : {};
      return {
        name: asString(item.name, `cone_${String(index + 1).padStart(3, '0')}`),
        color: coneColors.includes(item.color as ConeColor) ? (item.color as ConeColor) : 'blue',
        size: coneSizes.includes(item.size as ConeSize) ? (item.size as ConeSize) : 'small',
        x: asNumber(item.x),
        y: asNumber(item.y),
        z: asNumber(item.z),
        roll: asNumber(item.roll),
        pitch: asNumber(item.pitch),
        yaw: asNumber(item.yaw),
      };
    }),
    path: coercePathData(track.path),
  };

  const endPoint = coerceOptionalPathPoint(track.end_point);
  if (endPoint) {
    coercedTrack.end_point = endPoint;
  }

  return coercedTrack;
};
