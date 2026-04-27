import type { Cone, ConeColor, ConeSize, Point3D, Pose3D, TrackData, ValidationIssue } from '../types/track';

const coneColors: ConeColor[] = ['blue', 'red', 'yellow'];
const coneSizes: ConeSize[] = ['big', 'small'];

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
    return issues;
  }

  if (track.cones.length === 0) {
    issues.push({ id: 'cones-empty', path: 'cones', message: '至少需要 1 个 cone。', severity: 'warning', targetId: 'track' });
  }

  track.cones.forEach((cone, index) => issues.push(...validateCone(cone, index)));

  if (track.mid_points && !Array.isArray(track.mid_points)) {
    issues.push({ id: 'mid-points-type', path: 'mid_points', message: 'mid_points 必须是数组。', severity: 'error', targetId: 'track' });
  } else {
    track.mid_points?.forEach((point, index) => {
      issues.push(...validatePoint3D(point, `mid_points[${index}]`, `mid_point:${index}`));
    });
  }

  return issues;
};

const asNumber = (value: unknown, fallback = 0): number =>
  typeof value === 'number' && Number.isFinite(value) ? value : fallback;

const asString = (value: unknown, fallback: string): string =>
  typeof value === 'string' && value.trim().length > 0 ? value : fallback;

export const coerceTrackData = (input: unknown): TrackData => {
  const track = typeof input === 'object' && input !== null ? (input as Record<string, unknown>) : {};
  const startPose = (track.start_pose as Record<string, unknown> | undefined) ?? {};
  const cones = Array.isArray(track.cones) ? track.cones : [];
  const midPoints = Array.isArray(track.mid_points) ? track.mid_points : [];

  return {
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
    mid_points: midPoints.map((point) => {
      const item = typeof point === 'object' && point !== null ? (point as Record<string, unknown>) : {};
      return {
        x: asNumber(item.x),
        y: asNumber(item.y),
        z: asNumber(item.z),
      };
    }),
  };
};
