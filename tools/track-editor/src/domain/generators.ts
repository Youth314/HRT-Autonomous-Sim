import type { ConeColor, ConeSize, Point3D, TrackData } from '../types/track';
import { createEmptyTrack } from './defaults';
import { addCone, addPathPoint, patchStartPose, setTrackName } from './operations';

export interface StraightTrackParams {
  trackName: string;
  length: number;
  laneWidth: number;
  coneSpacing: number;
  startX?: number;
  startY?: number;
  startYaw?: number;
  leftColor?: ConeColor;
  rightColor?: ConeColor;
  coneSize?: ConeSize;
  includePathPoints?: boolean;
}

export interface CircleTrackParams {
  trackName: string;
  radius: number;
  laneWidth: number;
  coneSpacing: number;
  centerX?: number;
  centerY?: number;
  startAngleRad?: number;
  leftColor?: ConeColor;
  rightColor?: ConeColor;
  coneSize?: ConeSize;
  includePathPoints?: boolean;
}

function sanitizePositive(value: number, fallback: number): number {
  return Number.isFinite(value) && value > 0 ? value : fallback;
}

function pushPathPoint(track: TrackData, point: Point3D): TrackData {
  return addPathPoint(track, { x: point.x, y: point.y, z: point.z }).track;
}

export function generateStraightTrack(params: StraightTrackParams): TrackData {
  const length = sanitizePositive(params.length, 20);
  const laneWidth = sanitizePositive(params.laneWidth, 3);
  const coneSpacing = sanitizePositive(params.coneSpacing, 3);
  const startX = params.startX ?? 0;
  const startY = params.startY ?? 0;
  const startYaw = params.startYaw ?? 0;
  const leftColor = params.leftColor ?? 'red';
  const rightColor = params.rightColor ?? 'blue';
  const coneSize = params.coneSize ?? 'small';
  const includePathPoints = params.includePathPoints ?? true;

  let track = createEmptyTrack();
  track = setTrackName(track, params.trackName);
  track = patchStartPose(track, { x: startX, y: startY, yaw: startYaw });

  const sampleCount = Math.max(2, Math.floor(length / coneSpacing) + 1);
  const halfWidth = laneWidth * 0.5;

  for (let i = 0; i < sampleCount; i += 1) {
    const x = startX + i * coneSpacing;
    track = addCone(track, {
      name: `cone_L_${String(i + 1).padStart(3, '0')}`,
      color: leftColor,
      size: coneSize,
      x,
      y: startY + halfWidth,
    }).track;
    track = addCone(track, {
      name: `cone_R_${String(i + 1).padStart(3, '0')}`,
      color: rightColor,
      size: coneSize,
      x,
      y: startY - halfWidth,
    }).track;

    if (includePathPoints) {
      track = pushPathPoint(track, { x, y: startY, z: 0 });
    }
  }

  return track;
}

export function generateCircleTrack(params: CircleTrackParams): TrackData {
  const radius = sanitizePositive(params.radius, 10);
  const laneWidth = sanitizePositive(params.laneWidth, 3);
  const coneSpacing = sanitizePositive(params.coneSpacing, 2.5);
  const centerX = params.centerX ?? 0;
  const centerY = params.centerY ?? 0;
  const startAngle = params.startAngleRad ?? 0;
  const leftColor = params.leftColor ?? 'red';
  const rightColor = params.rightColor ?? 'blue';
  const coneSize = params.coneSize ?? 'small';
  const includePathPoints = params.includePathPoints ?? true;

  let track = createEmptyTrack();
  track = setTrackName(track, params.trackName);
  track = patchStartPose(track, {
    x: centerX + Math.cos(startAngle) * radius,
    y: centerY + Math.sin(startAngle) * radius,
    yaw: startAngle + Math.PI * 0.5,
  });

  const circumference = Math.PI * 2 * radius;
  const sampleCount = Math.max(8, Math.floor(circumference / coneSpacing));
  const halfWidth = laneWidth * 0.5;

  for (let i = 0; i < sampleCount; i += 1) {
    const theta = startAngle + (Math.PI * 2 * i) / sampleCount;
    const cosTheta = Math.cos(theta);
    const sinTheta = Math.sin(theta);

    track = addCone(track, {
      name: `cone_outer_${String(i + 1).padStart(3, '0')}`,
      color: leftColor,
      size: coneSize,
      x: centerX + cosTheta * (radius + halfWidth),
      y: centerY + sinTheta * (radius + halfWidth),
      yaw: theta,
    }).track;
    track = addCone(track, {
      name: `cone_inner_${String(i + 1).padStart(3, '0')}`,
      color: rightColor,
      size: coneSize,
      x: centerX + cosTheta * (radius - halfWidth),
      y: centerY + sinTheta * (radius - halfWidth),
      yaw: theta,
    }).track;

    if (includePathPoints) {
      track = pushPathPoint(track, {
        x: centerX + cosTheta * radius,
        y: centerY + sinTheta * radius,
        z: 0,
      });
    }
  }

  return track;
}
