export type ConeColor = 'blue' | 'red' | 'yellow';
export type ConeSize = 'big' | 'small';

export interface Point3D {
  x: number;
  y: number;
  z: number;
}

export interface Pose3D extends Point3D {
  roll: number;
  pitch: number;
  yaw: number;
}

export interface Cone extends Pose3D {
  name: string;
  color: ConeColor;
  size: ConeSize;
}

export interface TrackData {
  track_name: string;
  start_pose: Pose3D;
  cones: Cone[];
  mid_points?: Point3D[];
}

export type SelectionFilter = 'all' | 'cone' | 'mid_point';

export type EntityTargetId = 'track' | 'start_pose' | `cone:${number}` | `mid_point:${number}`;

export interface ValidationIssue {
  id: string;
  path: string;
  message: string;
  severity: 'error' | 'warning';
  targetId?: EntityTargetId;
}
