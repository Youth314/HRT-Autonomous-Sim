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

export type SegmentType = 'line' | 'arc' | 'bezier';

export interface PathPoint {
  x: number;
  y: number;
  z?: number;
}

export interface PathSegmentBase {
  type: SegmentType;
  point_ids: [string, string, ...string[]];
}

export interface LineSegment extends PathSegmentBase {
  type: 'line';
  point_ids: [string, string];
}

export interface ArcSegment extends PathSegmentBase {
  type: 'arc';
  point_ids: [string, string, string];
}

export interface BezierSegment extends PathSegmentBase {
  type: 'bezier';
  point_ids: [string, string, ...string[]];
}

export type PathSegment = LineSegment | ArcSegment | BezierSegment;

export interface TrackPath {
  points: Record<string, PathPoint>;
  segments: Record<string, PathSegment>;
  order: string[];
}

export interface TrackData {
  track_name: string;
  start_pose: Pose3D;
  cones: Cone[];
  end_point?: Point3D;
  path: TrackPath;
}

export type PathSelectionId = `path_point:${string}` | `path_segment:${string}`;

export type SelectionFilter = 'all' | 'cone' | 'path_point' | 'path_segment';

export type EntityTargetId =
  | 'track'
  | 'start_pose'
  | `cone:${number}`
  | PathSelectionId;

export interface ValidationIssue {
  id: string;
  path: string;
  message: string;
  severity: 'error' | 'warning';
  targetId?: EntityTargetId;
}
