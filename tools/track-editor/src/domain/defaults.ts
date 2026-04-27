import type { Cone, Point3D, TrackData } from '../types/track';

export const createDefaultCone = (index: number): Cone => ({
  name: `cone_${String(index + 1).padStart(3, '0')}`,
  color: 'blue',
  size: 'small',
  x: 0,
  y: 0,
  z: 0,
  roll: 0,
  pitch: 0,
  yaw: 0,
});

export const createDefaultMidPoint = (): Point3D => ({
  x: 0,
  y: 0,
  z: 0,
});

export const createEmptyTrack = (): TrackData => ({
  track_name: 'untitled_track',
  start_pose: {
    x: 0,
    y: 0,
    z: 0.24,
    roll: 0,
    pitch: 0,
    yaw: 0,
  },
  cones: [],
  mid_points: [],
});
