import type { TrackData } from '../types/track';

export interface TrackOption {
  id: string;
  label: string;
  relativePath?: string;
  description?: string;
  embeddedTrack?: TrackData;
}

export interface EditorConfig {
  appTitle: string;
  inputDir: string;
  outputDir: string;
  schemaPath: string;
  defaultTrackId?: string;
  trackOptions: TrackOption[];
  notes: string[];
}
