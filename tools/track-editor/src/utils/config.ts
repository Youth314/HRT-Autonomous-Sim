import type { EditorConfig } from '../config/types';

const emptyConfig: EditorConfig = {
  appTitle: 'Track Editor',
  inputDir: '',
  outputDir: '',
  schemaPath: '',
  defaultTrackId: undefined,
  trackOptions: [],
  notes: [],
};

async function tryFetchJson<T>(url: string): Promise<T | null> {
  try {
    const response = await fetch(url, { cache: 'no-store' });
    if (!response.ok) {
      return null;
    }
    return (await response.json()) as T;
  } catch {
    return null;
  }
}

export function mergeConfig(base: EditorConfig, override: Partial<EditorConfig>): EditorConfig {
  return {
    ...base,
    ...override,
    trackOptions: override.trackOptions ?? base.trackOptions,
    notes: override.notes ?? base.notes,
  };
}

export async function loadEditorConfig(): Promise<EditorConfig> {
  const defaultConfig = await tryFetchJson<EditorConfig>('/config/default.json');
  const projectConfig = await tryFetchJson<Partial<EditorConfig>>('/project-config.json');

  return mergeConfig(defaultConfig ?? emptyConfig, projectConfig ?? {});
}
