import type { TrackData } from '../types/track';

export async function readTextFile(file: File): Promise<string> {
  return await file.text();
}

export function downloadTrackFile(track: TrackData, fileName: string): void {
  const json = `${JSON.stringify(track, null, 2)}\n`;
  const blob = new Blob([json], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement('a');
  anchor.href = url;
  anchor.download = fileName;
  document.body.appendChild(anchor);
  anchor.click();
  anchor.remove();
  URL.revokeObjectURL(url);
}

export function createJsonFileInput(onPick: (file: File) => void): HTMLInputElement {
  const input = document.createElement('input');
  input.type = 'file';
  input.accept = '.track.json,.json,application/json';
  input.onchange = () => {
    const file = input.files?.[0];
    if (file) {
      onPick(file);
    }
  };
  return input;
}
