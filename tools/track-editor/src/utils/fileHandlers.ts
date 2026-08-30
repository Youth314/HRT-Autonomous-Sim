import type { TrackData } from '../types/track';

// --- File System Access API types (not in default TypeScript DOM lib) ---

declare global {
  interface FileSystemHandle {
    readonly kind: 'file' | 'directory';
    readonly name: string;
  }

  interface Window {
    showOpenFilePicker?: (options?: OpenFilePickerOptions) => Promise<FileSystemFileHandle[]>;
    showSaveFilePicker?: (options?: SaveFilePickerOptions) => Promise<FileSystemFileHandle>;
  }

  interface SaveFilePickerOptions {
    suggestedName?: string;
    types?: FilePickerAcceptType[];
  }

  interface OpenFilePickerOptions {
    multiple?: boolean;
    types?: FilePickerAcceptType[];
    id?: string;
  }

  interface FilePickerAcceptType {
    description?: string;
    accept: Record<string, string[]>;
  }

  interface FileSystemFileHandle {
    readonly kind: 'file';
    readonly name: string;
    getFile(): Promise<File>;
    createWritable(options?: FileSystemCreateWritableOptions): Promise<FileSystemWritableFileStream>;
  }

  interface FileSystemCreateWritableOptions {
    keepExistingData?: boolean;
  }

  interface FileSystemWritableFileStream extends WritableStream {
    write(data: FileSystemWriteChunk): Promise<void>;
    seek(position: number): Promise<void>;
    truncate(size: number): Promise<void>;
    close(): Promise<void>;
  }

  type FileSystemWriteChunk =
    | { type: 'write'; position?: number; data: BufferSource | Blob | string }
    | { type: 'seek'; position: number }
    | { type: 'truncate'; size: number };
}

// File System Access API 仅 Chrome/Edge 支持；Firefox 等走 createJsonFileInput 回退。
export function canUseFilePicker(): boolean {
  return typeof window.showOpenFilePicker === 'function';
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

export async function openTrackFile(): Promise<{
  handle: FileSystemFileHandle;
  fileName: string;
  content: string;
} | null> {
  if (!window.showOpenFilePicker) {
    return null;
  }
  try {
    const [handle] = await window.showOpenFilePicker({
      id: 'has-track-editor',
      types: [
        {
          accept: { 'application/json': ['.track.json', '.json'] },
        },
      ],
    });
    const file = await handle.getFile();
    const content = await file.text();
    return { handle, fileName: handle.name, content };
  } catch {
    return null;
  }
}

export async function saveToFileHandle(
  handle: FileSystemFileHandle,
  content: string,
): Promise<boolean> {
  try {
    const writable = await handle.createWritable();
    await writable.write(content);
    await writable.close();
    return true;
  } catch {
    return false;
  }
}

export async function saveAsNewFile(
  content: string,
  suggestedName: string,
): Promise<FileSystemFileHandle | null> {
  if (!window.showSaveFilePicker) {
    return null;
  }
  try {
    const handle = await window.showSaveFilePicker({
      suggestedName,
      types: [
        {
          accept: { 'application/json': ['.track.json', '.json'] },
        },
      ],
    });
    const writable = await handle.createWritable();
    await writable.write(content);
    await writable.close();
    return handle;
  } catch {
    return null;
  }
}
