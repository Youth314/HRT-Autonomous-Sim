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
    showDirectoryPicker?: (options?: DirectoryPickerOptions) => Promise<FileSystemDirectoryHandle>;
  }

  interface SaveFilePickerOptions {
    suggestedName?: string;
    types?: FilePickerAcceptType[];
  }

  interface OpenFilePickerOptions {
    multiple?: boolean;
    types?: FilePickerAcceptType[];
    id?: string;
    startIn?: FileSystemHandle | 'desktop' | 'documents' | 'downloads' | 'music' | 'pictures' | 'videos';
  }

  interface DirectoryPickerOptions {
    id?: string;
    startIn?: FileSystemHandle | 'desktop' | 'documents' | 'downloads' | 'music' | 'pictures' | 'videos';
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

  interface FileSystemDirectoryHandle {
    readonly kind: 'directory';
    readonly name: string;
    queryPermission(descriptor?: { mode: 'read' | 'readwrite' }): Promise<'granted' | 'denied' | 'prompt'>;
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

export async function openTrackFile(startInHandle?: FileSystemHandle | null): Promise<{
  handle: FileSystemFileHandle;
  fileName: string;
  content: string;
} | null> {
  if (!window.showOpenFilePicker) {
    console.info('[track-editor] showOpenFilePicker unavailable');
    return null;
  }
  try {
    const pickerOptions: OpenFilePickerOptions = {
      id: 'hps-track-editor',
      types: [
        {
          accept: { 'application/json': ['.track.json', '.json'] },
        },
      ],
    };
    if (startInHandle) {
      pickerOptions.startIn = startInHandle;
    }
    console.info('[track-editor] openTrackFile start', {
      hasStartInHandle: Boolean(startInHandle),
      startInHandleName: startInHandle?.name ?? null,
      pickerId: pickerOptions.id,
    });
    const [handle] = await window.showOpenFilePicker(pickerOptions);
    const file = await handle.getFile();
    const content = await file.text();
    console.info('[track-editor] openTrackFile picked', {
      pickedHandleName: handle.name,
      fileName: file.name,
    });
    return { handle, fileName: handle.name, content };
  } catch (error) {
    console.info('[track-editor] openTrackFile aborted_or_failed', {
      hasStartInHandle: Boolean(startInHandle),
      startInHandleName: startInHandle?.name ?? null,
      error,
    });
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

const IDB_NAME = 'track-editor-storage';
const IDB_STORE = 'handles';
const WORKING_DIR_KEY = 'track-editor-working-dir';

function openIDB(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const request = indexedDB.open(IDB_NAME, 1);
    request.onupgradeneeded = () => {
      if (!request.result.objectStoreNames.contains(IDB_STORE)) {
        request.result.createObjectStore(IDB_STORE);
      }
    };
    request.onsuccess = () => resolve(request.result);
    request.onerror = () => reject(request.error);
  });
}

export async function saveWorkingDir(handle: FileSystemDirectoryHandle): Promise<void> {
  try {
    const db = await openIDB();
    const tx = db.transaction(IDB_STORE, 'readwrite');
    tx.objectStore(IDB_STORE).put(handle, WORKING_DIR_KEY);
    await new Promise<void>((resolve, reject) => {
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
    });
    db.close();
  } catch {
    // Best-effort persistence.
  }
}

export async function loadWorkingDir(): Promise<FileSystemDirectoryHandle | null> {
  try {
    const db = await openIDB();
    const tx = db.transaction(IDB_STORE, 'readonly');
    const getReq = tx.objectStore(IDB_STORE).get(WORKING_DIR_KEY);
    const handle = await new Promise<FileSystemDirectoryHandle | undefined>((resolve, reject) => {
      getReq.onsuccess = () => resolve(getReq.result);
      getReq.onerror = () => reject(getReq.error);
    });
    db.close();
    if (!handle) {
      return null;
    }
    const permission = await handle.queryPermission({ mode: 'read' });
    return permission === 'denied' ? null : handle;
  } catch {
    return null;
  }
}

export async function pickAndSaveWorkingDir(): Promise<FileSystemDirectoryHandle | null> {
  if (!window.showDirectoryPicker) {
    return null;
  }
  try {
    const handle = await window.showDirectoryPicker({
      id: 'hps-track-editor-dir',
      startIn: 'documents',
    });
    await saveWorkingDir(handle);
    return handle;
  } catch {
    return null;
  }
}

export async function ensureWorkingDir(): Promise<FileSystemDirectoryHandle | null> {
  const existing = await loadWorkingDir();
  if (existing) {
    return existing;
  }
  return pickAndSaveWorkingDir();
}
