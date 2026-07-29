import { useEffect, useRef, useState } from 'react';

import { Canvas } from './components/Canvas';
import { ErrorPanel } from './components/ErrorPanel';
import { PropertyPanel } from './components/PropertyPanel';
import { Toolbar } from './components/Toolbar';
import { TrackSelector } from './components/TrackSelector';
import { createEmptyTrack } from './domain/defaults';
import { copyEntities, pasteClipboard, type ClipboardSnapshot } from './domain/operations';
import { buildPathFromThroughPoints, extractThroughPoints, type ThroughPoint } from './domain/spline';
import { coerceTrackData } from './domain/validators';
import { useEditorStore } from './store/useEditorStore';
import type { TrackData, TrackPath, ValidationIssue } from './types/track';
import { loadEditorConfig } from './utils/config';
import { canUseFilePicker, createJsonFileInput, downloadTrackFile, openTrackFile, saveAsNewFile, saveToFileHandle } from './utils/fileHandlers';
import { defaultViewport } from './utils/geometry';

function deriveTrackFileName(track: TrackData, fallback?: string): string {
  if (fallback) {
    return fallback;
  }
  return `${track.track_name || 'untitled_track'}.track.json`;
}

function getRelativePathFileName(relativePath?: string): string | undefined {
  if (!relativePath) {
    return undefined;
  }
  const segments = relativePath.split('/').filter(Boolean);
  return segments.length > 0 ? segments[segments.length - 1] : undefined;
}

async function loadTrackFromOption(relativePath?: string, embeddedTrack?: TrackData): Promise<TrackData> {
  if (embeddedTrack) {
    return embeddedTrack;
  }
  if (!relativePath) {
    throw new Error('当前赛道选项没有配置可加载的数据源。');
  }
  const response = await fetch(relativePath, { cache: 'no-store' });
  if (!response.ok) {
    throw new Error(`读取赛道文件失败：${relativePath}`);
  }
  return coerceTrackData(await response.json());
}

export default function App() {
  const { beginBatch, canRedo, canUndo, dispatch, dispatchWithoutHistory, endBatch, redo, selectedId, selectedIds, state, undo } = useEditorStore();
  const [clipboard, setClipboard] = useState<ClipboardSnapshot | null>(null);
  const fileHandleRef = useRef<FileSystemFileHandle | null>(null);
  const createNewTrack = () => {
    fileHandleRef.current = null;
    dispatch({ type: 'replaceTrack', track: createEmptyTrack(), currentFileName: 'untitled_track.track.json', currentSourceLabel: '新建文件' });
  };

  useEffect(() => {
    let disposed = false;
    (async () => {
      const config = await loadEditorConfig();
      const defaultOption = config.trackOptions.find((option) => option.id === config.defaultTrackId) ?? config.trackOptions[0];

      if (disposed) {
        return;
      }

      if (defaultOption) {
        try {
          const track = await loadTrackFromOption(defaultOption.relativePath, defaultOption.embeddedTrack);
          dispatch({ type: 'configLoaded', config, track, trackOption: defaultOption });
          dispatch({ type: 'setTrackSelectionInput', value: '' });
        } catch (error) {
          dispatch({ type: 'configLoaded', config });
          dispatch({ type: 'setStatusMessage', message: (error as Error).message });
        }
      } else {
        dispatch({ type: 'configLoaded', config });
      }
    })();

    return () => {
      disposed = true;
    };
  }, [dispatch]);

  const loadOpenedFile = (fileName: string, content: string, handle: FileSystemFileHandle | null) => {
    try {
      const data = coerceTrackData(JSON.parse(content));
      fileHandleRef.current = handle;
      dispatch({ type: 'replaceTrack', track: data, currentFileName: fileName, currentSourceLabel: `本地文件：${fileName}` });
      dispatch({ type: 'setStatusMessage', message: `已打开 ${fileName}` });
    } catch (error) {
      dispatch({ type: 'setStatusMessage', message: `打开文件失败：${(error as Error).message}` });
    }
  };

  const openLocalFile = async () => {
    if (canUseFilePicker()) {
      const result = await openTrackFile();
      if (result) {
        loadOpenedFile(result.fileName, result.content, result.handle);
      } else {
        dispatch({ type: 'setStatusMessage', message: '已取消打开文件。' });
      }
      return;
    }

    // 回退：不支持 File System Access API 的浏览器（如 Firefox）走普通文件选择框
    const input = createJsonFileInput((file) => {
      file.text().then((content) => loadOpenedFile(file.name, content, null));
    });
    input.click();
  };

  const loadSelectedTrack = async () => {
    const inputValue = state.trackSelectionInput.trim();
    const option = state.config.trackOptions.find((item) => item.id === inputValue || item.label === inputValue);
    if (!option) {
      dispatch({ type: 'setStatusMessage', message: inputValue ? `未找到赛道：${inputValue}` : '请先在下拉框中选择赛道。' });
      return;
    }

    try {
      const track = await loadTrackFromOption(option.relativePath, option.embeddedTrack);
      fileHandleRef.current = null;
      dispatch({
        type: 'replaceTrack',
        track,
        currentFileName: getRelativePathFileName(option.relativePath) ?? `${track.track_name}.track.json`,
        currentSourceLabel: `项目清单：${option.id}`,
      });
    } catch (error) {
      dispatch({ type: 'setStatusMessage', message: (error as Error).message });
    }
  };

  const saveTrack = () => {
    const fileName = deriveTrackFileName(state.track, state.currentFileName);
    downloadTrackFile(state.track, fileName);
    dispatch({ type: 'setStatusMessage', message: `已导出 ${fileName}（浏览器下载）。` });
  };

  const saveInPlace = async () => {
    const json = `${JSON.stringify(state.track, null, 2)}\n`;

    if (fileHandleRef.current) {
      try {
        const ok = await saveToFileHandle(fileHandleRef.current, json);
        if (ok) {
          dispatch({ type: 'setStatusMessage', message: `已保存 ${fileHandleRef.current.name}` });
          return;
        }
      } catch {
        // fall through to save-as
      }
    }

    const fileName = deriveTrackFileName(state.track, state.currentFileName);
    const newHandle = await saveAsNewFile(json, fileName);
    if (newHandle) {
      fileHandleRef.current = newHandle;
      dispatch({ type: 'setStatusMessage', message: `已保存到新文件：${newHandle.name}` });
      return;
    }

    dispatch({ type: 'setStatusMessage', message: '保存被取消，将改为下载。' });
    downloadTrackFile(state.track, fileName);
  };

  const handleSelectIssue = (issue: ValidationIssue) => {
    dispatch({ type: 'selectIssueTarget', targetId: issue.targetId });
  };

  const commitDrawnPath = (points: ThroughPoint[], closed: boolean): boolean => {
    let path: TrackPath;
    try {
      path = buildPathFromThroughPoints(points, closed);
    } catch (error) {
      dispatch({ type: 'setStatusMessage', message: (error as Error).message });
      return false;
    }

    if (state.track.path.order.length > 1 && !window.confirm('绘制结果将整体替换当前已有的多段 path，是否继续？')) {
      return false;
    }

    dispatch({ type: 'replacePath', path });
    return true;
  };

  const resmoothPath = () => {
    try {
      const { points, closed } = extractThroughPoints(state.track.path);
      const path = buildPathFromThroughPoints(points, closed);
      dispatch({ type: 'replacePath', path });
    } catch (error) {
      dispatch({ type: 'setStatusMessage', message: (error as Error).message });
    }
  };

  const copySelection = () => {
    const snapshot = copyEntities(state.track, selectedIds);
    if (!snapshot) {
      dispatch({ type: 'setStatusMessage', message: '当前没有可复制的对象。' });
      return;
    }
    setClipboard(snapshot);
    dispatch({ type: 'setStatusMessage', message: `已复制 ${snapshot.cones.length + snapshot.pathPoints.length + snapshot.pathSegments.length} 个对象。` });
  };

  const pasteSelection = () => {
    if (!clipboard) {
      dispatch({ type: 'setStatusMessage', message: '当前剪贴板为空。' });
      return;
    }

    const result = pasteClipboard(state.track, { clipboard });
    dispatch({
      type: 'replaceTrack',
      track: result.track,
      currentFileName: state.currentFileName,
      currentSourceLabel: state.currentSourceLabel,
    });
    dispatch({ type: 'selectEntities', entityIds: result.selectedIds });
    dispatch({ type: 'setStatusMessage', message: `已粘贴 ${result.selectedIds.length} 个对象。` });
  };

  useEffect(() => {
    const isEditableTarget = (target: EventTarget | null): boolean => {
      if (!(target instanceof HTMLElement)) {
        return false;
      }
      const tagName = target.tagName.toLowerCase();
      return tagName === 'input' || tagName === 'textarea' || tagName === 'select' || target.isContentEditable;
    };

    const handleKeyDown = (event: KeyboardEvent) => {
      const editable = isEditableTarget(event.target);
      const key = event.key.toLowerCase();
      const meta = event.metaKey || event.ctrlKey;

      if (meta && key === 'o') {
        event.preventDefault();
        openLocalFile();
        return;
      }

      if (meta && key === 's') {
        event.preventDefault();
        saveInPlace();
        return;
      }

      if (meta && !event.shiftKey && key === 'z') {
        event.preventDefault();
        undo();
        return;
      }

      if (meta && ((event.shiftKey && key === 'z') || key === 'y')) {
        event.preventDefault();
        redo();
        return;
      }

      if (editable) {
        return;
      }

      if (meta && key === 'c') {
        event.preventDefault();
        copySelection();
        return;
      }

      if (meta && key === 'v') {
        event.preventDefault();
        pasteSelection();
        return;
      }

      if (key === 'delete' || key === 'backspace') {
        if (state.activeTool === 'draw_path') {
          return; // 绘制模式下由 Canvas 处理（撤销上一个落点）
        }
        event.preventDefault();
        dispatch({ type: 'deleteSelectedEntity' });
        return;
      }

      if (key === 'escape') {
        event.preventDefault();
        dispatch({ type: 'setActiveTool', tool: 'select' });
        return;
      }

      if (key === ' ') {
        event.preventDefault();
        dispatch({ type: 'setViewport', viewport: defaultViewport });
        dispatch({ type: 'setStatusMessage', message: '视角已回到原点。' });
        return;
      }

      if (key === '1') {
        event.preventDefault();
        dispatch({ type: 'setActiveTool', tool: 'select' });
        return;
      }

      if (key === '2') {
        event.preventDefault();
        dispatch({ type: 'setActiveTool', tool: 'add_cone' });
        return;
      }

      if (key === '3') {
        event.preventDefault();
        dispatch({ type: 'setActiveTool', tool: 'add_path_point' });
        return;
      }

      if (key === '4') {
        event.preventDefault();
        dispatch({ type: 'setActiveTool', tool: 'draw_path' });
        return;
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    return () => {
      window.removeEventListener('keydown', handleKeyDown);
    };
  }, [clipboard, dispatch, redo, selectedIds, state.activeTool, state.currentFileName, state.currentSourceLabel, state.track, undo]);

  return (
    <div className="app-shell">
      <Toolbar
        activeTool={state.activeTool}
        onSelectTool={(tool) => dispatch({ type: 'setActiveTool', tool })}
        selectionFilter={state.selectionFilter}
        onSelectionFilterChange={(filter) => dispatch({ type: 'setSelectionFilter', filter })}
        onCreateNew={createNewTrack}
        onOpenFile={openLocalFile}
        onSave={saveTrack}
        onSaveInPlace={saveInPlace}
        onUndo={undo}
        onRedo={redo}
        onCopySelection={copySelection}
        onPasteSelection={pasteSelection}
        canPaste={clipboard !== null}
        gridSnapEnabled={state.gridSnapEnabled}
        gridSnapSize={state.gridSnapSize}
        showConeLabels={state.showConeLabels}
        onToggleGridSnap={(enabled) => dispatch({ type: 'setGridSnapEnabled', enabled })}
        onGridSnapSizeChange={(size) => dispatch({ type: 'setGridSnapSize', size })}
        onToggleConeLabels={(enabled) => dispatch({ type: 'setShowConeLabels', enabled })}
        onDeleteSelected={() => dispatch({ type: 'deleteSelectedEntity' })}
        onAddCone={() => dispatch({ type: 'addCone' })}
        onAddPathPoint={() => dispatch({ type: 'addPathPoint' })}
        onAddPathSegment={(segmentType) => {
          const pointIds = selectedIds.filter((item): item is `path_point:${string}` => item.startsWith('path_point:')).map((item) => item.slice('path_point:'.length));
          dispatch({ type: 'addPathSegment', segmentType, pointIds });
        }}
        canUndo={canUndo}
        canRedo={canRedo}
        statusMessage={state.statusMessage}
      />
      <main className="layout-grid">
        <aside className="layout-grid__left">
          <TrackSelector
            inputValue={state.trackSelectionInput}
            options={state.config.trackOptions}
            inputDir={state.config.inputDir}
            outputDir={state.config.outputDir}
            onInputChange={(value) => dispatch({ type: 'setTrackSelectionInput', value })}
            onLoadSelected={loadSelectedTrack}
            onOpenFile={openLocalFile}
          />
          <ErrorPanel issues={state.validationIssues} onSelectIssue={handleSelectIssue} />
        </aside>
        <Canvas
          track={state.track}
          selectedIds={selectedIds}
          selectionFilter={state.selectionFilter}
          activeTool={state.activeTool}
          gridSnapEnabled={state.gridSnapEnabled}
          gridSnapSize={state.gridSnapSize}
          showConeLabels={state.showConeLabels}
          viewport={state.viewport}
          onBeginMoveBatch={beginBatch}
          onEndMoveBatch={endBatch}
          onViewportChange={(viewport) => dispatch({ type: 'setViewport', viewport })}
          onSelectEntity={(entityId) => dispatch({ type: 'selectEntity', entityId })}
          onSelectEntities={(entityIds) => dispatch({ type: 'selectEntities', entityIds })}
          onMoveStartPose={(x, y) => dispatchWithoutHistory({ type: 'updateStartPose', patch: { x, y } })}
          onMoveCone={(index, x, y) => dispatchWithoutHistory({ type: 'updateCone', index, patch: { x, y } })}
          onMovePathPoint={(pointId, x, y) => dispatchWithoutHistory({ type: 'updatePathPoint', pointId, patch: { x, y } })}
          onMoveSelection={(updates) => dispatchWithoutHistory({ type: 'updateSelectionPositions', updates })}
          onPreviewTrack={(track) => dispatchWithoutHistory({ type: 'setTrackData', track })}
          onAddConeAt={(x, y) => dispatch({ type: 'addCone', position: { x, y, z: 0 } })}
          onAddPathPointAt={(x, y) => dispatch({ type: 'addPathPoint', position: { x, y, z: 0 } })}
          onCommitDrawPath={commitDrawnPath}
        />
        <aside className="layout-grid__right">
          <PropertyPanel
            selectedId={selectedId}
            selectedIds={selectedIds}
            track={state.track}
            notes={state.config.notes}
            onTrackNameChange={(value) => dispatch({ type: 'updateTrackName', value })}
            onStartPoseChange={(patch) => dispatch({ type: 'updateStartPose', patch })}
            onConeChange={(index, patch) => dispatch({ type: 'updateCone', index, patch })}
            onPathPointChange={(pointId, patch) => dispatch({ type: 'updatePathPoint', pointId, patch })}
            onRenamePathPoint={(oldId, newId) => dispatch({ type: 'renamePathPoint', oldId, newId })}
            onPathSegmentChange={(segmentId, patch) => dispatch({ type: 'updatePathSegment', segmentId, patch })}
            onMovePathOrder={(segmentId, target) => dispatch({ type: 'movePathOrder', segmentId, target })}
            onRemovePathSegment={(segmentId) => {
              dispatch({ type: 'selectEntity', entityId: `path_segment:${segmentId}` });
              dispatch({ type: 'deleteSelectedEntity' });
            }}
            onBatchConeChange={(patch) => dispatch({ type: 'batchPatchSelectedCones', patch })}
            onBatchPathPointZChange={(z) => {
              const pointIds = selectedIds
                .filter((item): item is `path_point:${string}` => item.startsWith('path_point:'))
                .map((item) => item.slice('path_point:'.length));
              beginBatch();
              pointIds.forEach((pointId) => dispatchWithoutHistory({ type: 'updatePathPoint', pointId, patch: { z } }));
              endBatch();
            }}
            onRotateSelectedGroup={(angleRad) => dispatch({ type: 'rotateSelectedGroup', angleRad })}
            onResmoothPath={resmoothPath}
          />
        </aside>
      </main>
    </div>
  );
}
