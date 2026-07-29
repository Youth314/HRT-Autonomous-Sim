import type { EditorConfig, TrackOption } from '../config/types';
import { createEmptyTrack } from '../domain/defaults';
import { addCone, addPathPoint, addPathSegment, batchPatchCones, moveEntities, movePathOrder, patchCone, patchPathPoint, patchPathSegment, patchStartPose, removeEntities, renamePathPoint, rotateSelection, setTrackName } from '../domain/operations';
import { validateTrack } from '../domain/validators';
import type { Cone, EntityTargetId, PathPoint, PathSegment, Point3D, Pose3D, SelectionFilter, SegmentType, TrackData, TrackPath, ValidationIssue } from '../types/track';
import type { PathOrderMoveTarget } from '../domain/operations';
import { DEFAULT_GRID_SNAP_STEP, defaultViewport, sanitizeSnapStep, type ViewportState } from '../utils/geometry';

export type ActiveTool = 'select' | 'add_cone' | 'add_path_point' | 'draw_path';

export interface EditorState {
  config: EditorConfig;
  track: TrackData;
  selectedIds: EntityTargetId[];
  selectionFilter: SelectionFilter;
  activeTool: ActiveTool;
  gridSnapEnabled: boolean;
  gridSnapSize: number;
  showConeLabels: boolean;
  validationIssues: ValidationIssue[];
  currentFileName: string;
  currentSourceLabel: string;
  viewport: ViewportState;
  trackSelectionInput: string;
  statusMessage: string;
}

export type EditorAction =
  | { type: 'configLoaded'; config: EditorConfig; trackOption?: TrackOption; track?: TrackData }
  | { type: 'replaceTrack'; track: TrackData; currentFileName?: string; currentSourceLabel?: string }
  | { type: 'setTrackData'; track: TrackData }
  | { type: 'selectEntity'; entityId: EntityTargetId }
  | { type: 'selectEntities'; entityIds: EntityTargetId[] }
  | { type: 'setSelectionFilter'; filter: SelectionFilter }
  | { type: 'setTrackSelectionInput'; value: string }
  | { type: 'setActiveTool'; tool: ActiveTool }
  | { type: 'setGridSnapEnabled'; enabled: boolean }
  | { type: 'setGridSnapSize'; size: number }
  | { type: 'setShowConeLabels'; enabled: boolean }
  | { type: 'setStatusMessage'; message: string }
  | { type: 'setViewport'; viewport: ViewportState }
  | { type: 'updateTrackName'; value: string }
  | { type: 'updateStartPose'; patch: Partial<Pose3D> }
  | { type: 'updateCone'; index: number; patch: Partial<Cone> }
  | { type: 'updatePathPoint'; pointId: string; patch: Partial<PathPoint> }
  | { type: 'renamePathPoint'; oldId: string; newId: string }
  | { type: 'updatePathSegment'; segmentId: string; patch: Partial<PathSegment> }
  | { type: 'batchPatchSelectedCones'; patch: Partial<Cone> }
  | { type: 'rotateSelectedGroup'; angleRad: number }
  | {
      type: 'updateSelectionPositions';
      updates: Array<
        | { targetId: 'start_pose'; x: number; y: number }
        | { targetId: `cone:${number}`; x: number; y: number }
        | { targetId: `path_point:${string}`; x: number; y: number }
      >;
    }
  | { type: 'addCone'; position?: Point3D }
  | { type: 'addPathPoint'; position?: Point3D }
  | { type: 'addPathSegment'; segmentType: SegmentType; pointIds?: string[] }
  | { type: 'movePathOrder'; segmentId: string; target: PathOrderMoveTarget }
  | { type: 'replacePath'; path: TrackPath }
  | { type: 'deleteSelectedEntity' }
  | { type: 'selectIssueTarget'; targetId?: EntityTargetId };

export function isHistoryTrackedAction(action: EditorAction): boolean {
  switch (action.type) {
    case 'replaceTrack':
    case 'updateTrackName':
    case 'updateStartPose':
    case 'updateCone':
    case 'updatePathPoint':
    case 'renamePathPoint':
    case 'updatePathSegment':
    case 'batchPatchSelectedCones':
    case 'rotateSelectedGroup':
    case 'updateSelectionPositions':
    case 'addCone':
    case 'addPathPoint':
    case 'addPathSegment':
    case 'movePathOrder':
    case 'replacePath':
    case 'deleteSelectedEntity':
      return true;
    default:
      return false;
  }
}

const withValidation = (state: EditorState): EditorState => ({
  ...state,
  validationIssues: validateTrack(state.track),
});

export const createInitialEditorState = (): EditorState => ({
  config: {
    appTitle: 'Track Editor',
    inputDir: '',
    outputDir: '',
    schemaPath: '',
    defaultTrackId: undefined,
    trackOptions: [],
    notes: [],
  },
  track: createEmptyTrack(),
  selectedIds: ['track'],
  selectionFilter: 'all',
  activeTool: 'select',
  gridSnapEnabled: false,
  gridSnapSize: DEFAULT_GRID_SNAP_STEP,
  showConeLabels: true,
  validationIssues: validateTrack(createEmptyTrack()),
  currentFileName: 'untitled_track.track.json',
  currentSourceLabel: '新建文件',
  viewport: defaultViewport,
  trackSelectionInput: '',
  statusMessage: '准备就绪。',
});

function updateTrack(state: EditorState, track: TrackData, extra?: Partial<EditorState>): EditorState {
  return withValidation({
    ...state,
    ...extra,
    track,
  });
}

export function editorReducer(state: EditorState, action: EditorAction): EditorState {
  switch (action.type) {
    case 'configLoaded': {
      const track = action.track ?? state.track;
      const trackLabel = action.trackOption?.label ?? state.currentSourceLabel;
      return withValidation({
        ...state,
        config: action.config,
        track,
        currentSourceLabel: trackLabel,
        statusMessage: `配置已加载：${action.config.appTitle}`,
      });
    }
    case 'replaceTrack': {
      return updateTrack(state, action.track, {
        currentFileName: action.currentFileName ?? `${action.track.track_name || 'untitled_track'}.track.json`,
        currentSourceLabel: action.currentSourceLabel ?? state.currentSourceLabel,
        selectedIds: ['track'],
        statusMessage: `已载入：${action.currentSourceLabel ?? action.currentFileName ?? action.track.track_name}`,
      });
    }
    case 'setTrackData': {
      return updateTrack(state, action.track);
    }
    case 'selectEntity':
      return { ...state, selectedIds: [action.entityId] };
    case 'selectEntities':
      return { ...state, selectedIds: action.entityIds.length > 0 ? action.entityIds : ['track'] };
    case 'setSelectionFilter':
      return { ...state, selectionFilter: action.filter };
    case 'setTrackSelectionInput':
      return { ...state, trackSelectionInput: action.value };
    case 'setActiveTool':
      return { ...state, activeTool: action.tool };
    case 'setGridSnapEnabled':
      return { ...state, gridSnapEnabled: action.enabled };
    case 'setGridSnapSize':
      return { ...state, gridSnapSize: sanitizeSnapStep(action.size) };
    case 'setShowConeLabels':
      return { ...state, showConeLabels: action.enabled };
    case 'setStatusMessage':
      return { ...state, statusMessage: action.message };
    case 'setViewport':
      return { ...state, viewport: action.viewport };
    case 'updateTrackName':
      return updateTrack(state, setTrackName(state.track, action.value), { currentFileName: `${action.value || 'untitled_track'}.track.json` });
    case 'updateStartPose':
      return updateTrack(state, patchStartPose(state.track, action.patch));
    case 'updateCone': {
      return updateTrack(state, patchCone(state.track, action.index, action.patch));
    }
    case 'updatePathPoint': {
      return updateTrack(state, patchPathPoint(state.track, action.pointId, action.patch), {
        statusMessage: `已更新 path point：${action.pointId}。`,
      });
    }
    case 'renamePathPoint': {
      return updateTrack(state, renamePathPoint(state.track, action.oldId, action.newId), {
        statusMessage: `已重命名 path point：${action.oldId} → ${action.newId}。`,
      });
    }
    case 'updatePathSegment': {
      return updateTrack(state, patchPathSegment(state.track, action.segmentId, action.patch), {
        statusMessage: `已更新 path segment：${action.segmentId}。`,
      });
    }
    case 'batchPatchSelectedCones': {
      const indexes = state.selectedIds
        .filter((item): item is `cone:${number}` => item.startsWith('cone:'))
        .map((item) => Number(item.split(':')[1]));
      return updateTrack(state, batchPatchCones(state.track, indexes, action.patch), {
        statusMessage: `已批量更新 ${indexes.length} 个 cone。`,
      });
    }
    case 'rotateSelectedGroup': {
      return updateTrack(state, rotateSelection(state.track, { selectedIds: state.selectedIds, angleRad: action.angleRad }), {
        statusMessage: `已旋转 ${state.selectedIds.length} 个对象。`,
      });
    }
    case 'updateSelectionPositions': {
      return updateTrack(state, moveEntities(state.track, action.updates), { statusMessage: `已移动 ${action.updates.length} 个对象。` });
    }
    case 'addCone': {
      const result = addCone(state.track, action.position ? { x: action.position.x, y: action.position.y } : undefined);
      return updateTrack(state, result.track, { selectedIds: [`cone:${result.index}`], statusMessage: '已新增 cone。' });
    }
    case 'addPathPoint': {
      const result = addPathPoint(state.track, action.position ? { x: action.position.x, y: action.position.y } : undefined);
      return updateTrack(state, result.track, { selectedIds: [`path_point:${result.pointId}`], statusMessage: `已新增 path point：${result.pointId}。` });
    }
    case 'addPathSegment': {
      const result = addPathSegment(state.track, action.segmentType, action.pointIds);
      if (!result.added || !result.segmentId) {
        const message = result.reason === 'missing-point'
          ? '新增 path segment 失败：引用的 path point 不存在。'
          : '新增 path segment 失败：point 数量不符合要求。';
        return { ...state, statusMessage: message };
      }
      return updateTrack(state, result.track, { selectedIds: [`path_segment:${result.segmentId}`], statusMessage: `已新增 path segment：${result.segmentId}。` });
    }
    case 'movePathOrder': {
      return updateTrack(state, movePathOrder(state.track, action.segmentId, action.target), {
        statusMessage: `已调整 path segment 顺序：${action.segmentId}。`,
      });
    }
    case 'replacePath': {
      return updateTrack(state, { ...state.track, path: action.path }, {
        selectedIds: ['track'],
        statusMessage: `已生成中线 path：${action.path.order.length} 段。`,
      });
    }
    case 'deleteSelectedEntity': {
      const selectedIds = state.selectedIds.filter((item) => item !== 'track' && item !== 'start_pose');
      if (selectedIds.length === 0) {
        return { ...state, statusMessage: '当前选中对象不能删除。' };
      }

      return updateTrack(
        state,
        removeEntities(state.track, selectedIds),
        { selectedIds: ['track'], statusMessage: `已删除 ${selectedIds.length} 个对象。` },
      );
    }
    case 'selectIssueTarget':
      return { ...state, selectedIds: [action.targetId ?? 'track'] };
    default:
      return state;
  }
}
