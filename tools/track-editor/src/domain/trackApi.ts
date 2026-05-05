import { createDefaultCone, createDefaultPathPoint, createEmptyTrack } from './defaults';
import { addCone, addPathPoint, addPathSegment, batchPatchCones, batchPatchPathPoints, cloneTrackData, copyEntities, moveEntities, movePathOrder, pasteClipboard, patchCone, patchPathPoint, patchPathSegment, patchStartPose, removeEntities, removePathPoint, removePathSegment, renamePathPoint, rotateSelection, setTrackName } from './operations';
import { mirrorTrack, rotateTrack, scaleTrack, translateTrack } from './transforms';
import { coerceTrackData, validateTrack } from './validators';

export const trackApi = {
  defaults: {
    createEmptyTrack,
    createDefaultCone,
    createDefaultPathPoint,
  },
  validators: {
    validateTrack,
    coerceTrackData,
  },
  operations: {
    setTrackName,
    patchStartPose,
    patchCone,
    patchPathPoint,
    renamePathPoint,
    addCone,
    addPathPoint,
    removePathPoint,
    patchPathSegment,
    addPathSegment,
    removePathSegment,
    movePathOrder,
    batchPatchCones,
    batchPatchPathPoints,
    cloneTrackData,
    copyEntities,
    moveEntities,
    pasteClipboard,
    rotateSelection,
    removeEntities,
  },
  transforms: {
    translateTrack,
    rotateTrack,
    scaleTrack,
    mirrorTrack,
  },
};

export type TrackApi = typeof trackApi;
