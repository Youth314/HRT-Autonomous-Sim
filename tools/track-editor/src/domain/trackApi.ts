import { createDefaultCone, createDefaultMidPoint, createEmptyTrack } from './defaults';
import { generateCircleTrack, generateStraightTrack } from './generators';
import { addCone, addMidPoint, batchPatchCones, batchPatchMidPoints, cloneTrackData, copyEntities, moveEntities, pasteClipboard, patchCone, patchMidPoint, patchStartPose, removeEntities, rotateSelection, setTrackName } from './operations';
import { mirrorTrack, rotateTrack, scaleTrack, translateTrack } from './transforms';
import { coerceTrackData, validateTrack } from './validators';

export const trackApi = {
  defaults: {
    createEmptyTrack,
    createDefaultCone,
    createDefaultMidPoint,
  },
  validators: {
    validateTrack,
    coerceTrackData,
  },
  operations: {
    setTrackName,
    patchStartPose,
    patchCone,
    patchMidPoint,
    addCone,
    addMidPoint,
    batchPatchCones,
    batchPatchMidPoints,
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
  generators: {
    generateStraightTrack,
    generateCircleTrack,
  },
};

export type TrackApi = typeof trackApi;
