import { useCallback, useMemo, useReducer } from 'react';

import type { EditorAction, EditorState } from './editorReducer';
import { createInitialEditorState, editorReducer, isHistoryTrackedAction } from './editorReducer';

interface EditorHistoryState {
  past: EditorState[];
  present: EditorState;
  future: EditorState[];
  pendingBatchStart: EditorState | null;
}

type EditorHistoryAction =
  | { type: 'dispatch'; action: EditorAction; trackHistory?: boolean }
  | { type: 'beginBatch' }
  | { type: 'endBatch' }
  | { type: 'undo' }
  | { type: 'redo' };

const HISTORY_LIMIT = 100;

function withStatus(state: EditorState, statusMessage: string): EditorState {
  return {
    ...state,
    statusMessage,
  };
}

function createInitialHistoryState(): EditorHistoryState {
  return {
    past: [],
    present: createInitialEditorState(),
    future: [],
    pendingBatchStart: null,
  };
}

function historyReducer(state: EditorHistoryState, action: EditorHistoryAction): EditorHistoryState {
  switch (action.type) {
    case 'undo': {
      if (state.pendingBatchStart) {
        return state;
      }
      if (state.past.length === 0) {
        return state;
      }
      const previous = state.past[state.past.length - 1];
      const nextPast = state.past.slice(0, -1);
      return {
        past: nextPast,
        present: withStatus(previous, '已撤销。'),
        future: [state.present, ...state.future],
        pendingBatchStart: null,
      };
    }
    case 'redo': {
      if (state.pendingBatchStart) {
        return state;
      }
      if (state.future.length === 0) {
        return state;
      }
      const [next, ...restFuture] = state.future;
      const nextPast = [...state.past, state.present].slice(-HISTORY_LIMIT);
      return {
        past: nextPast,
        present: withStatus(next, '已重做。'),
        future: restFuture,
        pendingBatchStart: null,
      };
    }
    case 'beginBatch': {
      if (state.pendingBatchStart) {
        return state;
      }
      return {
        ...state,
        pendingBatchStart: state.present,
      };
    }
    case 'endBatch': {
      if (!state.pendingBatchStart) {
        return state;
      }
      if (state.pendingBatchStart === state.present) {
        return {
          ...state,
          pendingBatchStart: null,
        };
      }
      return {
        past: [...state.past, state.pendingBatchStart].slice(-HISTORY_LIMIT),
        present: state.present,
        future: [],
        pendingBatchStart: null,
      };
    }
    case 'dispatch': {
      const nextPresent = editorReducer(state.present, action.action);
      if (nextPresent === state.present) {
        return state;
      }
      const shouldTrackHistory = action.trackHistory ?? isHistoryTrackedAction(action.action);
      if (!shouldTrackHistory) {
        return {
          ...state,
          present: nextPresent,
        };
      }
      return {
        past: [...state.past, state.present].slice(-HISTORY_LIMIT),
        present: nextPresent,
        future: [],
        pendingBatchStart: null,
      };
    }
    default:
      return state;
  }
}

export function useEditorStore() {
  const [history, historyDispatch] = useReducer(historyReducer, undefined, createInitialHistoryState);
  const state = history.present;

  const dispatch = useCallback((action: EditorAction) => {
    historyDispatch({ type: 'dispatch', action });
  }, []);

  const dispatchWithoutHistory = useCallback((action: EditorAction) => {
    historyDispatch({ type: 'dispatch', action, trackHistory: false });
  }, []);

  const beginBatch = useCallback(() => {
    historyDispatch({ type: 'beginBatch' });
  }, []);

  const endBatch = useCallback(() => {
    historyDispatch({ type: 'endBatch' });
  }, []);

  const undo = useCallback(() => {
    historyDispatch({ type: 'undo' });
  }, []);

  const redo = useCallback(() => {
    historyDispatch({ type: 'redo' });
  }, []);

  const selectedId = state.selectedIds[0] ?? 'track';

  return useMemo(
    () => ({
      state,
      dispatch,
      dispatchWithoutHistory,
      selectedId,
      selectedIds: state.selectedIds,
      canUndo: history.past.length > 0,
      canRedo: history.future.length > 0,
      beginBatch,
      endBatch,
      undo,
      redo,
    }),
    [beginBatch, dispatch, dispatchWithoutHistory, endBatch, history.future.length, history.past.length, redo, selectedId, state, undo],
  );
}
