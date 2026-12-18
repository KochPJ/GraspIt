import { useCallback, useMemo, useReducer } from 'react';

const MAX_HISTORY = 200;
// Changes to one field within this time are one step back: typing a number, dragging a slider.
const COALESCE_MS = 1500;

const EMPTY = {
  spheres: {}, saved: {}, past: [], future: [], last: null,
};

function reducer(state, action) {
  switch (action.type) {
    case 'load':
      return { ...EMPTY, spheres: action.spheres, saved: action.spheres };
    case 'edit': {
      const spheres = action.update(state.spheres);
      if (spheres === state.spheres) return state;
      const merge = action.key && state.last?.key === action.key && action.time - state.last.time < COALESCE_MS;
      return {
        ...state,
        spheres,
        past: merge ? state.past : [...state.past, state.spheres].slice(-MAX_HISTORY),
        future: [],
        last: action.key ? { key: action.key, time: action.time } : null,
      };
    }
    case 'undo':
      if (!state.past.length) return state;
      return {
        ...state,
        spheres: state.past[state.past.length - 1],
        past: state.past.slice(0, -1),
        future: [state.spheres, ...state.future],
        last: null,
      };
    case 'redo':
      if (!state.future.length) return state;
      return {
        ...state,
        spheres: state.future[0],
        past: [...state.past, state.spheres],
        future: state.future.slice(1),
        last: null,
      };
    case 'saved':
      return { ...state, saved: action.spheres };
    default:
      return state;
  }
}

/**
 * The spheres being edited, with undo and redo. Each edit is a function of the spheres before it
 * (spheres.js), which it must not change; `key` merges quick changes to the same field into one
 * step. Unsaved is whatever is not the very object last loaded or saved - undoing back to it is
 * saved again.
 */
export default function useSphereEdits() {
  const [state, dispatch] = useReducer(reducer, EMPTY);
  const load = useCallback((spheres) => dispatch({ type: 'load', spheres }), []);
  const edit = useCallback((update, key = null) => dispatch({
    type: 'edit', update, key, time: Date.now(),
  }), []);
  const undo = useCallback(() => dispatch({ type: 'undo' }), []);
  const redo = useCallback(() => dispatch({ type: 'redo' }), []);
  const markSaved = useCallback((spheres) => dispatch({ type: 'saved', spheres }), []);
  return useMemo(() => ({
    spheres: state.spheres,
    dirty: state.spheres !== state.saved,
    canUndo: state.past.length > 0,
    canRedo: state.future.length > 0,
    load,
    edit,
    undo,
    redo,
    markSaved,
  }), [state, load, edit, undo, redo, markSaved]);
}
