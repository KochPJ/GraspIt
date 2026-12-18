// What this browser last left in a form - a convenience only, so every access may fail.
export function loadStored(key) {
  try {
    return JSON.parse(localStorage.getItem(key) || '{}') || {};
  } catch {
    return {};
  }
}

export function store(key, value) {
  try {
    localStorage.setItem(key, JSON.stringify(value));
  } catch {
    // private window or blocked storage: the form just starts from the defaults next time
  }
}
