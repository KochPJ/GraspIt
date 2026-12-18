// Small display helpers shared by the annotation tab.

export const errorText = (e, fallback) => e?.response?.data?.detail || e?.message || fallback;

export function formatSeconds(seconds) {
  if (!Number.isFinite(seconds)) return '–';
  if (seconds < 60) return `${seconds.toFixed(2)} s`;
  const minutes = Math.floor(seconds / 60);
  const rest = (seconds - minutes * 60).toFixed(1).padStart(4, '0');
  return `${minutes}:${rest} min`;
}

export function formatBytes(bytes) {
  if (!Number.isFinite(bytes)) return '–';
  if (bytes < 1024 * 1024) return `${Math.max(1, Math.round(bytes / 1024))} KB`;
  if (bytes < 1024 ** 3) return `${(bytes / 1024 / 1024).toFixed(1)} MB`;
  return `${(bytes / 1024 ** 3).toFixed(2)} GB`;
}

// Takes the bag's start time in nanoseconds since the epoch and formats it in the browser's own
// timezone. Deliberately not an ISO string from the backend: the container runs in UTC, and a
// timezone-less ISO string would be read as local time and shown hours off.
export function formatRecordedAt(ns) {
  if (!ns) return 'unknown time';
  const date = new Date(Number(ns) / 1e6);
  if (Number.isNaN(date.getTime())) return 'unknown time';
  return date.toLocaleString(undefined, {
    day: '2-digit',
    month: '2-digit',
    year: 'numeric',
    hour: '2-digit',
    minute: '2-digit',
    second: '2-digit',
  });
}
