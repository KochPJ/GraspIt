// The GPUs of a service's container (its API's options: gpus, from nvidia-smi) for its --gpu field.

const gigabytes = (mb) => `${(mb / 1024).toLocaleString('de-DE', { maximumFractionDigits: 1 })} GB`;

// "1 · NVIDIA RTX A6000 · 48 GB, 3,2 GB belegt" - in use when the page loaded the options.
export function gpuLabel({
  index, name, memory_total_mb: total, memory_used_mb: used,
}) {
  const memory = total == null ? '' : ` · ${gigabytes(total)}${used == null ? '' : `, ${gigabytes(used)} belegt`}`;
  return `${index} · ${name}${memory}`;
}

// The select's labels, by index.
export const gpuLabels = (gpus) => Object.fromEntries(gpus.map((gpu) => [gpu.index, gpuLabel(gpu)]));

// Why there is nothing to pick (ArgparseOptionsPanel's `locked`), or null with more than one GPU.
export function gpuLock(gpus) {
  if (gpus.length === 1) return `Nur eine GPU vorhanden: ${gpuLabel(gpus[0])}`;
  if (gpus.length === 0) return 'Keine GPU gefunden (nvidia-smi) – der Lauf nimmt die Vorgabe';
  return null;
}
