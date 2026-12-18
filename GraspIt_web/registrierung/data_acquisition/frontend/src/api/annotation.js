import { api, buildApiUrl } from './client';

// --- bag review / annotation (the second tab) -------------------------------------------
// Only served when the backend runs with DATA_ACQUIS_ANNOTATION=1; /api/status reports that as
// features.annotation, and the tab is not shown otherwise, so nothing here is ever called
// against a backend that would 404.
//
// Every bag is addressed by (root, task, bag). `task` is the experiment folder, '' for bags
// recorded with no task selected, which the recorder writes straight into the root.

export const getBagRoots = () => api.get('/annotation/roots').then((r) => r.data.roots ?? []);

export const getBagTasks = (root) =>
  api.get('/annotation/tasks', { params: { root } }).then((r) => r.data.tasks ?? []);

// { bags, task_annotation, stage_labels, stage_labels_source, info_fields, writable }.
// Listing reads metadata.yaml only, so it stays fast on a folder of hundreds of bags.
// stage_labels are the experiment's stages — the only names a bag's segments may use.
export const getBags = (root, task) =>
  api.get('/annotation/bags', { params: { root, task } }).then((r) => r.data);

// Full detail for the player: frame_times_s (seconds since the bag's first message), the bag's
// own /recording_stage markers and its stored annotation.
export const getBag = (root, task, bag, imageTopic) =>
  api
    .get('/annotation/bag', { params: { root, task, bag, image_topic: imageTopic || undefined } })
    .then((r) => r.data);

// A plain URL rather than a request, so the browser caches each frame and scrubbing back over
// ground already covered costs nothing. maxWidth asks the backend to downscale first — CirLog
// frames are far larger than the player.
export const buildBagFrameUrl = (root, task, bag, topic, index, maxWidth) => {
  const query = new URLSearchParams({ root, task, bag, topic, index: String(index) });
  if (maxWidth) query.set('max_width', String(Math.round(maxWidth)));
  return buildApiUrl(`/annotation/bag/frame?${query}`);
};

// { tcp: { available, times_s, position_m, quat_xyzw } | { available: false, reason },
//   gripper: { available, times_s, closed_01 } | { available: false, reason },
//   config: { obs_horizon, obs_dt_s, pred_horizon, action_dt_s, tf_max_gap_s, gripper_sync_s } }
// Fetched once per bag; the trajectory around the playhead is computed in the browser from it.
export const getBagMotion = (root, task, bag) =>
  api.get('/annotation/bag/motion', { params: { root, task, bag } }).then((r) => r.data);

// Replaces the bag's whole annotation. Segments are validated server-side — overlapping ones, or
// ones using a stage that is not in the experiment's list, come back as a 400 with a readable detail.
export const saveBagAnnotation = ({ root, task, bag, description, status, segments }) =>
  api
    .put('/annotation/bag/annotation', {
      root,
      task,
      bag,
      description: description ?? '',
      status: status ?? null,
      segments: (segments ?? []).map((s) => ({
        stage: s.stage,
        t_start_s: Number(s.t_start_s),
        t_end_s: Number(s.t_end_s),
        source: s.source ?? 'manual',
      })),
    })
    .then((r) => r.data);

// Either part may be left undefined to keep what is stored. The response carries
// bags_with_unknown_stages: bags labelled with a stage this save removed.
export const saveExperiment = ({ root, task, stageLabels, info }) =>
  api
    .put('/annotation/task/annotation', {
      root,
      task,
      stage_labels: stageLabels ?? null,
      info: info ?? null,
    })
    .then((r) => r.data);

// { suggestions: { field: value } } — only what the recordings can answer (date, episodes,
// duration, size, cameras, other topics, unreadable bags). Never who, why or what prompt.
export const getExperimentInfoSuggestions = (root, task) =>
  api.get('/annotation/task/info/suggest', { params: { root, task } }).then((r) => r.data.suggestions ?? {});

export const buildExperimentInfoTxtUrl = (root, task) =>
  buildApiUrl(`/annotation/task/info.txt?${new URLSearchParams({ root, task })}`);

// Writes info.txt into the experiment folder, next to its bags. Needs a writable root.
export const writeExperimentInfoTxt = (root, task) =>
  api.post('/annotation/task/info/write', { root, task }).then((r) => r.data);

// Moves the bag to <root>/.trash/<task>/ — recoverable by hand, but gone from this list and from
// anything that trains off the experiment folder. Only call after the operator has confirmed.
export const deleteBag = (root, task, bag) =>
  api.delete('/annotation/bag', { params: { root, task, bag } }).then((r) => r.data);
