import { useCallback, useEffect, useRef, useState } from 'react';
import { errorMessage } from '../api/client';
import { loadStored, store } from '../lib/storage';

const STATUS_POLL_MS = 1000;
const MAX_OUTPUT_LINES = 5000;

const defaultsOf = (spec) => Object.fromEntries(spec.map((o) => [o.dest, o.default ?? (o.kind === 'flag' ? false : '')]));

/**
 * A service that runs one Isaac Sim script at a time (graspsim, demo_recorder): the script's
 * argparse options as form values (remembered in this browser under `storageKey`), its status
 * polled every second with the output incrementally, start and stop.
 *
 * `api`: { getOptions, getStatus(after), startRun(options), stopRun }. getOptions() answers
 * { options: [...], ...extras } - the extras (robot_configs, scenes, ...) come back as `extras`.
 */
export default function useIsaacJob(api, storageKey) {
  const [spec, setSpec] = useState([]);
  const [extras, setExtras] = useState({});
  const [values, setValues] = useState({});

  const [status, setStatus] = useState(null);
  const [reachable, setReachable] = useState(true);
  const [lines, setLines] = useState([]);
  const lastSeq = useRef(0);
  const jobId = useRef(null);

  const [busy, setBusy] = useState(false);
  const [snack, setSnack] = useState('');

  const optionsLoaded = useRef(false);
  const loadOptions = useCallback(() => {
    optionsLoaded.current = true;
    api.getOptions()
      .then(({ options, ...rest }) => {
        setSpec(options);
        setExtras(rest);
        const stored = loadStored(storageKey);
        const defaults = defaultsOf(options);
        // Only options the script still has, and only choices it still offers.
        const valid = (option) => !option.choices || option.choices.includes(stored[option.dest]) || stored[option.dest] === '';
        setValues(Object.fromEntries(options.map((o) => [
          o.dest, o.dest in stored && valid(o) ? stored[o.dest] : defaults[o.dest],
        ])));
      })
      .catch(() => { optionsLoaded.current = false; });
  }, [api, storageKey]);

  // The extras anew (a setup saved), the form values as they are.
  const reloadExtras = useCallback(() => api.getOptions()
    .then(({ options, ...rest }) => setExtras(rest))
    .catch(() => {}), [api]);

  const handleChange = (dest, value) => {
    setValues((current) => {
      const next = { ...current, [dest]: value };
      store(storageKey, next);
      return next;
    });
  };

  const handleReset = () => {
    const defaults = defaultsOf(spec);
    setValues(defaults);
    store(storageKey, defaults);
  };

  const refreshStatus = useCallback(async () => {
    try {
      const data = await api.getStatus(lastSeq.current);
      if (data.job_id !== jobId.current) {
        jobId.current = data.job_id;
        setLines(data.output);
      } else if (data.output.length) {
        setLines((current) => [...current, ...data.output].slice(-MAX_OUTPUT_LINES));
      }
      if (data.output.length) lastSeq.current = data.output[data.output.length - 1].seq;
      setStatus(data);
      setReachable(true);
      // The container may come up after the page: the form follows as soon as it answers.
      if (!optionsLoaded.current) loadOptions();
    } catch {
      setReachable(false);
    }
  }, [api, loadOptions]);

  useEffect(() => {
    refreshStatus();
    const id = setInterval(refreshStatus, STATUS_POLL_MS);
    return () => clearInterval(id);
  }, [refreshStatus]);

  const run = async (call, failure) => {
    setBusy(true);
    try {
      const res = await call();
      setSnack(res.message);
      await refreshStatus();
    } catch (e) {
      setSnack(errorMessage(e, failure));
    } finally {
      setBusy(false);
    }
  };

  return {
    spec,
    extras,
    reloadExtras,
    values,
    handleChange,
    handleReset,
    status,
    reachable,
    lines,
    busy,
    // Takes no arguments: a button's onClick passes its click event, which is no option.
    handleStart: () => run(() => api.startRun(values), 'Start fehlgeschlagen'),
    // `overrides`: values for this start only (the demo page's record / scene).
    startWith: (overrides) => run(() => api.startRun({ ...values, ...overrides }), 'Start fehlgeschlagen'),
    handleStop: () => run(api.stopRun, 'Stopp fehlgeschlagen'),
    snack,
    closeSnack: () => setSnack(''),
    // A message of the page's own, e.g. a file saved.
    notify: setSnack,
    // A run started through another call of the API (graspsim's trial run): its message, and the
    // status fetched anew.
    trackStart: (message) => {
      setSnack(message);
      refreshStatus();
    },
  };
}
