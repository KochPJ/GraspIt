import { useEffect, useState } from 'react';
import { errorMessage } from '../api/client';

const SCENES_DEBOUNCE_MS = 400;

/**
 * The scenes of a form's scene directory, as its service lists them (`api.getScenes(values)`):
 * read again when the form changes (debounced) and whenever `refreshKey` does - a run's progress.
 * The selected one stays selected while it is in the list, else the first one is.
 */
export default function useSceneList(api, values, ready, refreshKey) {
  const [scenes, setScenes] = useState([]);
  const [directory, setDirectory] = useState('');
  const [error, setError] = useState('');
  const [selectedPath, setSelectedPath] = useState('');

  const key = JSON.stringify(values);
  useEffect(() => {
    if (!ready) return undefined;
    const controller = new AbortController();
    const id = setTimeout(() => {
      api.getScenes(JSON.parse(key), controller.signal)
        .then(({ directory: dir, scenes: list }) => {
          setScenes(list);
          setDirectory(dir);
          setError('');
          setSelectedPath((current) => (list.some((s) => s.path === current) ? current : (list[0]?.path ?? '')));
        })
        .catch((e) => {
          if (controller.signal.aborted) return;
          setScenes([]);
          setError(errorMessage(e, 'Szenen konnten nicht gelesen werden'));
        });
    }, SCENES_DEBOUNCE_MS);
    return () => {
      clearTimeout(id);
      controller.abort();
    };
  }, [api, key, ready, refreshKey]);

  return {
    scenes, directory, error, selectedPath, setSelectedPath,
  };
}
