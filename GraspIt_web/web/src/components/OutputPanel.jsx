import React, { useEffect, useState } from 'react';
import { Card, Tab, Tabs } from '@mui/material';
import { getSceneLog } from '../api/sampler';
import LogText from './LogText';

const LOG_POLL_MS = 2000;

/**
 * main.py's console output for the current run, and the log file of the scene on screen
 * (logs/<scene>.log - where each worker's prints go).
 */
export default function OutputPanel({ lines, scene }) {
  const [tab, setTab] = useState('output');
  const [sceneLog, setSceneLog] = useState('');

  const scenePath = scene?.path;
  const liveScene = scene?.status === 'running';
  useEffect(() => {
    if (tab !== 'scene' || !scenePath) return undefined;
    let cancelled = false;
    const load = () => getSceneLog(scenePath)
      .then((text) => { if (!cancelled) setSceneLog(text); })
      .catch(() => { if (!cancelled) setSceneLog('(noch kein Log für diese Szene)'); });
    load();
    const id = liveScene ? setInterval(load, LOG_POLL_MS) : null;
    return () => {
      cancelled = true;
      if (id) clearInterval(id);
    };
    // status changes (running -> done) reload once more, so the final lines are there too
  }, [tab, scenePath, liveScene, scene?.status, scene?.grasps_mtime]);

  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0 }}>
      <Tabs value={tab} onChange={(_e, value) => setTab(value)} sx={{ px: 1, borderBottom: 1, borderColor: 'divider' }}>
        <Tab value="output" label="Sampler-Ausgabe" />
        <Tab value="scene" label={scene ? `Log ${scene.name}` : 'Szenen-Log'} disabled={!scene} />
      </Tabs>
      {tab === 'output'
        ? <LogText text={lines.length ? lines.map((l) => l.line).join('\n') : 'Noch kein Sampling gestartet.'} />
        : <LogText text={sceneLog} />}
    </Card>
  );
}
