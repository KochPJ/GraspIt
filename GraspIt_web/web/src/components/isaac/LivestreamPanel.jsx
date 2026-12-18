import React, { useRef, useState } from 'react';
import {
  Box,
  Card,
  Chip,
  CircularProgress,
  IconButton,
  Tooltip,
  Typography,
} from '@mui/material';
import FullscreenIcon from '@mui/icons-material/Fullscreen';
import InfoOutlinedIcon from '@mui/icons-material/InfoOutlined';
import OpenInNewIcon from '@mui/icons-material/OpenInNew';
import RefreshIcon from '@mui/icons-material/Refresh';

const MODE_LABELS = { none: 'aus', webrtc: 'WebRTC', native: 'Native' };
const IPV4 = /^\d{1,3}(\.\d{1,3}){3}$/;

// The address the stream is reached on: the one this page was loaded from, when it is an IP the
// WebRTC client accepts (it refuses 127.0.0.1); otherwise the host's address as the graspsim
// container sees it (GRASPSIM_STREAM_HOST, or the interface with the default route).
function streamHost(apiHost) {
  const own = window.location.hostname;
  return IPV4.test(own) && !own.startsWith('127.') ? own : apiHost;
}

function Placeholder({ children, busy }) {
  return (
    <Box
      sx={{
        flex: 1, display: 'flex', flexDirection: 'column', alignItems: 'center', justifyContent: 'center',
        gap: 2, p: 3, textAlign: 'center', color: 'grey.400',
      }}
    >
      {busy && <CircularProgress size={32} sx={{ color: 'grey.500' }} />}
      <Typography variant="body2" sx={{ maxWidth: 520 }}>{children}</Typography>
    </Box>
  );
}

/**
 * Isaac Sim's WebRTC stream while a run streams: the player page public/livestream/index.html,
 * which has Kit render its whole window at the size of the frame - so the GUI fills the panel,
 * and follows it (a resized window or fullscreen reconnects at the new size).
 *
 * `status` is the status of an Isaac Sim service's API (graspsim, demo_recorder) with its
 * `livestream`; `service` names the service in the texts.
 */
export default function LivestreamPanel({ status, reachable, service }) {
  const [reloads, setReloads] = useState(0);
  const frame = useRef(null);
  const live = status?.livestream;
  const running = status?.state === 'running';
  const mode = running ? live?.mode : null;
  const host = live ? streamHost(live.host) : '';
  const url = host ? `/livestream/?server=${encodeURIComponent(host)}` : '';
  const showStream = mode === 'webrtc' && live.ready && !!url;

  let content;
  if (!reachable) {
    content = <Placeholder>{service}-Dienst nicht erreichbar.</Placeholder>;
  } else if (!running) {
    content = (
      <Placeholder>
        Der Livestream erscheint hier, sobald {service} mit Livestream „WebRTC“ läuft.
      </Placeholder>
    );
  } else if (mode === 'none') {
    content = <Placeholder>{service} läuft ohne Livestream.</Placeholder>;
  } else if (mode === 'native') {
    content = (
      <Placeholder busy={!live.ready}>
        Native-Stream: im Omniverse Streaming Client mit {host || 'diesem Rechner'} verbinden.
      </Placeholder>
    );
  } else if (!url) {
    content = (
      <Placeholder>
        Keine Adresse für den Stream gefunden – GRASPSIM_STREAM_HOST in .env setzen.
      </Placeholder>
    );
  } else if (!live.ready) {
    content = (
      <Placeholder busy>
        Isaac Sim startet … der Stream erscheint, sobald Kit ihn anbietet (meist 1–2 Minuten).
      </Placeholder>
    );
  } else {
    content = (
      <Box
        component="iframe"
        ref={frame}
        key={`${status.job_id}-${reloads}`}
        title="Isaac Sim Livestream"
        src={url}
        allow="autoplay; fullscreen"
        sx={{ flex: 1, minHeight: 0, width: '100%', border: 0, display: 'block' }}
      />
    );
  }

  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column', minHeight: 0, bgcolor: '#1F2124' }}>
      <Box
        sx={{
          display: 'flex', alignItems: 'center', gap: 1, px: 2, py: 0.5, bgcolor: 'background.paper',
          borderBottom: 1, borderColor: 'divider',
        }}
      >
        <Typography variant="subtitle2" color="text.secondary">Livestream</Typography>
        {mode && <Chip size="small" variant="outlined" label={MODE_LABELS[mode] || mode} />}
        {showStream && <Chip size="small" color="success" label="bereit" />}
        <Box sx={{ flex: 1 }} />
        <Tooltip
          title={`Der Browser braucht Zugang zu ${host || '<host>'}:49100 (Signalisierung) und den `
            + 'Medien-Ports 47995–48012 / 49000–49007 (TCP+UDP). Isaac Sim rendert sein Fenster in der '
            + 'Größe dieses Felds; bei einer neuen Größe verbindet der Stream neu.'}
        >
          <InfoOutlinedIcon fontSize="small" sx={{ color: 'text.secondary' }} />
        </Tooltip>
        <Tooltip title="Neu verbinden">
          <span>
            <IconButton size="small" disabled={!showStream} onClick={() => setReloads((n) => n + 1)}>
              <RefreshIcon fontSize="small" />
            </IconButton>
          </span>
        </Tooltip>
        <Tooltip title="Vollbild">
          <span>
            <IconButton size="small" disabled={!showStream} onClick={() => frame.current?.requestFullscreen()}>
              <FullscreenIcon fontSize="small" />
            </IconButton>
          </span>
        </Tooltip>
        <Tooltip title="In neuem Tab öffnen">
          <span>
            <IconButton size="small" disabled={!showStream} component="a" href={url} target="_blank" rel="noreferrer">
              <OpenInNewIcon fontSize="small" />
            </IconButton>
          </span>
        </Tooltip>
      </Box>
      {content}
    </Card>
  );
}
