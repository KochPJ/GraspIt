import React, { useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogTitle,
  Divider,
  MenuItem,
  Slider,
  TextField,
  Typography,
} from '@mui/material';
import CasinoIcon from '@mui/icons-material/Casino';
import { errorMessage } from '../api/client';
import { getObjectPreview } from '../api/sampler';
import PreviewRenderer, { contactAngles } from '../lib/previewRenderer';
import { VIEWS, decodeBase64 } from '../lib/viewport';
import ViewControls from './ViewControls';

const MAX_POINTS = 200000;      // backend's MAX_PREVIEW_POINTS
const POINTS_SLIDER = { min: 500, max: 50000, step: 500 };
const FRICTION_SLIDER = { min: 0, max: 1.5, step: 0.01 };
const FETCH_DEBOUNCE_MS = 300;

const deg = (rad) => `${((rad * 180) / Math.PI).toFixed(1)}°`;

function useDebounced(value, ms) {
  const [debounced, setDebounced] = useState(value);
  useEffect(() => {
    const id = setTimeout(() => setDebounced(value), ms);
    return () => clearTimeout(id);
  }, [value, ms]);
  return debounced;
}

function PreviewBody({
  scenePath, numPoints, friction, gripper, meshDetail, normalRadius, contactPoint, onChange, disabled,
}) {
  const containerRef = useRef(null);
  const rendererRef = useRef(null);
  const [index, setIndex] = useState(0);
  const [seed, setSeed] = useState(0);
  const [objects, setObjects] = useState([]);
  const [data, setData] = useState(null);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState('');
  const [projection, setProjection] = useState('perspective');
  const fittedFor = useRef('');

  const n = Number(numPoints);
  const pointsValid = numPoints !== '' && Number.isInteger(n) && n >= 1 && n <= MAX_POINTS;
  const mu = Number(friction);
  const frictionValid = friction !== '' && Number.isFinite(mu) && mu >= 0;
  const requestedPoints = useDebounced(pointsValid ? n : null, FETCH_DEBOUNCE_MS);

  useEffect(() => {
    const renderer = new PreviewRenderer(containerRef.current);
    rendererRef.current = renderer;
    return () => {
      renderer.dispose();
      rendererRef.current = null;
    };
  }, []);

  useEffect(() => {
    if (!scenePath || !requestedPoints) return undefined;
    const controller = new AbortController();
    setLoading(true);
    getObjectPreview(scenePath, index, requestedPoints, seed, gripper, controller.signal, meshDetail, normalRadius, contactPoint)
      .then((result) => {
        const renderer = rendererRef.current;
        setObjects(result.objects);
        renderer.setPoints(decodeBase64(result.points, Float32Array), result.objects[result.index].color);
        renderer.setPair(result.pair);
        // Framed again only for another object; more or fewer points, or another pair, keep the
        // view where it was turned to.
        const key = `${scenePath}|${index}`;
        if (fittedFor.current !== key) {
          renderer.fit(fittedFor.current ? null : VIEWS.iso);
          fittedFor.current = key;
        }
        setData(result);
        setError('');
      })
      .catch((e) => {
        if (!controller.signal.aborted) setError(errorMessage(e, 'Vorschau konnte nicht geladen werden'));
      })
      .finally(() => {
        if (!controller.signal.aborted) setLoading(false);
      });
    return () => controller.abort();
  }, [scenePath, index, requestedPoints, seed, gripper, meshDetail, normalRadius, contactPoint]);

  useEffect(() => {
    if (frictionValid) rendererRef.current?.setFriction(mu);
  }, [mu, frictionValid]);

  const pair = data?.pair;
  const angles = pair ? contactAngles(pair) : null;
  const halfAngle = Math.atan(frictionValid ? mu : 0);
  const passes = angles && angles.a1 < halfAngle && angles.a2 < halfAngle;
  const objectName = objects[index]?.name ?? '';

  return (
    <Box sx={{ flex: 1, minHeight: 0, display: 'flex', flexDirection: { xs: 'column', md: 'row' } }}>
      <Box sx={{ flex: 1, minHeight: 320, display: 'flex', flexDirection: 'column' }}>
        <Box sx={{ p: 1, display: 'flex', flexWrap: 'wrap', gap: 1, justifyContent: 'flex-end' }}>
          <ViewControls rendererRef={rendererRef} projection={projection} onProjectionChange={(value) => {
            setProjection(value);
            rendererRef.current?.setProjection(value);
          }}
          />
        </Box>
        <Box sx={{ position: 'relative', flex: 1, minHeight: 0 }}>
          <Box ref={containerRef} sx={{ position: 'absolute', inset: 0, cursor: 'grab', '&:active': { cursor: 'grabbing' } }} />
          {(loading || error) && (
            <Box sx={{
              position: 'absolute', inset: 0, display: 'flex', alignItems: 'center', justifyContent: 'center', pointerEvents: 'none',
            }}
            >
              {loading ? <CircularProgress /> : <Alert severity="error">{error}</Alert>}
            </Box>
          )}
        </Box>
      </Box>

      <Box sx={{
        width: { xs: '100%', md: 320 }, borderLeft: { md: 1 }, borderTop: { xs: 1, md: 0 }, borderColor: 'divider',
        p: 2, overflow: 'auto', display: 'flex', flexDirection: 'column', gap: 1.5,
      }}
      >
        <TextField
          select
          size="small"
          label="Objekt"
          value={objects.length ? index : ''}
          onChange={(e) => { setIndex(Number(e.target.value)); setSeed(0); }}
          disabled={!objects.length}
        >
          {objects.map((obj, i) => (
            <MenuItem key={obj.name} value={i}>
              <Box sx={{ width: 10, height: 10, borderRadius: 0.5, bgcolor: obj.color, mr: 1 }} />
              {obj.name}
            </MenuItem>
          ))}
        </TextField>

        <Divider />
        <Typography variant="subtitle2" color="text.secondary">Punkte pro Mesh</Typography>
        <TextField
          size="small"
          type="number"
          label="num_points"
          value={numPoints ?? ''}
          onChange={(e) => onChange('num_points', e.target.value)}
          disabled={disabled}
          error={!pointsValid}
          helperText={!pointsValid ? `Ganze Zahl von 1 bis ${MAX_POINTS} für die Vorschau` : undefined}
        />
        <Slider
          size="small"
          {...POINTS_SLIDER}
          value={pointsValid ? Math.min(Math.max(n, POINTS_SLIDER.min), POINTS_SLIDER.max) : POINTS_SLIDER.min}
          onChange={(_e, value) => onChange('num_points', String(value))}
          disabled={disabled}
        />

        <Divider />
        <Typography variant="subtitle2" color="text.secondary">Reibungskoeffizient</Typography>
        <TextField
          size="small"
          type="number"
          label="friction"
          value={friction ?? ''}
          onChange={(e) => onChange('friction', e.target.value)}
          disabled={disabled}
          error={!frictionValid}
          inputProps={{ step: 0.05 }}
        />
        <Slider
          size="small"
          {...FRICTION_SLIDER}
          value={frictionValid ? Math.min(mu, FRICTION_SLIDER.max) : 0}
          onChange={(_e, value) => onChange('friction', String(value))}
          disabled={disabled}
        />

        <Button variant="outlined" size="small" startIcon={<CasinoIcon />} onClick={() => setSeed((s) => s + 1)}>
          Anderes Punktpaar
        </Button>

        {data && !pair && (
          <Alert severity="info">Kein Kontaktpaar gefunden – ein anderes Objekt oder mehr Punkte versuchen.</Alert>
        )}
        {angles && (
          <Box sx={{ display: 'grid', gridTemplateColumns: '1fr auto', rowGap: 0.5, columnGap: 2 }}>
            <Typography variant="body2">Kegel-Halbwinkel arctan(μ)</Typography>
            <Typography variant="body2" sx={{ fontWeight: 600 }}>{deg(halfAngle)}</Typography>
            <Typography variant="body2">Winkel Normale ↔ Linie an p1</Typography>
            <Typography variant="body2" sx={{ fontWeight: 600 }} color={angles.a1 < halfAngle ? 'success.main' : 'error.main'}>
              {deg(angles.a1)}
            </Typography>
            <Typography variant="body2">Winkel Normale ↔ Linie an p2</Typography>
            <Typography variant="body2" sx={{ fontWeight: 600 }} color={angles.a2 < halfAngle ? 'success.main' : 'error.main'}>
              {deg(angles.a2)}
            </Typography>
            <Typography variant="body2">Abstand p1 – p2</Typography>
            <Typography
              variant="body2"
              sx={{ fontWeight: 600 }}
              color={angles.distance < data.gripper_width ? 'text.primary' : 'error.main'}
            >
              {(angles.distance * 1000).toFixed(1)} mm
            </Typography>
          </Box>
        )}
        {angles && (
          <Alert severity={passes ? 'success' : 'error'}>
            {passes
              ? 'Antipodal-Bedingung erfüllt – dieses Paar würde als Griffkandidat geprüft.'
              : 'Antipodal-Bedingung nicht erfüllt – der Sampler verwirft dieses Paar.'}
            {angles.distance >= data.gripper_width && ` Außerdem breiter als der Greifer (${data.gripper_width * 1000} mm).`}
          </Alert>
        )}
        {disabled && <Typography variant="caption" color="text.secondary">Während eines Laufs nicht änderbar.</Typography>}

        <Divider />
        <Typography variant="caption" color="text.secondary">
          <b>Punkte:</b> so dicht tastet der Sampler die Oberfläche von {objectName || 'jedem Objekt'} ab – jeder
          Griffkandidat beginnt an einem dieser Punkte, und der zweite Kontakt ist der Punkt, der dem Austritt
          entlang der Normalen am nächsten liegt.
        </Typography>
        <Typography variant="caption" color="text.secondary">
          <b>Reibung:</b> die Kegel haben ihre Spitze im Kontaktpunkt und öffnen sich entlang der Normalen ins
          Objekt, mit dem Halbwinkel arctan(μ). Grün: die Verbindungslinie liegt im Kegel, rot: außerhalb. Nur
          wenn beide grün sind, prüft der Sampler das Paar weiter.
        </Typography>
      </Box>
    </Box>
  );
}

/**
 * A help for choosing num_points and friction: one object of the selected scene as the point
 * cloud the sampler draws on it, and a contact pair with its two friction cones. The fields
 * here are the form's own - what is set here is what Start uses.
 */
export default function PointsFrictionDialog({
  open, onClose, scenePath, sceneName, numPoints, friction, gripper, meshDetail, normalRadius, contactPoint, onChange, disabled,
}) {
  return (
    <Dialog open={open} onClose={onClose} maxWidth="lg" fullWidth PaperProps={{ sx: { height: '85vh' } }}>
      <DialogTitle sx={{ pb: 1 }}>
        Punkte pro Mesh & Reibungskoeffizient
        {sceneName && <Typography component="span" color="text.secondary" sx={{ ml: 1 }}>– {sceneName}</Typography>}
      </DialogTitle>
      <DialogContent dividers sx={{ p: 0, display: 'flex' }}>
        {scenePath
          ? (
            <PreviewBody
              scenePath={scenePath}
              numPoints={numPoints}
              friction={friction}
              gripper={gripper}
              meshDetail={meshDetail}
              normalRadius={normalRadius}
              contactPoint={contactPoint}
              onChange={onChange}
              disabled={disabled}
            />
          )
          : <Typography color="text.secondary" sx={{ p: 3 }}>Erst eine Szene auswählen.</Typography>}
      </DialogContent>
      <DialogActions>
        <Button onClick={onClose}>Schließen</Button>
      </DialogActions>
    </Dialog>
  );
}
