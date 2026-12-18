import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  Alert,
  Box,
  Button,
  Card,
  CardContent,
  Chip,
  CircularProgress,
  Dialog,
  DialogActions,
  DialogContent,
  DialogContentText,
  DialogTitle,
  FormControl,
  FormControlLabel,
  InputLabel,
  MenuItem,
  Select,
  Stack,
  Switch,
  TextField,
  ToggleButton,
  ToggleButtonGroup,
  Tooltip,
  Typography,
} from '@mui/material';
import {
  buildCameraStreamUrl,
  detectGrasp,
  getPlaneZ,
  setPlaneZ,
  graspYaw,
  instrumentGrasps,
  moveToPixel,
  pixelToBase,
  startInstruments,
} from '../api/dataAcquis';
import GraspRoiOverlay, { normaliseRoi, renderedRect } from './GraspRoiOverlay';
import ContainerDialog from './ContainerDialog';

// Only the CirLog camera is calibrated against the robot base and has a reprojection
// service behind it (cirlog_camera/pixel_to_base_node). Keep in sync with the key used in
// DEFAULT_CAMERA_TOPICS in api_server.py.
const TARGETABLE_CAMERA = 'cirlog';

// The search region is worth keeping across reloads: it describes the physical work area
// under the camera, which changes far less often than the browser tab lives.
const ROI_STORAGE_KEY = 'steribot.cirlog.graspRoi';

function loadStoredRoi() {
  try {
    const raw = window.localStorage.getItem(ROI_STORAGE_KEY);
    if (!raw) return null;
    const v = JSON.parse(raw);
    return typeof v?.width === 'number' && v.width > 0 ? v : null;
  } catch {
    return null;
  }
}

/**
 * Map a click on a scaled <img> back to a pixel in the source image.
 *
 * The stream is rendered with objectFit:'contain', which scales the image by the smaller
 * of the two axis ratios and centres it, leaving letterbox bars on the other axis. So the
 * event's offsetX/offsetY are wrong twice over: they include the bar, and they are in
 * display pixels rather than image pixels. Both have to be undone or the robot is told to
 * go somewhere tens of millimetres off.
 *
 * Returns null for clicks that land in a letterbox bar (no pixel there), otherwise
 * { u, v } in source-image pixels plus { leftPct, topPct } for positioning an overlay.
 */
export function pixelFromClick(event, img) {
  const { naturalWidth, naturalHeight } = img;
  if (!naturalWidth || !naturalHeight) return null;

  const rect = img.getBoundingClientRect();
  if (!rect.width || !rect.height) return null;

  const scale = Math.min(rect.width / naturalWidth, rect.height / naturalHeight);
  const renderedWidth = naturalWidth * scale;
  const renderedHeight = naturalHeight * scale;
  const barX = (rect.width - renderedWidth) / 2;
  const barY = (rect.height - renderedHeight) / 2;

  const x = event.clientX - rect.left - barX;
  const y = event.clientY - rect.top - barY;
  if (x < 0 || y < 0 || x >= renderedWidth || y >= renderedHeight) return null;

  return {
    u: x / scale,
    v: y / scale,
    leftPct: ((x + barX) / rect.width) * 100,
    topPct: ((y + barY) / rect.height) * 100,
  };
}

const fmtMm = (v) => (typeof v === 'number' ? v.toFixed(1) : '-');

/**
 * Is a {u, v} pixel inside a polygon of {u, v} corners?
 *
 * Even-odd ray cast — the same test the backend runs on the reprojected footprint, but done here
 * on the DRAWN pixels, because this answers "did the operator click inside that shape on screen",
 * which is a question about the picture rather than about the bench.
 */
export function pointInPolygon(pixel, polygon) {
  if (!pixel || !polygon || polygon.length < 3) return false;
  let inside = false;
  for (let i = 0; i < polygon.length; i += 1) {
    const a = polygon[i];
    const b = polygon[(i + 1) % polygon.length];
    if ((a.v > pixel.v) !== (b.v > pixel.v)) {
      const t = (pixel.v - a.v) / (b.v - a.v);
      if (pixel.u < a.u + t * (b.u - a.u)) inside = !inside;
    }
  }
  return inside;
}

/** Shoelace area in square pixels, sign-free — corners may be clicked either way round. */
export function polygonArea(polygon) {
  if (!polygon || polygon.length < 3) return 0;
  let total = 0;
  for (let i = 0; i < polygon.length; i += 1) {
    const a = polygon[i];
    const b = polygon[(i + 1) % polygon.length];
    total += a.u * b.v - b.u * a.v;
  }
  return Math.abs(total) / 2;
}

/**
 * The four corners of a grasp rectangle, from its centre, angle and size.
 *
 * The overlay draws grasps as polygons, and grasp_transformer's own answer carries the corners.
 * The scene store does not keep them — it stores the grasp that a pick actually needs (centre,
 * angle, opening) and corners are pure presentation, derivable from those three. So they are
 * derived here rather than widened into the stored scene and the ROS message.
 *
 * Order matches GraspRect.corners: [0]->[1] runs along `angle`, i.e. the direction the jaws
 * travel, which is what makes the heavy end-bars land on the finger faces.
 */
export function graspCorners({ u, v, angle, width, height }) {
  const cos = Math.cos(angle);
  const sin = Math.sin(angle);
  const halfW = width / 2;
  const halfH = height / 2;
  return [
    [-halfW, -halfH], [halfW, -halfH], [halfW, halfH], [-halfW, halfH],
  ].map(([dx, dy]) => ({
    u: u + dx * cos - dy * sin,
    v: v + dx * sin + dy * cos,
  }));
}

// Matches MIN_CONTAINER_AREA_PX in api_server.py. Checked here too so four near-collinear clicks
// are refused before a naming dialog opens, rather than after the operator has typed one.
const MIN_CONTAINER_AREA_PX = 400;
const CONTAINER_CORNERS = 4;

// A manual press that moves less than this on screen is a click, not a direction — a hand never
// releases exactly where it pressed, and a 2 px wobble must not swing the wrist.
const MIN_AIM_DRAG_PX = 8;

/** The line the jaws lie along — the dragged direction — from a grasp angle, in degrees. */
const jawAxisDeg = (angle) => ((angle - Math.PI / 2) * 180 / Math.PI).toFixed(0);

/** Are two polygons the same, to within a pixel? Used to skip no-op saves after a handle click. */
export function samePolygon(a, b) {
  if (!a || !b || a.length !== b.length) return false;
  return a.every((pt, i) => Math.abs(pt.u - b[i].u) < 1 && Math.abs(pt.v - b[i].v) < 1);
}

/** Vertex average of a polygon — matches polygon_center() in scene_store.py. */
export function polygonCentre(polygon) {
  return {
    u: polygon.reduce((sum, pt) => sum + pt.u, 0) / polygon.length,
    v: polygon.reduce((sum, pt) => sum + pt.v, 0) / polygon.length,
  };
}

// A 1x1 transparent GIF. Pointing an <img> at it drops the MJPEG connection it was holding: each
// stream keeps one HTTP connection open for as long as it is displayed, and a browser allows only
// about six per host. With the ALL grid showing five, plus the demo tab's two, the next stream
// would queue for ever — which looks exactly like a camera that stopped working.
const BLANK_IMAGE = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';

export default function CameraStreamCard({
  cameras,
  selected,
  onSelect,
  // False while another tab is in front. The card stays mounted with all its state; only the
  // streams stop, and start again on the way back.
  active = true,
  containers = [],
  selectedContainerId = '',
  onSelectContainer,
  onSaveContainer,
  // Live preview while a corner is dragged: the parent swaps the shape in its own list so the
  // outline follows the cursor without a request per frame. onReshapeContainer commits it once,
  // on release.
  onPreviewContainer,
  onReshapeContainer,
  // False with DATA_ACQUIS_ROBOT=0. Everything this card does beyond showing the stream —
  // clicking a pixel to move there, grasp detection, drawing Ablageorte, the scene overlay —
  // goes through the arm or the CirLog-to-base calibration, so it all hangs off canTarget,
  // and this turns canTarget off wholesale.
  robotEnabled = true,
  reprojectionReady = true,
  // The stored scene: the last detection whoever ran it. Lets a detection triggered outside this
  // card — a voice command saying "mach eine Erkennung" — show up on the operator's screen
  // instead of leaving them looking at a picture that no longer matches the bench.
  sceneObjects = [],
  onClearScene,
  sceneRevision = 0,
  // What the scene believes is in the gripper. Shown because a detection box disappearing
  // mid-session otherwise has no visible explanation — the instrument was picked up, so it is
  // no longer on the bench and no longer drawn.
  heldObject = null,
  // The search region as the SERVER has it. Dragging a box now saves it there, so it survives
  // this browser and is what a voice command detects over.
  serverRegion = null,
  onSaveRegion,
}) {
  const hasCameras = cameras.length > 0;
  const [viewMode, setViewMode] = useState('single');
  const [focusedCamera, setFocusedCamera] = useState('');

  // Pixel targeting state. `target` holds the backend's reprojection answer plus the
  // overlay position of the click that produced it.
  const [target, setTarget] = useState(null);
  const [targeting, setTargeting] = useState(false);
  const [targetError, setTargetError] = useState('');
  const [moving, setMoving] = useState(false);

  // Targeting mode. 'manual' is press-and-drag: the press picks the pixel, the drag (if any) the
  // line the jaws lie along — the operator standing in for the detector's grasp angle.
  // 'grasp' asks the detector where to go instead of the operator. The move itself is the
  // same code path either way — only the source of the pixel and angle differs.
  //
  // 'containers' is not a targeting mode at all: nothing there can move the robot. It reuses the
  // same drag because a container is drawn exactly like a search region — what differs is that
  // the rectangle is named, reprojected and kept, rather than being a per-request parameter.
  const [mode, setMode] = useState('manual');
  const [roi, setRoi] = useState(loadStoredRoi);
  const [dragRoi, setDragRoi] = useState(null);
  const dragStart = useRef(null);
  // Manual press in progress: the pressed pixel plus the screen position it was pressed at. The
  // drag is measured on screen so it keeps its direction even over a letterbox bar. `dragAim` is
  // the live preview; once released the aim travels with `target`.
  const manualDrag = useRef(null);
  const [dragAim, setDragAim] = useState(null);
  // The last released manual aim, kept on the picture after its dialog closes, and the grasping
  // pose saved from it. Saving exists because the picture does not stay usable: once the arm is
  // driven over the bench it hides the very instrument it is about to pick. A saved pose needs no
  // picture — pixel_to_base reprojects from calibration and camera_info alone — so it can still be
  // executed with the view blocked.
  //
  // Deliberately NOT persisted across reloads, for the same reason Plane Z is not: a pose left
  // over from a bench that has since been rearranged would send the jaws onto something else.
  const [lastAim, setLastAim] = useState(null);
  const [savedPose, setSavedPose] = useState(null);
  const [grasps, setGrasps] = useState([]);
  // Instrument detections from the camera's own detector, each carrying the grasps found
  // inside its box. Kept alongside `grasps` rather than replacing it: the flat list is
  // what selection, reprojection and the move path already consume, so per-object
  // detection stays additive and the manual single-ROI flow is untouched.
  const [instruments, setInstruments] = useState([]);
  const [selectedGrasp, setSelectedGrasp] = useState(-1);
  const [detecting, setDetecting] = useState(false);
  const [detectMsg, setDetectMsg] = useState('');
  // Rotate the wrist to match the grasp. On by default — a grasp the jaws cannot close
  // on is not much use — but switchable, so the old position-only behaviour stays
  // reachable if an alignment ever looks wrong on the shop floor.
  const [alignToGrasp, setAlignToGrasp] = useState(true);
  const [yawPreview, setYawPreview] = useState(null);

  // Work-plane height, in MILLIMETRES for the operator (the rest of the GUI talks mm; the
  // API takes metres). This MIRRORS pixel_to_base_node's plane_z — it does not shadow it.
  // Committing an edit writes that parameter, so the new height reaches every reprojection,
  // every clicked move and every spoken task chain alike.
  //
  // It used to be a private copy that merely rode along on this card's own requests, which
  // is why a voice command went on descending to the launch height however this box was set:
  // a spoken chain carries no pixel and no height, and never saw it.
  //
  // Because it is now the node's value, it DOES survive a reload — there is nothing local
  // left to reset. What a reload used to protect against, a height left over from yesterday,
  // is instead shown: the field turns orange and offers "reset" whenever it differs from the
  // height the node was launched with.
  //
  // `planeZDraft` is what is in the box while it is being typed; `planeZmm` is what the node
  // confirmed. They differ only between a keystroke and the blur/Enter that commits, so a
  // half-typed "-3" never becomes a work-plane height.
  const [planeZmm, setPlaneZmm] = useState(null);
  const [planeZDraft, setPlaneZDraft] = useState('');
  const [planeZConfiguredMm, setPlaneZConfiguredMm] = useState(null);
  const [planeZBusy, setPlaneZBusy] = useState(false);
  const [planeZError, setPlaneZError] = useState('');

  // One place to take the backend at its word, used by the initial read and by every write:
  // the box shows what the node holds, never what was typed at it.
  const applyPlaneZ = useCallback((r) => {
    const mm = typeof r?.plane_z === 'number' ? Math.round(r.plane_z * 1000 * 10) / 10 : null;
    setPlaneZmm(mm);
    setPlaneZDraft(mm === null ? '' : String(mm));
    if (typeof r?.configured_plane_z === 'number') {
      setPlaneZConfiguredMm(Math.round(r.configured_plane_z * 1000 * 10) / 10);
    }
  }, []);

  useEffect(() => {
    let cancelled = false;
    getPlaneZ().then((r) => { if (!cancelled) applyPlaneZ(r); }).catch(() => {});
    return () => { cancelled = true; };
  }, [applyPlaneZ]);

  // Nothing moves now, but this is the height the tool will come down to next — including
  // for a command nobody is watching — so a refusal is shown rather than swallowed, and the
  // box snaps back to what the node actually holds.
  const commitPlaneZ = useCallback(async (mm) => {
    const revert = () => setPlaneZDraft(planeZmm === null ? '' : String(planeZmm));
    if (mm === null || !Number.isFinite(mm) || mm === planeZmm) {
      revert();
      return;
    }
    setPlaneZBusy(true);
    setPlaneZError('');
    try {
      applyPlaneZ(await setPlaneZ(mm / 1000));
    } catch (err) {
      setPlaneZError(err?.response?.data?.detail || err.message
        || 'could not move the work plane');
      revert();
    } finally {
      setPlaneZBusy(false);
    }
  }, [applyPlaneZ, planeZmm]);

  // Metres, sent explicitly with each reprojection so a saved aim can pin the height it was
  // taken at (see aimAt). Same number the node holds, so live clicks are unaffected by it.
  const planeZ = planeZmm === null ? null : planeZmm / 1000;
  const planeZMoved = planeZmm !== null && planeZConfiguredMm !== null
    && Math.abs(planeZmm - planeZConfiguredMm) > 0.05;

  // Container editing. `pendingContainer` holds a freshly dragged rectangle (and, when
  // re-dragging over an existing one, the id it should replace) until the operator names it —
  // the rectangle is not sent anywhere until then, so an accidental drag costs nothing.
  const [pendingContainer, setPendingContainer] = useState(null);
  // Corners clicked so far for a new Ablageort, and where the cursor is, so the shape can be
  // seen closing as it is drawn. Null when not drawing one.
  const [draftPolygon, setDraftPolygon] = useState([]);
  const [draftCursor, setDraftCursor] = useState(null);
  const [draftError, setDraftError] = useState('');
  // A corner or whole-shape drag in progress on an existing Ablageort.
  const dragHandle = useRef(null);

  // Scene revision THIS card's own detection produced. When the stored scene's revision differs,
  // something else changed the bench since - a voice-triggered detection, or a pick that removed
  // an instrument - and what is held locally is a picture of a bench that no longer exists.
  const [localRevision, setLocalRevision] = useState(0);

  // Geometry of the rendered picture, so the overlay can line up with it.
  const imgRef = useRef(null);
  const [geom, setGeom] = useState(null);
  const syncGeom = useCallback(() => setGeom(renderedRect(imgRef.current)), []);

  useEffect(() => {
    if (roi) window.localStorage.setItem(ROI_STORAGE_KEY, JSON.stringify(roi));
    else window.localStorage.removeItem(ROI_STORAGE_KEY);
  }, [roi]);

  // Adopt the server's region when this browser has none of its own — a different laptop, or a
  // cleared cache, should still show the region the robot is actually detecting over. Only when
  // local is empty, so it never yanks a region out from under someone mid-session.
  useEffect(() => {
    const rect = serverRegion?.rect_px;
    if (rect && !roi) setRoi(rect);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [serverRegion]);

  const handleViewModeChange = (e, next) => {
    if (next) setViewMode(next);
  };

  useEffect(() => {
    if (!cameras.some((cam) => cam.name === focusedCamera)) {
      setFocusedCamera(cameras[0]?.name || '');
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [cameras]);

  const filmstripCameras = cameras.filter((cam) => cam.name !== focusedCamera);
  const focusedCam = cameras.find((cam) => cam.name === focusedCamera);

  // Which camera the big picture is currently showing, in either view mode.
  const shownCamera = viewMode === 'single' ? selected : focusedCamera;
  const canTarget = robotEnabled && shownCamera === TARGETABLE_CAMERA;

  // The card resizes on view-mode changes and layout reflows, not just on window
  // resize, and a stale geometry silently offsets every overlay from the picture.
  useEffect(() => {
    syncGeom();
    window.addEventListener('resize', syncGeom);
    const el = imgRef.current;
    const observer = el && typeof ResizeObserver !== 'undefined'
      ? new ResizeObserver(syncGeom)
      : null;
    if (observer && el) observer.observe(el);
    return () => {
      window.removeEventListener('resize', syncGeom);
      observer?.disconnect();
    };
  }, [syncGeom, viewMode, shownCamera]);

  // --- grasp mode: drag out the search region; container mode: place four corners ------
  //
  // Two different gestures on purpose. A search region is a box, and dragging one is the fastest
  // way to say "look in here". An Ablageort is a patch of the physical bench, and the camera sees
  // the bench at an angle — so a rectangle down there arrives on screen as a TRAPEZOID, which a
  // dragged box can never trace. Four clicks can.
  const drawingEnabled = mode === 'grasp' || (mode === 'containers' && reprojectionReady);
  const drawingContainer = mode === 'containers' && draftPolygon.length > 0;

  const cancelDraft = useCallback(() => {
    setDraftPolygon([]);
    setDraftCursor(null);
    setDraftError('');
  }, []);

  // Esc abandons a half-drawn shape, Backspace takes back the last corner. Both are what anyone
  // reaches for, and without them a mis-click means starting the whole shape again.
  useEffect(() => {
    if (mode !== 'containers') return undefined;
    const onKey = (event) => {
      if (event.key === 'Escape') { cancelDraft(); onSelectContainer?.(''); }
      else if (event.key === 'Backspace' && draftPolygon.length) {
        event.preventDefault();
        setDraftPolygon((pts) => pts.slice(0, -1));
        setDraftError('');
      }
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [mode, draftPolygon.length, cancelDraft, onSelectContainer]);

  // Leaving container mode must not strand a half-drawn shape on the picture.
  useEffect(() => { if (mode !== 'containers') cancelDraft(); }, [mode, cancelDraft]);

  const openContainerDialog = (polygon, existing) => {
    const img = imgRef.current;
    setPendingContainer({
      polygon,
      imageWidth: img?.naturalWidth || 0,
      imageHeight: img?.naturalHeight || 0,
      id: existing?.id,
      name: existing?.name || '',
      place_height_m: existing?.place_height_m,
    });
  };

  // Grabbing a corner handle, or the body of the selected Ablageort, starts a live drag. The
  // shape is only sent to the backend on release, so a drag costs one save, not one per pixel.
  const beginCornerDrag = (containerId, cornerIndex, event) => {
    const container = containers.find((c) => c.id === containerId);
    const pixel = pixelFromClick(event, imgRef.current);
    if (!container || !pixel) return;
    dragHandle.current = {
      id: containerId, cornerIndex, origin: pixel,
      polygon: container.polygon_px.map((pt) => ({ ...pt })),
    };
    setDraftError('');
  };

  const beginBodyDrag = (containerId, event) => {
    const container = containers.find((c) => c.id === containerId);
    const pixel = pixelFromClick(event, imgRef.current);
    if (!container || !pixel) return;
    dragHandle.current = {
      id: containerId, cornerIndex: null, origin: pixel,
      polygon: container.polygon_px.map((pt) => ({ ...pt })),
    };
    setDraftError('');
  };

  const draggedPolygon = (handle, pixel) => {
    const du = pixel.u - handle.origin.u;
    const dv = pixel.v - handle.origin.v;
    return handle.cornerIndex === null
      ? handle.polygon.map((pt) => ({ u: pt.u + du, v: pt.v + dv }))
      : handle.polygon.map((pt, i) => (i === handle.cornerIndex
        ? { u: pixel.u, v: pixel.v } : pt));
  };

  // The picture is scaled uniformly (objectFit:'contain'), so an angle on screen is the same angle
  // in the image and only the length needs converting.
  const aimFromDrag = (drag, event) => {
    const dx = event.clientX - drag.x;
    const dy = event.clientY - drag.y;
    const screenLength = Math.hypot(dx, dy);
    return {
      u: drag.pixel.u,
      v: drag.pixel.v,
      // The drag is the line the jaws lie along. `angle` is the grasp angle the backend takes —
      // the direction they CLOSE along, as in GraspRect.angle — so a quarter turn from the drag.
      angle: screenLength >= MIN_AIM_DRAG_PX ? Math.atan2(dy, dx) + Math.PI / 2 : null,
      length: screenLength / (geom?.scale || 1),
    };
  };

  const handleMouseDown = (event) => {
    if (mode === 'manual') {
      if (!canTarget || targeting || moving || event.button !== 0) return;
      const pixel = pixelFromClick(event, event.currentTarget);
      if (!pixel) return; // letterbox bar, not part of the image
      manualDrag.current = { pixel, x: event.clientX, y: event.clientY };
      setDragAim({ u: pixel.u, v: pixel.v, angle: null, length: 0 });
      return;
    }
    if (!canTarget || !drawingEnabled || detecting || moving || pendingContainer) return;
    if (mode === 'containers') return;   // container mode acts on click and on handle drags
    const pixel = pixelFromClick(event, event.currentTarget);
    if (!pixel) return;
    dragStart.current = pixel;
    setDragRoi(null);
  };

  const handleMouseMove = (event) => {
    if (mode === 'manual') {
      if (manualDrag.current) setDragAim(aimFromDrag(manualDrag.current, event));
      return;
    }
    const pixel = pixelFromClick(event, event.currentTarget);
    if (mode === 'containers') {
      if (dragHandle.current && pixel) {
        // Live preview of the drag, shown through the container list this card was given so the
        // shape follows the cursor without a round trip per frame.
        const moved = draggedPolygon(dragHandle.current, pixel);
        onPreviewContainer?.(dragHandle.current.id, moved);
      } else if (draftPolygon.length && pixel) {
        setDraftCursor(pixel);
      }
      return;
    }
    if (!dragStart.current || !pixel) return;
    const img = event.currentTarget;
    setDragRoi(normaliseRoi(dragStart.current, pixel, img.naturalWidth, img.naturalHeight));
  };

  const handleMouseUp = (event) => {
    if (mode === 'manual') {
      const drag = manualDrag.current;
      manualDrag.current = null;
      setDragAim(null);
      if (drag) aimAt(drag.pixel, aimFromDrag(drag, event));
      return;
    }
    if (mode === 'containers') {
      const handle = dragHandle.current;
      dragHandle.current = null;
      const pixel = pixelFromClick(event, event.currentTarget);
      if (handle) {
        // A reshape or a move. Keeps the id, so anything already referring to this Ablageort —
        // including an object recorded as lying in it — stays valid.
        const moved = pixel ? draggedPolygon(handle, pixel) : handle.polygon;
        if (!pixel || samePolygon(moved, handle.polygon)) {
          // Released outside the picture, or a click on a handle that moved nothing. Put the
          // outline back and save nothing — a save here would be a no-op round trip that still
          // re-runs five reprojections.
          onPreviewContainer?.(handle.id, handle.polygon);
          return;
        }
        if (polygonArea(moved) < MIN_CONTAINER_AREA_PX) {
          onPreviewContainer?.(handle.id, handle.polygon);
          setDraftError('That would flatten the Ablageort — the corners must enclose an area.');
          return;
        }
        onReshapeContainer?.(containers.find((c) => c.id === handle.id), moved);
        return;
      }
      if (!pixel) return;
      if (draftPolygon.length === 0) {
        // Not drawing yet: a click selects whatever it landed in, and only starts a new shape on
        // bare bench. Otherwise the first click of every new Ablageort would also deselect,
        // and clicking an existing one to adjust it would begin a shape on top of it.
        const hit = containers.find((c) => pointInPolygon(pixel, c.polygon_px));
        if (hit) { onSelectContainer?.(hit.id); return; }
        onSelectContainer?.('');
      }
      const next = [...draftPolygon, pixel];
      if (next.length < CONTAINER_CORNERS) {
        setDraftPolygon(next);
        setDraftError('');
        return;
      }
      if (polygonArea(next) < MIN_CONTAINER_AREA_PX) {
        // Refused here rather than after a name has been typed and a request round-tripped.
        setDraftPolygon([]);
        setDraftCursor(null);
        setDraftError('Those four points enclose almost nothing. Try again, wider apart.');
        return;
      }
      cancelDraft();
      // A shape drawn over an existing one replaces it and keeps its id, rather than stacking a
      // second Ablageort on the same bench — overlapping containers would make "which one is
      // this instrument in" ambiguous.
      const overlapping = containers.find((c) => pointInPolygon(polygonCentre(next), c.polygon_px)
        || c.polygon_px.some((pt) => pointInPolygon(pt, next)));
      openContainerDialog(next, overlapping);
      return;
    }
    if (!dragStart.current) return;
    dragStart.current = null;
    if (dragRoi) {
      setRoi(dragRoi);
      // Tell the robot, not just this browser. Drawing the box IS how an operator says where the
      // work area is — until this call existed the region reached the server only as a side
      // effect of pressing Detect instruments, so a freshly drawn region still left a voice
      // command failing with "no detection region has been set".
      const img = imgRef.current;
      if (img?.naturalWidth) {
        onSaveRegion?.(dragRoi, img.naturalWidth, img.naturalHeight);
      }
      // The old grasps were found in a different region; keeping them on screen would
      // invite clicking one that no longer means anything. Same for the boxes they
      // belong to.
      setGrasps([]);
      setInstruments([]);
      setSelectedGrasp(-1);
      setDetectMsg('');
      setYawPreview(null);
    }
    setDragRoi(null);
  };

  const runDetect = async () => {
    if (detecting || moving) return;
    setDetecting(true);
    setTargetError('');
    setGrasps([]);
    setInstruments([]);
    setSelectedGrasp(-1);
    setYawPreview(null);
    try {
      const res = await detectGrasp(roi);
      setGrasps(res.grasps || []);
      setDetectMsg(
        res.grasps?.length
          ? `${res.grasps.length} grasp(s) — click one, or use the best`
          : 'No grasp found in this region. Try a lower threshold or a different region.');
    } catch (err) {
      setTargetError(err?.response?.data?.detail || err.message || 'Detection failed');
      setDetectMsg('');
    } finally {
      setDetecting(false);
    }
  };

  // Detect the instruments first, then a grasp inside each one. The search region still
  // comes from the operator's drag — it bounds what the camera's detector looks at — but
  // within it the objects are found automatically instead of being one hand-drawn box.
  const runDetectInstruments = async () => {
    if (detecting || moving) return;
    const img = imgRef.current;
    if (!img?.naturalWidth) return;

    setDetecting(true);
    setTargetError('');
    setGrasps([]);
    setInstruments([]);
    setSelectedGrasp(-1);
    setYawPreview(null);
    try {
      // Starting is idempotent from the GUI's point of view — the backend restarts the
      // camera's pipeline — so the region can be re-dragged and re-run freely.
      await startInstruments(roi, img.naturalWidth, img.naturalHeight);
      const res = await instrumentGrasps({});
      const found = res.instruments || [];
      setInstruments(found);

      // Flatten into the existing grasp list, tagging each with its parent so the overlay
      // can colour-match it and the label can read "2.1" rather than "#4".
      const flat = [];
      found.forEach((inst, instrumentIndex) => {
        (inst.grasps || []).forEach((g, graspIndex) => {
          flat.push({ ...g, instrumentIndex, graspIndex });
        });
      });
      setGrasps(flat);

      setLocalRevision(res.objects_revision || 0);

      const withGrasps = found.filter((i) => (i.grasps || []).length).length;
      setDetectMsg(
        found.length
          ? `${found.length} instrument(s), ${flat.length} grasp(s) on ${withGrasps} of them`
          + (res.truncated ? ` — ${res.truncated} more not searched` : '')
          : 'No instruments found in this region.');
    } catch (err) {
      setTargetError(err?.response?.data?.detail || err.message || 'Detection failed');
      setDetectMsg('');
    } finally {
      setDetecting(false);
    }
  };

  // Reproject a grasp centre exactly as a manual click would be — same endpoint, same
  // confirm dialog, same move. The detector only replaces where the pixel came from.
  const targetPixel = useCallback(async (u, v) => {
    if (!geom) return;
    setTargeting(true);
    setTargetError('');
    try {
      const result = await pixelToBase(u, v, planeZ);
      setTarget({
        ...result,
        leftPct: ((geom.left + u * geom.scale) / (geom.left * 2 + geom.width)) * 100,
        topPct: ((geom.top + v * geom.scale) / (geom.top * 2 + geom.height)) * 100,
      });
    } catch (err) {
      setTargetError(err?.response?.data?.detail || err.message || 'Reprojection failed');
      setTarget(null);
    } finally {
      setTargeting(false);
    }
  }, [geom, planeZ]);

  // A detection run elsewhere — a voice command saying "mach eine Erkennung" — replaces the
  // scene. Anything this card found belongs to a picture of a bench that has since been
  // re-scanned, so drop it: leaving it up invites clicking a grasp on an instrument that has
  // already been moved.
  //
  // Only the INSTRUMENT results are stale. A plain "Detect" searches the drawn region and never
  // touches the scene, so its grasps (which carry no instrumentIndex) are still about the frame
  // the operator is looking at and must survive.
  const staleLocal = Boolean(sceneRevision) && sceneRevision !== localRevision;
  useEffect(() => {
    if (!staleLocal) return;
    setInstruments([]);
    setGrasps((current) => current.filter((g) => !Number.isInteger(g.instrumentIndex)));
    setSelectedGrasp(-1);
    setYawPreview(null);
  }, [staleLocal, sceneRevision]);

  // Local results win while there are any; the stored scene fills in otherwise. That covers all
  // three cases with one rule: a fresh page load shows the persisted detection without the
  // operator pressing anything, a local detection takes over, and a detection run elsewhere
  // reappears once the stale local one has been cleared above.
  const sceneGrasps = sceneObjects.flatMap((o, instrumentIndex) => (o.grasp
    ? [{ ...o.grasp, corners: graspCorners(o.grasp), instrumentIndex, graspIndex: 0 }]
    : []));
  const shownInstruments = instruments.length ? instruments : sceneObjects;
  const shownGrasps = grasps.length ? grasps : sceneGrasps;

  const handleSelectGrasp = (index) => {
    const g = shownGrasps[index];
    if (!g || targeting || moving) return;
    setSelectedGrasp(index);
    setYawPreview(null);
    targetPixel(g.u, g.v);
    // Dry run, purely so the dialog can state the wrist angle before the operator
    // commits. A failure here must not block the move, so it only clears the preview.
    graspYaw(g.u, g.v, g.angle, planeZ)
      .then(setYawPreview)
      .catch(() => setYawPreview(null));
  };

  // A released manual press. The aim rides along on `target`, so the confirm dialog, the overlay
  // and the move all read the same angle the operator saw while dragging.
  // Dry run of the wrist yaw, for the dialog only, as for a detected grasp; a failure must not
  // block the move.
  const previewAimYaw = (u, v, aim) => {
    setYawPreview(null);
    if (aim.angle === null) return;
    graspYaw(u, v, aim.angle, aim.planeZ)
      .then(setYawPreview)
      .catch(() => setYawPreview(null));
  };

  const aimAt = async (pixel, dragged) => {
    // The work plane travels with the aim, so a saved pose executes at the height it was aimed
    // at even if Plane Z has been changed since.
    const aim = { ...dragged, planeZ };
    setTargeting(true);
    setTargetError('');
    previewAimYaw(pixel.u, pixel.v, aim);
    try {
      const result = await pixelToBase(pixel.u, pixel.v, planeZ);
      const next = { ...result, leftPct: pixel.leftPct, topPct: pixel.topPct, aim };
      setTarget(next);
      setLastAim(next);
    } catch (err) {
      setTargetError(err?.response?.data?.detail || err.message || 'Reprojection failed');
      setTarget(null);
    } finally {
      setTargeting(false);
    }
  };

  const runMove = async (descend) => {
    if (!target) return;
    setMoving(true);
    setTargetError('');
    // A manual aim, live or saved, carries its own angle and work plane; a detected grasp does not.
    const { aim } = target;
    try {
      await moveToPixel(target.pixel.u, target.pixel.v, {
        descend,
        planeZ: aim ? aim.planeZ : planeZ,
        // A detected grasp carries an angle, and so does a manual press that was dragged.
        // Either way the backend turns the jaws to it and puts the tool exactly vertical.
        graspAngle: activeGrasp && alignToGrasp
          ? activeGrasp.angle
          : (aim ? aim.angle : null),
        // A manual click with no drag has no direction to turn to, but still comes straight
        // down onto the table: vertical tool, current wrist yaw.
        toolDown: Boolean(aim),
        // The gripper action runs after the last leg, which makes the two buttons a
        // complete pick between them: "Move over" arrives at the standoff plane and
        // opens, ready to come down; "Move & descend" lands on the work plane and
        // closes on the object.
        gripper: descend ? 'pick' : 'place',
      });
      setTarget(null);
    } catch (err) {
      setTargetError(err?.response?.data?.detail || err.message || 'Move failed');
    } finally {
      setMoving(false);
    }
  };

  const saveGraspPose = (pose) => {
    if (!pose?.aim) return;
    setSavedPose({ ...pose, saved: true });
  };

  // Opens the usual confirm dialog on the saved pose rather than moving straight away: it is still
  // a robot move, and the dialog is where the numbers get checked against the pendant.
  const executeGraspPose = () => {
    if (!savedPose || moving || targeting) return;
    setTargetError('');
    previewAimYaw(savedPose.pixel.u, savedPose.pixel.v, savedPose.aim);
    setTarget(savedPose);
  };

  // Leaving the picture must not place a corner, and must not commit a half-finished handle
  // drag. In grasp mode it still ends the rubber-band drag, which is the old behaviour. In manual
  // mode it abandons the press rather than targeting a direction the operator never released on.
  const handleMouseLeave = (event) => {
    if (mode === 'manual') {
      manualDrag.current = null;
      setDragAim(null);
      return;
    }
    if (mode !== 'containers') { handleMouseUp(event); return; }
    setDraftCursor(null);
    const handle = dragHandle.current;
    dragHandle.current = null;
    if (handle) onPreviewContainer?.(handle.id, handle.polygon);
  };

  const streamImage = (name, extraStyle = {}) => (
    <img
      key={name}
      ref={name === shownCamera ? imgRef : undefined}
      src={active ? buildCameraStreamUrl(name) : BLANK_IMAGE}
      alt={name}
      onLoad={syncGeom}
      onMouseDown={handleMouseDown}
      onMouseMove={handleMouseMove}
      onMouseUp={handleMouseUp}
      onMouseLeave={handleMouseLeave}
      onDragStart={(e) => e.preventDefault()}
      style={{
        width: '100%',
        height: '100%',
        objectFit: 'contain',
        display: 'block',
        cursor: canTarget && !moving ? 'crosshair' : 'default',
        userSelect: 'none',
        ...extraStyle,
      }}
    />
  );

  const liveAim = dragAim || target?.aim || lastAim?.aim || null;

  const graspOverlay = canTarget && (
    <GraspRoiOverlay
      geom={geom}
      roi={mode === 'grasp' ? roi : null}
      dragRoi={dragRoi}
      // Detection boxes stay visible in every mode — they are non-interactive, and an operator
      // drawing an Ablageort wants to see what is on the bench. Grasps are clickable, so they
      // appear only in grasp mode, where clicking one is the point; elsewhere they would swallow
      // the clicks that target a pixel or select a container.
      instruments={shownInstruments}
      grasps={mode === 'grasp' ? shownGrasps : []}
      selectedIndex={selectedGrasp}
      onSelectGrasp={handleSelectGrasp}
      // Containers are drawn in every mode, not just their own: an operator choosing a grasp
      // wants to see where the thing is going to end up.
      containers={containers}
      selectedContainerId={selectedContainerId}
      draftPolygon={mode === 'containers' ? draftPolygon : null}
      draftCursor={mode === 'containers' ? draftCursor : null}
      onCornerDown={mode === 'containers' ? beginCornerDrag : undefined}
      onBodyDown={mode === 'containers' ? beginBodyDrag : undefined}
      // The saved pose is drawn separately, and the live aim is left out while it IS the saved
      // one — the same marks twice, in two colours, would hide which is which.
      aim={mode === 'manual' && liveAim !== savedPose?.aim ? liveAim : null}
      savedAim={mode === 'manual' ? (savedPose?.aim || null) : null}
    />
  );

  const activeGrasp = mode === 'grasp' && selectedGrasp >= 0
    ? shownGrasps[selectedGrasp] : null;

  const targetOverlay = target && (
    <Box
      sx={{
        position: 'absolute',
        left: `${target.leftPct}%`,
        top: `${target.topPct}%`,
        width: 18,
        height: 18,
        transform: 'translate(-50%, -50%)',
        border: '2px solid',
        borderColor: 'warning.main',
        borderRadius: '50%',
        pointerEvents: 'none',
      }}
    />
  );

  const targetHint = canTarget && (
    <Typography
      variant="caption"
      sx={{
        position: 'absolute',
        right: 8,
        top: 8,
        px: 1,
        py: 0.5,
        borderRadius: 1,
        background: 'rgba(0,0,0,0.6)',
        color: '#fff',
        pointerEvents: 'none',
      }}
    >
      {targeting
        ? 'Reprojecting…'
        : mode === 'manual'
          ? (dragAim
            ? (dragAim.angle === null
              ? 'Drag to set the jaw direction, or release to keep the wrist angle'
              : `Jaws along ${jawAxisDeg(dragAim.angle)}° — release to target`)
            : 'Click a point to target it — drag from it to set the jaw direction')
          : mode === 'containers'
            ? (drawingContainer
              ? `Click corner ${draftPolygon.length + 1} of ${CONTAINER_CORNERS}`
              : 'Click 4 corners to add an Ablageort — it can sit at any angle')
            : roi
              ? 'Drag to redraw the search region, then Detect'
              : 'Drag a box around the work area to set the search region'}
    </Typography>
  );

  return (
    <Card sx={{ height: '100%', display: 'flex', flexDirection: 'column' }}>
      <CardContent sx={{ display: 'flex', flexDirection: 'column', gap: 1.5, height: '100%' }}>
        <Box sx={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', gap: 1 }}>
          <Typography variant="h6">Live Stream</Typography>
          <Box sx={{ display: 'flex', alignItems: 'center', gap: 1 }}>
            <ToggleButtonGroup
              size="small"
              value={viewMode}
              exclusive
              onChange={handleViewModeChange}
              disabled={!hasCameras}
            >
              <ToggleButton value="single">Single</ToggleButton>
              <ToggleButton value="all">All</ToggleButton>
            </ToggleButtonGroup>
            {viewMode === 'single' && (
              <FormControl size="small" sx={{ minWidth: 140 }} disabled={!hasCameras}>
                <InputLabel id="camera-select-label">Camera</InputLabel>
                <Select
                  labelId="camera-select-label"
                  label="Camera"
                  value={selected || ''}
                  onChange={(e) => onSelect(e.target.value)}
                >
                  {cameras.map((cam) => (
                    <MenuItem key={cam.name} value={cam.name}>
                      {cam.name}
                      {cam.stale ? ' (stale)' : ''}
                    </MenuItem>
                  ))}
                </Select>
              </FormControl>
            )}
          </Box>
        </Box>

        {canTarget ? (
          <Stack
            direction="row"
            alignItems="center"
            spacing={1}
            sx={{ flexWrap: 'wrap', rowGap: 1 }}
          >
            <Tooltip title="Only CirLog is calibrated against the robot base, so only it can target and grasp.">
              <Typography variant="caption" sx={{ fontWeight: 600, color: 'success.main' }}>
                CirLog · targeting enabled
              </Typography>
            </Tooltip>

            {heldObject && (
              <Tooltip title="Picked up, so it is no longer on the bench: its detection box and grasp are gone from the stream, and it cannot be picked again. Release it, or run a detection, to get a current picture.">
                <Chip
                  size="small"
                  color="warning"
                  variant="outlined"
                  label={`holding ${heldObject}`}
                />
              </Tooltip>
            )}

            <ToggleButtonGroup
              size="small"
              value={mode}
              exclusive
              onChange={(e, next) => {
                if (!next) return;
                setMode(next);
                setSelectedGrasp(-1);
                setDetectMsg('');
              }}
              disabled={targeting || moving || detecting}
            >
              <ToggleButton value="manual">Manual click</ToggleButton>
              <ToggleButton value="grasp">Grasp detect</ToggleButton>
              <ToggleButton value="containers">Ablageorte</ToggleButton>
            </ToggleButtonGroup>

            {/* Work-plane height. Outside the per-mode blocks on purpose: it governs every
                reprojection this card makes — a manual click, a detected grasp, and the
                footprint of an Ablageort alike — and, since it writes the node's own
                parameter rather than a copy, every voice-commanded descent too.

                Enter and blur commit through the same path, so there is one place a
                height can be written from. */}
            <Tooltip title="Height of the surface a clicked point is assumed to lie on, in millimetres. The reprojection intersects the camera ray with this plane, and 'Move & descend' lowers the tool to it — so raise it for an object standing on something, and leave it for the bare bench. Press Enter or click away to apply. This is the cell's work plane, not this card's: it also sets the height voice-commanded tasks descend to, it stays until it is changed back, and instruments already detected keep positions measured on the old plane, so re-detect after moving it.">
              <TextField
                size="small"
                label="Plane Z"
                type="number"
                value={planeZDraft}
                onChange={(e) => setPlaneZDraft(e.target.value)}
                onBlur={() => commitPlaneZ(planeZDraft === '' ? null : Number(planeZDraft))}
                onKeyDown={(e) => { if (e.key === 'Enter') e.target.blur(); }}
                disabled={moving || targeting || planeZBusy}
                inputProps={{ step: 1, style: { width: 62 } }}
                InputProps={{ endAdornment: <Typography variant="caption">mm</Typography> }}
                sx={{
                  '& .MuiInputBase-input': {
                    color: planeZMoved ? 'warning.main' : undefined,
                  },
                }}
              />
            </Tooltip>
            {planeZMoved && (
              <Tooltip title={`Back to the configured ${fmtMm(planeZConfiguredMm)} mm`}>
                <span>
                  <Button
                    size="small"
                    color="warning"
                    disabled={planeZBusy || moving || targeting}
                    onClick={() => commitPlaneZ(planeZConfiguredMm)}
                  >
                    reset
                  </Button>
                </span>
              </Tooltip>
            )}
            {planeZError && (
              <Typography variant="caption" color="error">{planeZError}</Typography>
            )}

            {mode === 'manual' && (
              <>
                <Tooltip title="Remember the last aimed point and jaw direction, so it can still be executed after the arm has moved over the bench and hides it from the camera. Kept until another pose is saved or the page is reloaded.">
                  <span>
                    <Button
                      size="small"
                      variant="outlined"
                      onClick={() => saveGraspPose(lastAim)}
                      disabled={!lastAim || moving}
                    >
                      Save grasping pose
                    </Button>
                  </span>
                </Tooltip>
                <Tooltip title="Open the move dialog for the saved pose. Needs no view of the bench: the point is reprojected from the calibration, not from the picture.">
                  <span>
                    <Button
                      size="small"
                      variant="contained"
                      onClick={executeGraspPose}
                      disabled={!savedPose || moving || targeting}
                    >
                      Execute grasping pose
                    </Button>
                  </span>
                </Tooltip>
                <Typography variant="caption" sx={{ color: 'text.secondary' }}>
                  {savedPose
                    ? `saved: X ${fmtMm(savedPose.pendant_mm?.x_mm)} Y ${fmtMm(savedPose.pendant_mm?.y_mm)} mm · `
                      + (savedPose.aim.angle === null
                        ? 'wrist angle unchanged'
                        : `jaws along ${jawAxisDeg(savedPose.aim.angle)}° in the image`)
                    : lastAim
                      ? 'not saved yet — save it before the arm blocks the view'
                      : 'no grasping pose saved'}
                </Typography>
              </>
            )}

            {mode === 'containers' && (
              <>
                <Typography variant="caption" sx={{ color: 'text.secondary' }}>
                  {!reprojectionReady
                    ? 'Reprojection unavailable — is the cirlog-camera container running?'
                    : drawingContainer
                      ? `corner ${draftPolygon.length} of ${CONTAINER_CORNERS} — `
                        + 'Backspace undoes, Esc cancels'
                      : `${containers.length} Ablageort(e) — click 4 corners to add one, `
                        + 'click one to select and drag its handles'}
                </Typography>
                {draftPolygon.length > 0 && (
                  <Button size="small" color="inherit" onClick={cancelDraft}>Cancel</Button>
                )}
              </>
            )}

            {mode === 'grasp' && (
              <>
                <Button
                  size="small"
                  variant="contained"
                  onClick={runDetect}
                  disabled={detecting || moving || targeting}
                  startIcon={detecting ? <CircularProgress size={16} /> : null}
                >
                  {detecting ? 'Detecting…' : 'Detect'}
                </Button>
                <Tooltip title="Ask the camera's own detector which instruments are in the region, then find a grasp inside each one. Slower than Detect — one grasp pass per object — but every grasp belongs to a named object instead of to whatever scored highest in the frame.">
                  <span>
                    <Button
                      size="small"
                      variant="outlined"
                      onClick={runDetectInstruments}
                      disabled={detecting || moving || targeting}
                    >
                      {detecting ? 'Detecting…' : 'Detect instruments'}
                    </Button>
                  </span>
                </Tooltip>
                <Button
                  size="small"
                  onClick={() => handleSelectGrasp(0)}
                  disabled={!shownGrasps.length || detecting || moving || targeting}
                >
                  Use best
                </Button>
                <Tooltip title="Forget the search region, the detected instruments and their grasps. The detection is shared state, so this clears it for every reader, not just this screen. Containers and whatever the gripper is holding are left alone.">
                <Button
                  size="small"
                  color="inherit"
                  onClick={() => {
                    setRoi(null); setGrasps([]); setInstruments([]);
                    setSelectedGrasp(-1); setDetectMsg(''); setYawPreview(null);
                    setTarget(null);
                    // Clearing means "search the whole frame" on the robot too, not only here —
                    // otherwise the next voice detection would still use the box just erased.
                    onSaveRegion?.(null, imgRef.current?.naturalWidth || 0,
                                   imgRef.current?.naturalHeight || 0);
                    // Local state alone is not enough: with `instruments` empty the overlay
                    // falls back to the stored scene, so the boxes would stay on screen.
                    // Clearing that is a shared-state change, hence the parent's handler.
                    onClearScene?.().catch(() => {});
                  }}
                  disabled={(!roi && !instruments.length && !sceneObjects.length)
                    || detecting || moving}
                >
                  Clear region
                </Button>
                </Tooltip>
                <Tooltip title="Turn the wrist so the jaws close along the detected grasp, and put the tool exactly vertical. Off = move to the centre only, keeping the current wrist angle.">
                  <FormControlLabel
                    sx={{ ml: 0 }}
                    control={
                      <Switch
                        size="small"
                        checked={alignToGrasp}
                        onChange={(e) => setAlignToGrasp(e.target.checked)}
                        disabled={moving}
                      />
                    }
                    label={<Typography variant="caption">Align wrist</Typography>}
                  />
                </Tooltip>
                <Typography variant="caption" sx={{ color: 'text.secondary' }}>
                  {roi
                    ? `region ${roi.width}x${roi.height} @ (${roi.x}, ${roi.y})`
                    : 'whole frame — drag a box to narrow it'}
                  {detectMsg ? ` · ${detectMsg}` : ''}
                  {!instruments.length && sceneObjects.length
                    ? ` · showing ${sceneObjects.length} object(s) from the latest detection`
                    : ''}
                </Typography>
              </>
            )}
          </Stack>
        ) : robotEnabled ? (
          <Typography variant="caption" sx={{ color: 'text.secondary' }}>
            Targeting and grasp detection are available on the CirLog camera only.
          </Typography>
        ) : null}

        {targetError && (
          <Alert severity="error" onClose={() => setTargetError('')}>
            {targetError}
          </Alert>
        )}

        {draftError && (
          <Alert severity="warning" onClose={() => setDraftError('')}>{draftError}</Alert>
        )}

        {viewMode === 'single' ? (
          <Box
            sx={{
              flex: 1,
              minHeight: 240,
              position: 'relative',
              borderRadius: 2,
              overflow: 'hidden',
              background: '#111',
              display: 'flex',
              alignItems: 'center',
              justifyContent: 'center',
            }}
          >
            {hasCameras && selected ? (
              <>
                {streamImage(selected)}
                {graspOverlay}
                {targetOverlay}
                {targetHint}
              </>
            ) : (
              <Typography variant="body2" sx={{ color: 'rgba(255,255,255,0.6)' }}>
                No camera stream available
              </Typography>
            )}
          </Box>
        ) : hasCameras ? (
          <Box sx={{ flex: 1, minHeight: 240, display: 'flex', flexDirection: 'column', gap: 1, overflow: 'hidden' }}>
            {filmstripCameras.length > 0 && (
              <Box sx={{ display: 'flex', gap: 1, overflowX: 'auto', pb: 0.5, flexShrink: 0 }}>
                {filmstripCameras.map((cam) => (
                  <Box
                    key={cam.name}
                    onClick={() => setFocusedCamera(cam.name)}
                    sx={{
                      position: 'relative',
                      borderRadius: 2,
                      overflow: 'hidden',
                      background: '#111',
                      display: 'flex',
                      alignItems: 'center',
                      justifyContent: 'center',
                      flex: '0 0 auto',
                      width: 160,
                      aspectRatio: '4 / 3',
                      cursor: 'pointer',
                      border: '2px solid transparent',
                      '&:hover': { borderColor: 'primary.main' },
                    }}
                  >
                    <img
                      src={active ? buildCameraStreamUrl(cam.name) : BLANK_IMAGE}
                      alt={cam.name}
                      style={{ width: '100%', height: '100%', objectFit: 'contain', display: 'block' }}
                    />
                    <Typography
                      variant="caption"
                      sx={{
                        position: 'absolute',
                        left: 4,
                        bottom: 4,
                        px: 0.75,
                        py: 0.25,
                        borderRadius: 1,
                        background: 'rgba(0,0,0,0.6)',
                        color: '#fff',
                      }}
                    >
                      {cam.name}
                      {cam.stale ? ' (stale)' : ''}
                    </Typography>
                  </Box>
                ))}
              </Box>
            )}

            <Box
              sx={{
                flex: 1,
                minHeight: 0,
                position: 'relative',
                borderRadius: 2,
                overflow: 'hidden',
                background: '#111',
                display: 'flex',
                alignItems: 'center',
                justifyContent: 'center',
              }}
            >
              {focusedCam && (
                <>
                  {streamImage(focusedCam.name)}
                  {graspOverlay}
                  {targetOverlay}
                  {targetHint}
                  <Typography
                    variant="caption"
                    sx={{
                      position: 'absolute',
                      left: 8,
                      bottom: 8,
                      px: 1,
                      py: 0.5,
                      borderRadius: 1,
                      background: 'rgba(0,0,0,0.6)',
                      color: '#fff',
                    }}
                  >
                    {focusedCam.name}
                    {focusedCam.stale ? ' (stale)' : ''}
                  </Typography>
                </>
              )}
            </Box>
          </Box>
        ) : (
          <Box sx={{ flex: 1, minHeight: 240, display: 'flex', alignItems: 'center', justifyContent: 'center' }}>
            <Typography variant="body2" sx={{ color: 'rgba(255,255,255,0.6)' }}>
              No camera stream available
            </Typography>
          </Box>
        )}
      </CardContent>

      <ContainerDialog
        open={Boolean(pendingContainer)}
        initial={pendingContainer}
        onCancel={() => setPendingContainer(null)}
        onSubmit={async ({ name, placeHeightM }) => {
          await onSaveContainer({
            id: pendingContainer.id,
            name,
            polygon: pendingContainer.polygon,
            imageWidth: pendingContainer.imageWidth,
            imageHeight: pendingContainer.imageHeight,
            placeHeightM,
          });
          setPendingContainer(null);
        }}
      />

      <Dialog open={Boolean(target)} onClose={() => !moving && setTarget(null)} maxWidth="xs" fullWidth>
        <DialogTitle>
          {activeGrasp
            ? `Move to detected grasp #${selectedGrasp + 1}?`
            : target?.saved ? 'Execute the saved grasping pose?' : 'Move to this point?'}
        </DialogTitle>
        <DialogContent>
          {activeGrasp && (
            <Alert severity={alignToGrasp ? 'info' : 'warning'} sx={{ mb: 2 }}>
              Detector confidence {activeGrasp.quality.toFixed(2)}, gripper opening{' '}
              {activeGrasp.width.toFixed(0)} px at {(activeGrasp.angle * 180 / Math.PI).toFixed(0)}
              &deg; in the image.
              {alignToGrasp ? (
                <>
                  {' '}The wrist will turn so the jaws close along the grasp
                  {yawPreview
                    ? ` (${(yawPreview.commanded_tool_yaw_rad * 180 / Math.PI).toFixed(0)}° in
                       the robot frame)`
                    : ''}
                  , and the tool will be set exactly vertical. Both legs use this
                  orientation, so &ldquo;Move over&rdquo; already shows the real wrist angle.
                </>
              ) : (
                <> {' '}Wrist alignment is <strong>off</strong>: only the grasp centre is
                used and the wrist keeps its current angle, so the jaws will probably not
                line up with the object.</>
              )}
            </Alert>
          )}
          {target?.aim && (
            <Alert severity="info" sx={{ mb: 2 }}>
              {typeof target.aim?.angle === 'number' ? (
                <>
                  The wrist will turn so the jaws lie along the dragged direction
                  ({jawAxisDeg(target.aim.angle)}&deg; in the image
                  {yawPreview
                    ? `, ${(yawPreview.commanded_tool_yaw_rad * 180 / Math.PI).toFixed(0)}° in the robot frame`
                    : ''}
                  ), and the tool will be set exactly vertical.
                </>
              ) : (
                <>
                  No direction was dragged, so the wrist keeps its current angle — but the tool
                  will be set exactly vertical. Press and drag from the point to turn the jaws.
                </>
              )}
            </Alert>
          )}
          <DialogContentText component="div" sx={{ mb: 2 }}>
            Pixel ({target?.pixel?.u?.toFixed(0)}, {target?.pixel?.v?.toFixed(0)}) reprojects to,
            in frame <code>{target?.frame}</code>:
            <Box component="pre" sx={{ mt: 1, mb: 0 }}>
              X {fmtMm(target?.pendant_mm?.x_mm)} mm{'\n'}
              Y {fmtMm(target?.pendant_mm?.y_mm)} mm{'\n'}
              Z {fmtMm(target?.pendant_mm?.z_mm)} mm
            </Box>
          </DialogContentText>
          <Alert severity="warning">
            This moves the robot <strong>and the gripper</strong>. Check the numbers against
            the teach pendant first.
            <br /><br />
            &ldquo;Move over&rdquo; lifts to the travel plane a short standoff above the work
            surface, moves in X/Y over the target, and <strong>opens</strong> the jaws — so
            you can verify the aim before anything descends. It climbs straight up first
            rather than cutting a diagonal.
            <br /><br />
            &ldquo;Move &amp; descend&rdquo; goes on down to the work plane and
            <strong> closes</strong> the jaws on the object.
            <br /><br />
            The arm stays where it is sent — neither option lifts back up afterwards, and
            &ldquo;Move over&rdquo; will open the jaws even if something is currently held.
          </Alert>
        </DialogContent>
        <DialogActions>
          {target?.aim && !target.saved && (
            // Same as the toolbar button, without having to cancel first.
            <Button
              onClick={() => { saveGraspPose(target); setTarget(null); }}
              disabled={moving}
              sx={{ mr: 'auto' }}
            >
              Save grasping pose
            </Button>
          )}
          <Button onClick={() => setTarget(null)} disabled={moving}>
            Cancel
          </Button>
          <Button onClick={() => runMove(false)} disabled={moving}>
            {moving ? <CircularProgress size={20} /> : 'Move over'}
          </Button>
          <Button variant="contained" color="warning" onClick={() => runMove(true)} disabled={moving}>
            Move &amp; descend
          </Button>
        </DialogActions>
      </Dialog>
    </Card>
  );
}
