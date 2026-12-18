// Collision spheres as the sphere editor holds them - {link: [{center: [x, y, z], radius}]}, in
// each link's own frame, never changed in place - and cuRobo's self-collision check on them.

export const LINK_COLORS = [
  '#4C6EF5', '#12B886', '#F76707', '#AE3EC9', '#1098AD', '#74B816',
  '#E64980', '#1C7ED6', '#F59F00', '#7048E8', '#0CA678', '#D9480F',
];
// Spheres of a link cuRobo leaves out (not in collision_link_names).
export const IGNORED_COLOR = '#ADB5BD';

// 0.01 mm: finer than any config is written, coarse enough that a dragged sphere does not end up
// at 0.12345678901.
export const round = (value) => Math.round(value * 1e5) / 1e5;

export function setSphere(spheres, link, index, sphere) {
  const items = [...(spheres[link] || [])];
  items[index] = sphere;
  return { ...spheres, [link]: items };
}

// A new sphere at the end of the link's list (a link without spheres yet gets one).
export function addSphere(spheres, link, sphere) {
  return { ...spheres, [link]: [...(spheres[link] || []), sphere] };
}

export function removeSphere(spheres, link, index) {
  return { ...spheres, [link]: (spheres[link] || []).filter((_s, i) => i !== index) };
}

// The radius a new sphere of `link` starts with: the selected one's, else the median of the
// link's spheres, else 3 cm.
export function newRadius(spheres, link, selected) {
  if (selected?.link === link && spheres[link]?.[selected.index]) return spheres[link][selected.index].radius;
  const radii = (spheres[link] || []).map((s) => s.radius).filter((r) => r > 0).sort((a, b) => a - b);
  return radii.length ? radii[Math.floor(radii.length / 2)] : 0.03;
}

/**
 * What cuRobo's self-collision check (CudaRobotGenerator._build_collision_model) takes from a
 * config: only spheres of collision_link_names; no check within a link, nor between two links
 * either one lists in self_collision_ignore; the spheres of a link in extra_collision_spheres
 * replaced by switched-off placeholders.
 */
export function collisionRules(config) {
  const ignore = new Set();
  Object.entries(config.self_collision_ignore || {}).forEach(([a, links]) => links.forEach((b) => {
    ignore.add(`${a}\n${b}`);
    ignore.add(`${b}\n${a}`);
  }));
  const buffer = config.collision_sphere_buffer;
  return {
    links: new Set(config.collision_link_names || []),
    ignore,
    replaced: new Set(Object.keys(config.extra_collision_spheres || {})),
    // collision_sphere_buffer pads each sphere for the world; the self-collision check takes it
    // off again through the link's self_collision_buffer.
    offset: (link) => (typeof buffer === 'number' ? buffer : (buffer?.[link] ?? 0)),
    selfBuffer: (link) => config.self_collision_buffer?.[link] ?? 0,
  };
}

export const ignored = (rules, a, b) => rules.ignore.has(`${a}\n${b}`);

// cuRobo's padded radius: radius + collision_sphere_buffer, where that ends up in (-1, 0] it is
// 1 mm; from -1 down the sphere is switched off.
const padded = (radius, offset) => {
  const r = radius + offset;
  return r <= 0 && r > -1 ? 0.001 : r;
};

// How many sphere pairs cuRobo checks for self collision - above 32 × 512 it falls back to a
// slower kernel (_create_self_collision_thread_data).
export const FAST_KERNEL_PAIRS = 32 * 512;

export function checkedPairs(spheres, rules) {
  const counts = [...rules.links].map((link) => [
    link, rules.replaced.has(link) ? 0 : (spheres[link]?.length ?? 0),
  ]);
  let pairs = 0;
  counts.forEach(([a, na], i) => counts.slice(i + 1).forEach(([b, nb]) => {
    if (!ignored(rules, a, b)) pairs += na * nb;
  }));
  return pairs;
}

/**
 * Sphere pairs in collision, as cuRobo's self-collision check sees them: two spheres of different
 * links collide when their centres are closer than both padded radii plus both links'
 * self_collision_buffer, each less its link's collision_sphere_buffer.
 *
 * `spheres`: [{ link, index, position: THREE.Vector3 (world), radius }].
 * Returns [{ a: {link, index}, b: {link, index}, depth }] - depth: how far they overlap [m].
 */
export function selfCollisions(spheres, rules) {
  const byLink = new Map();
  spheres.forEach((sphere) => {
    if (!rules.links.has(sphere.link) || rules.replaced.has(sphere.link)) return;
    const r = padded(sphere.radius, rules.offset(sphere.link));
    if (r <= -1) return;
    if (!byLink.has(sphere.link)) byLink.set(sphere.link, []);
    byLink.get(sphere.link).push({ ...sphere, reach: r + rules.selfBuffer(sphere.link) - rules.offset(sphere.link) });
  });
  const links = [...byLink.keys()];
  const hits = [];
  links.forEach((a, i) => links.slice(i + 1).forEach((b) => {
    if (ignored(rules, a, b)) return;
    byLink.get(a).forEach((sa) => byLink.get(b).forEach((sb) => {
      const depth = sa.reach + sb.reach - sa.position.distanceTo(sb.position);
      if (depth > 0) {
        hits.push({ a: { link: a, index: sa.index }, b: { link: b, index: sb.index }, depth });
      }
    }));
  }));
  return hits.sort((x, y) => y.depth - x.depth);
}
