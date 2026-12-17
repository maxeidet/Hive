// The 3D map's cubes and the tilted view, with three.js. World: x east, y north, z up, metres.
// index.html works without this file (no WebGL): it then only draws the flat map.
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const SIZE = 0.25;             // cube edge, RESOLUTION in explore/cube_colors.py
const GROUND = 0x2b2e31;
const LOW = [70, 90, 120], HIGH = [170, 160, 100], HIGH_Z = 20;  // as height_color()
THREE.ColorManagement.enabled = false;  // colours are drawn exactly as sent

function box() {
  const g = new THREE.BoxGeometry(SIZE, SIZE, SIZE), n = g.getAttribute('normal'), c = new Float32Array(n.count * 3);
  for (let i = 0; i < n.count; i++) c.fill(n.getZ(i) > 0.5 ? 1 : Math.abs(n.getX(i)) > 0.5 ? 0.8 : 0.65, i * 3, i * 3 + 3);
  g.setAttribute('color', new THREE.BufferAttribute(c, 3));
  return g;
}

const TRAIL_POINTS = 2000;     // flight trail per drone, one point per 0.5 m flown
const CAMERA_ASPECT = 720 / 1280;  // the gimbal cameras' images (vertical / horizontal)
const FRUSTUM_MAX_M = 40;      // the camera pyramid reaches the ground, or this far

// A small quadcopter, nose along +y, z up, about 2 m across at scale 1 (draw() scales it with
// the distance, so it stays visible). Body and arms grey; nose and front rotors in its colour.
function quadModel(color) {
  const g = new THREE.Group(), grey = new THREE.MeshLambertMaterial({ color: 0x9aa3ab });
  const accent = new THREE.MeshLambertMaterial({ color });
  const rotor = new THREE.MeshBasicMaterial({ color: 0xdfe6ec, transparent: true, opacity: 0.45, side: THREE.DoubleSide, depthWrite: false });
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.7, 0.18), grey);
  g.add(body);
  for (const a of [Math.PI / 4, -Math.PI / 4]) {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(2.0, 0.1, 0.07), grey);
    arm.rotation.z = a; g.add(arm);
  }
  for (const [x, y] of [[0.707, 0.707], [-0.707, 0.707], [0.707, -0.707], [-0.707, -0.707]]) {
    const disc = new THREE.Mesh(new THREE.CircleGeometry(0.42, 24), y > 0 ? accent.clone() : rotor);
    if (y > 0) { disc.material.transparent = true; disc.material.opacity = 0.75; disc.material.side = THREE.DoubleSide; }
    disc.position.set(x, y, 0.08); g.add(disc);
  }
  const nose = new THREE.Mesh(new THREE.ConeGeometry(0.16, 0.45, 12), accent);
  nose.position.set(0, 0.55, 0); g.add(nose);  // a cone's tip is its +y: the nose
  g.userData.accent = accent;
  return g;
}

export class Cubes3D {
  static supported() {
    try { return !!document.createElement('canvas').getContext('webgl2'); } catch (e) { return false; }
  }

  constructor(canvas, input) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.outputColorSpace = THREE.LinearSRGBColorSpace;
    this.renderer.setClearColor(GROUND);
    this.scene = new THREE.Scene();
    this.top = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.1, 2000);
    this.tilted = new THREE.PerspectiveCamera(50, 1, 0.5, 4000);
    this.tilted.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.tilted, input);
    this.controls.enabled = false;
    this.controls.minPolarAngle = THREE.MathUtils.degToRad(1);    // straight down ...
    this.controls.maxPolarAngle = THREE.MathUtils.degToRad(80);   // ... to 10 deg above level
    this.controls.minDistance = 3; this.controls.maxDistance = 1500;
    this.geometry = box();
    this.material = new THREE.MeshBasicMaterial({ vertexColors: true });
    this.version = 0; this.byHeight = false;
    this.slots = new Map();   // cube -> its place in the mesh; the places stay without gaps
    this.keys = []; this.rgb = new Uint8Array(0);
    this.mesh = null;
    this.grow(4096);
    this.extras = new THREE.Group();  // only in the tilted view: grid, drones, area
    this.scene.add(this.extras);
    this.grid = new THREE.GridHelper(1000, 100, 0x474c50, 0x3a3e42);
    this.grid.rotation.x = Math.PI / 2;
    this.extras.add(this.grid);
    this.drones = new Map(); this.area = null; this.areaKey = '';
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x404040, 2.2));  // for the drone models only
    const sun = new THREE.DirectionalLight(0xffffff, 1.2); sun.position.set(0.4, -0.6, 1); this.scene.add(sun);
  }

  get count() { return this.keys.length; }

  grow(size) {
    const old = this.mesh, mesh = new THREE.InstancedMesh(this.geometry, this.material, size);
    mesh.frustumCulled = false;
    mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    mesh.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(size * 3), 3);
    const rgb = new Uint8Array(size * 3);
    rgb.set(this.rgb); this.rgb = rgb;
    if (old) {
      mesh.instanceMatrix.array.set(old.instanceMatrix.array);
      mesh.instanceColor.array.set(old.instanceColor.array);
      this.scene.remove(old); old.dispose();
    }
    mesh.count = this.keys.length;
    this.mesh = mesh; this.capacity = size;
    this.scene.add(mesh);
  }

  // Take one answer of /api/cubes (the format of cube_colors.encode).
  apply(buffer) {
    const v = new DataView(buffer);
    if (buffer.byteLength < 17 || v.getUint32(0) !== 0x48433100) throw new Error('not a cube message');
    const reset = v.getUint8(8), changed = v.getUint32(9, true), removed = v.getUint32(13, true);
    if (buffer.byteLength !== 17 + changed * 10 + removed * 6) throw new Error('damaged cube message');
    if (reset) { this.slots.clear(); this.keys.length = 0; }
    let size = this.capacity;
    while (size < this.keys.length + changed) size *= 2;
    if (size !== this.capacity) this.grow(size);
    let p = 17;
    for (let i = 0; i < changed; i++, p += 10) {
      this.put(v.getInt16(p, true), v.getInt16(p + 2, true), v.getInt16(p + 4, true), v.getUint8(p + 6), v.getUint8(p + 7), v.getUint8(p + 8));
    }
    for (let i = 0; i < removed; i++, p += 6) this.drop(v.getInt16(p, true), v.getInt16(p + 2, true), v.getInt16(p + 4, true));
    this.version = v.getUint32(4, true);
    this.mesh.count = this.keys.length;
    if (reset || changed || removed) this.mesh.instanceMatrix.needsUpdate = this.mesh.instanceColor.needsUpdate = true;
  }

  key(x, y, z) { return ((x + 32768) * 65536 + y + 32768) * 65536 + z + 32768; }

  put(x, y, z, r, g, b) {
    const k = this.key(x, y, z);
    let i = this.slots.get(k);
    if (i === undefined) {
      i = this.keys.length; this.keys.push(k); this.slots.set(k, i);
      const m = this.mesh.instanceMatrix.array, o = i * 16;
      m.fill(0, o, o + 16);
      m[o] = m[o + 5] = m[o + 10] = m[o + 15] = 1;
      m[o + 12] = (x + 0.5) * SIZE; m[o + 13] = (y + 0.5) * SIZE; m[o + 14] = (z + 0.5) * SIZE;
    }
    this.rgb[i * 3] = r; this.rgb[i * 3 + 1] = g; this.rgb[i * 3 + 2] = b;
    this.paint(i);
  }

  drop(x, y, z) {
    const k = this.key(x, y, z), i = this.slots.get(k);
    if (i === undefined) return;
    const last = this.keys.length - 1;
    if (i !== last) {  // the last cube moves into the gap
      this.mesh.instanceMatrix.array.copyWithin(i * 16, last * 16, last * 16 + 16);
      this.rgb.copyWithin(i * 3, last * 3, last * 3 + 3);
      this.keys[i] = this.keys[last]; this.slots.set(this.keys[i], i);
      this.paint(i);
    }
    this.keys.pop(); this.slots.delete(k);
  }

  paint(i) {
    const c = this.mesh.instanceColor.array, z = this.mesh.instanceMatrix.array[i * 16 + 14];
    const f = Math.max(0, Math.min(1, z / HIGH_Z));
    for (let j = 0; j < 3; j++) c[i * 3 + j] = (this.byHeight ? LOW[j] + f * (HIGH[j] - LOW[j]) : this.rgb[i * 3 + j]) / 255;
  }

  setByHeight(on) {
    this.byHeight = on;
    for (let i = 0; i < this.keys.length; i++) this.paint(i);
    this.mesh.instanceColor.needsUpdate = true;
  }

  // Start the tilted view where the flat one looks: the middle (n, e) and metres shown high.
  tilt(on, mid, height) {
    this.controls.enabled = on;
    if (!on) return;
    const d = Math.min(1200, Math.max(10, height / 2 / Math.tan(THREE.MathUtils.degToRad(25))));
    this.controls.target.set(mid[1], mid[0], 0);
    this.tilted.position.set(mid[1], mid[0] - d * Math.cos(Math.PI / 4), d * Math.sin(Math.PI / 4));
    this.controls.update();
  }

  // Drones: [{id, north, east, altitude, heading_deg, color, trail, gimbal_heading_deg,
  // gimbal_pitch_deg, camera_hfov_deg}] (trail: false hides the flight trail); area: {shape, points} or null.
  setScene(drones, area) {
    const seen = new Set();
    for (const d of drones) {
      seen.add(d.id);
      let m = this.drones.get(d.id);
      if (!m) { m = this.addDrone(d.color); this.drones.set(d.id, m); }
      const at = new THREE.Vector3(d.east, d.north, d.altitude);
      m.model.position.copy(at);
      m.model.rotation.z = -THREE.MathUtils.degToRad(d.heading_deg || 0);  // compass heading: clockwise from north
      m.model.userData.accent.color.set(d.color);
      for (const o of [m.trail, m.stick, m.edges, m.faces]) o.material.color.set(d.color);
      this.setStick(m, at);
      m.trail.visible = d.trail !== false;
      if (m.trail.visible) this.addTrail(m, at);
      this.setFrustum(m, at, d);
    }
    for (const [id, m] of this.drones) if (!seen.has(id)) { this.removeDrone(m); this.drones.delete(id); }
    const key = JSON.stringify(area);
    if (key === this.areaKey) return;
    this.areaKey = key;
    if (this.area) { this.extras.remove(this.area); this.area.geometry.dispose(); this.area.material.dispose(); this.area = null; }
    if (!area || area.points.length < 2) return;
    let pts = area.points;
    if (area.shape === 'circle') {
      const [[n, e], [n2, e2]] = pts, r = Math.hypot(n2 - n, e2 - e);
      pts = Array.from({ length: 96 }, (_, i) => [n + r * Math.cos(i * Math.PI / 48), e + r * Math.sin(i * Math.PI / 48)]);
    }
    this.area = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts.map(([n, e]) => new THREE.Vector3(e, n, 0.3))),
      new THREE.LineBasicMaterial({ color: 0xc3a6ff }));
    this.extras.add(this.area);
  }

  addDrone(color) {
    const mk = (Kind, n, opacity) => {
      const geom = new THREE.BufferGeometry();
      geom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(n * 3), 3));
      const o = new Kind(geom, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
      o.frustumCulled = false; this.extras.add(o); return o;
    };
    const m = { model: quadModel(color), trail: mk(THREE.Line, TRAIL_POINTS, 0.8), trailN: 0,
                stick: mk(THREE.LineSegments, 2, 0.45), edges: mk(THREE.LineSegments, 16, 0.85) };
    m.trail.geometry.setDrawRange(0, 0);
    const fg = new THREE.BufferGeometry();
    fg.setAttribute('position', new THREE.BufferAttribute(new Float32Array(18 * 3), 3));  // 4 sides + the base as 2
    m.faces = new THREE.Mesh(fg, new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false }));
    m.faces.frustumCulled = false;
    this.extras.add(m.model, m.faces);
    return m;
  }

  removeDrone(m) {
    m.model.traverse(o => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); });
    for (const o of [m.model, m.trail, m.stick, m.edges, m.faces]) {
      this.extras.remove(o);
      if (o !== m.model) { o.geometry.dispose(); o.material.dispose(); }
    }
  }

  // A line from the drone down to the ground: how high it flies.
  setStick(m, at) {
    const p = m.stick.geometry.getAttribute('position');
    p.setXYZ(0, at.x, at.y, at.z); p.setXYZ(1, at.x, at.y, 0); p.needsUpdate = true;
  }

  // Where it has flown: a point every 0.5 m; the oldest go first when the trail is full.
  addTrail(m, at) {
    const p = m.trail.geometry.getAttribute('position'), n = m.trailN;
    if (n > 0 && at.distanceTo(new THREE.Vector3(p.getX(n - 1), p.getY(n - 1), p.getZ(n - 1))) < 0.5) return;
    if (n === TRAIL_POINTS) { p.array.copyWithin(0, 3); m.trailN = n - 1; }
    p.setXYZ(m.trailN, at.x, at.y, at.z); m.trailN++;
    p.needsUpdate = true; m.trail.geometry.setDrawRange(0, m.trailN);
  }

  // What the gimbal camera sees: a pyramid from the drone along the gimbal's heading and pitch,
  // as wide as the camera, reaching the ground (or FRUSTUM_MAX_M). Hidden without a gimbal.
  setFrustum(m, at, d) {
    const on = d.gimbal_heading_deg != null && d.gimbal_pitch_deg != null && d.camera_hfov_deg != null;
    m.edges.visible = m.faces.visible = on;
    if (!on) return;
    const g = THREE.MathUtils.degToRad(d.gimbal_heading_deg), pitch = THREE.MathUtils.degToRad(d.gimbal_pitch_deg);
    const f = new THREE.Vector3(Math.sin(g) * Math.cos(pitch), Math.cos(g) * Math.cos(pitch), Math.sin(pitch));
    const r = new THREE.Vector3(Math.cos(g), -Math.sin(g), 0), u = new THREE.Vector3().crossVectors(r, f);
    const th = Math.tan(THREE.MathUtils.degToRad(d.camera_hfov_deg) / 2), tv = th * CAMERA_ASPECT;
    const len = pitch < -0.05 ? Math.min(FRUSTUM_MAX_M, Math.max(1, at.z) / -Math.sin(pitch)) : FRUSTUM_MAX_M / 2;
    const corners = [[1, 1], [-1, 1], [-1, -1], [1, -1]].map(([a, b]) =>
      f.clone().addScaledVector(r, a * th).addScaledVector(u, b * tv).multiplyScalar(len).add(at));
    const e = m.edges.geometry.getAttribute('position');
    corners.forEach((c, i) => {
      e.setXYZ(i * 2, at.x, at.y, at.z); e.setXYZ(i * 2 + 1, c.x, c.y, c.z);   // apex to corner
      const n = corners[(i + 1) % 4];
      e.setXYZ(8 + i * 2, c.x, c.y, c.z); e.setXYZ(9 + i * 2, n.x, n.y, n.z);  // the base
    });
    e.needsUpdate = true;
    const fp = m.faces.geometry.getAttribute('position'), tri = [];
    corners.forEach((c, i) => tri.push(at, c, corners[(i + 1) % 4]));
    tri.push(corners[0], corners[1], corners[2], corners[0], corners[2], corners[3]);
    tri.forEach((v, i) => fp.setXYZ(i, v.x, v.y, v.z));
    fp.needsUpdate = true;
  }

  // Where a point of the world is on the screen in the tilted view, null if behind it.
  toScreen(n, e, z, W, H) {
    const p = new THREE.Vector3(e, n, z).project(this.tilted);
    return p.z > 1 ? null : [(p.x + 1) * W / 2, (1 - p.y) * H / 2];
  }

  // view: the flat map's {cx, cy, scale}; its pixels are ours.
  draw(view, W, H, tilted) {
    const dpr = window.devicePixelRatio || 1;
    if (this.W !== W || this.H !== H || this.dpr !== dpr) {
      this.W = W; this.H = H; this.dpr = dpr;
      this.renderer.setPixelRatio(dpr); this.renderer.setSize(W, H, false);
    }
    this.extras.visible = tilted;
    let camera = this.top;
    if (tilted) {
      camera = this.tilted;
      // The drone models grow with the distance, so they stay visible (about half the old size).
      for (const m of this.drones.values()) m.model.scale.setScalar(Math.max(0.5, Math.min(15, camera.position.distanceTo(m.model.position) / 70)));
      if (camera.aspect !== W / H) { camera.aspect = W / H; camera.updateProjectionMatrix(); }
    } else {
      const { cx, cy, scale } = view;
      camera.left = -cx / scale; camera.right = (W - cx) / scale;
      camera.top = cy / scale; camera.bottom = (cy - H) / scale;
      camera.position.set(0, 0, 1000);
      camera.updateProjectionMatrix();
    }
    this.renderer.render(this.scene, camera);
  }
}
