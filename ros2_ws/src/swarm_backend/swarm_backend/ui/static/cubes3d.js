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

  // Drones: [{id, north, east, altitude, heading_deg, color}]; area: {shape, points} or null.
  setScene(drones, area) {
    const seen = new Set();
    for (const d of drones) {
      seen.add(d.id);
      let m = this.drones.get(d.id);
      if (!m) {
        m = new THREE.Mesh(new THREE.ConeGeometry(0.6, 2, 12), new THREE.MeshBasicMaterial());
        m.rotation.order = 'ZXY';
        this.drones.set(d.id, m); this.extras.add(m);
      }
      m.position.set(d.east, d.north, d.altitude);
      m.rotation.z = -THREE.MathUtils.degToRad(d.heading_deg || 0);  // the cone's tip (+y) is its nose
      m.material.color.set(d.color);
    }
    for (const [id, m] of this.drones) if (!seen.has(id)) { this.extras.remove(m); m.geometry.dispose(); m.material.dispose(); this.drones.delete(id); }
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
