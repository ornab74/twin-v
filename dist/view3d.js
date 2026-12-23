import * as THREE from './vendor/three.module.js';

// Visualization only: no ground-truth geometry is exposed to control logic.
// World x/y = floor, z = altitude. Three x/z = floor, y = altitude.
const TAU = Math.PI * 2;
const UP = new THREE.Vector3(0, 1, 0);
const C = { metal: 0xb5c8d6, blue: 0x167ce6, ink: 0x0a1829, navy: 0x1a3349,
  teal: 0x29d7c5, amber: 0xffb454, red: 0xff6367, rubber: 0x172631 };
const n = (v, fallback = 0) => Number.isFinite(Number(v)) ? Number(v) : fallback;
const pos = o => o?.position || o?.pos || o || {};
function label(text, width = 1.8, color = '#eaf8fc', background = '#142f46') {
  const canvas = document.createElement('canvas');
  canvas.width = 768; canvas.height = 160;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = background;
  ctx.beginPath(); ctx.roundRect(12, 12, 744, 136, 20); ctx.fill();
  ctx.fillStyle = color; ctx.font = '600 54px system-ui,sans-serif';
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText(text, 384, 80, 710);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, depthWrite: false }));
  sprite.scale.set(width, width * 160 / 768, 1);
  sprite.renderOrder = 6; sprite.userData.ownTexture = texture;
  return sprite;
}

/**
 * View3D(canvasOrContainer, options)
 * update(snapshot, world, perception, dt), render(), resize(), setCamera(mode),
 * setLayers({truth,estimates,route,rf,safety,follower}), dispose().
 * getters canvas, renderer, stats. Camera modes: follow/orbit/top/robot.
 */
export class View3D {
  constructor(canvasOrContainer, options = {}) {
    this.options = options;
    this.layers = { truth: true, estimates: true, route: true, rf: true, safety: true, follower: true };
    this.mode = options.camera || 'follow';
    this.orbit = { azimuth: 0.72, elevation: 0.75, distance: 6.2 };
    this.materials = new Map(); this.obstacles = new Map(); this.estimates = [];
    this.time = 0; this.lastWorld = null; this.routeKey = ''; this.scenario = '';
    this.target = new THREE.Vector3(); this.cameraReady = false; this.disposed = false;
    const suppliedCanvas = canvasOrContainer?.tagName?.toLowerCase() === 'canvas';
    this.container = suppliedCanvas ? canvasOrContainer.parentElement : canvasOrContainer;
    if (!this.container) throw new Error('View3D requires a canvas or sized container.');
    this._canvas = suppliedCanvas ? canvasOrContainer : document.createElement('canvas');
    if (!suppliedCanvas) this.container.appendChild(this._canvas);
    Object.assign(this._canvas.style, { display: 'block', width: '100%', height: '100%', touchAction: 'none' });
    this._canvas.setAttribute('aria-label', 'Live simulated robot world. This visualization is not a camera sensor.');
    this._renderer = new THREE.WebGLRenderer({
      canvas: this._canvas, antialias: true, preserveDrawingBuffer: true, powerPreference: 'high-performance',
    });
    this._renderer.setPixelRatio(Math.min(devicePixelRatio || 1, options.pixelRatio || 1.5));
    this._renderer.outputColorSpace = THREE.SRGBColorSpace;
    this._renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this._renderer.toneMappingExposure = 1.12;
    this._renderer.shadowMap.enabled = true;
    this._renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(C.ink);
    this.scene.fog = new THREE.Fog(C.ink, 20, 54);
    this.camera = new THREE.PerspectiveCamera(48, 1, 0.04, 120);
    this.camera.position.set(4, 4, 5);
    this.scene.add(new THREE.HemisphereLight(0xe4f5ff, 0x52616c, 2.1));
    this.sun = new THREE.DirectionalLight(0xfff5e2, 3.2);
    this.sun.position.set(-7, 16, 5); this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    Object.assign(this.sun.shadow.camera, { left: -15, right: 15, top: 15, bottom: -15, near: 0.5, far: 50 });
    this.sun.shadow.normalBias = 0.018; this.sun.shadow.bias = -0.00015;
    this.scene.add(this.sun, this.sun.target);
    const rim = new THREE.DirectionalLight(0x7fc8ff, 1.1);
    rim.position.set(8, 5, -10); this.scene.add(rim);
    for (const name of ['store', 'obstacle', 'rf', 'route', 'estimate', 'safety', 'lab', 'robot', 'follower']) {
      this[name + 'Group'] = new THREE.Group(); this.scene.add(this[name + 'Group']);
    }
    this.buildRobot(); this.buildLab(); this.buildSafety(); this.buildFollower();
    this.installControls();
    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(this.container); this.resize();
  }
  get canvas() { return this._canvas; }
  get renderer() { return this._renderer; }
  get stats() { return this._renderer.info.render; }
  mat(color, extra = {}) {
    const key = color + ':' + JSON.stringify(extra);
    if (!this.materials.has(key)) this.materials.set(key,
      new THREE.MeshStandardMaterial({ color, roughness: 0.63, metalness: 0.12, ...extra }));
    return this.materials.get(key);
  }
  box(parent, size, p, color, extra = {}) {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(...size), this.mat(color, extra));
    mesh.position.set(...p); mesh.castShadow = true; mesh.receiveShadow = true; parent.add(mesh);
    return mesh;
  }
  cylinder(parent, radius, height, p, color, axis = 'y', extra = {}) {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, height, 18), this.mat(color, extra));
    mesh.position.set(...p);
    if (axis === 'x') mesh.rotation.z = Math.PI / 2;
    if (axis === 'z') mesh.rotation.x = Math.PI / 2;
    mesh.castShadow = true; mesh.receiveShadow = true; parent.add(mesh);
    return mesh;
  }
  bar(parent, a, b, radius = 0.02, color = C.metal) {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, 1, 10), this.mat(color));
    this.setBar(mesh, a, b); mesh.castShadow = true; parent.add(mesh); return mesh;
  }
  setBar(mesh, a, b) {
    const av = a.isVector3 ? a : new THREE.Vector3(...a);
    const bv = b.isVector3 ? b : new THREE.Vector3(...b);
    const delta = bv.clone().sub(av);
    mesh.position.copy(av).add(bv).multiplyScalar(0.5);
    mesh.scale.y = Math.max(delta.length(), 0.001);
    mesh.quaternion.setFromUnitVectors(UP, delta.normalize());
  }
  clear(group) {
    for (const child of [...group.children]) {
      child.traverse(o => { o.geometry?.dispose(); o.userData.ownTexture?.dispose(); if (o.isSprite) o.material?.dispose(); });
      group.remove(child);
    }
  }
  buildStore(world) {
    this.clear(this.storeGroup); this.clear(this.rfGroup);
    const b = world.bounds || { minX: -12, maxX: 12, minY: -3.6, maxY: 26.4 };
    const cx = (n(b.minX, -12) + n(b.maxX, 12)) / 2;
    const cy = (n(b.minY, -3.6) + n(b.maxY, 26.4)) / 2;
    const width = n(b.maxX, 12) - n(b.minX, -12) + 4;
    const depth = n(b.maxY, 26.4) - n(b.minY, -3.6) + 4;
    const floor = this.box(this.storeGroup, [width, 0.08, depth], [cx, -0.055, cy], 0xd5dfe5, { roughness: 0.94 });
    floor.castShadow = false;
    const size = Math.ceil(Math.max(width, depth));
    const grid = new THREE.GridHelper(size, size, 0x9cb0bf, 0xbdcbd5);
    grid.position.set(cx, 0.001, cy); grid.material.transparent = true; grid.material.opacity = 0.45;
    this.storeGroup.add(grid);
    const rear = this.box(this.storeGroup, [width, 3.3, 0.14], [cx, 1.6, n(b.maxY, 26.4) + 1], 0x8fa6b6);
    rear.castShadow = false;
    const banner = label('MODEL / SYNTHETIC RETAIL WORLD', 5.6);
    banner.position.set(cx, 2.3, n(b.maxY, 26.4) + 0.88); this.storeGroup.add(banner);
    const palette = [0x27a69e, 0x5581b8, 0xe4a454, 0xb9a3c8, 0xd77566, 0xe1dbc9];
    (world.shelves || []).forEach((shelf, index) => {
      const w = n(shelf.width, 1.15), d = n(shelf.depth, 8), h = n(shelf.height, 1.95);
      const group = new THREE.Group(); group.position.set(shelf.x, 0, shelf.y); this.storeGroup.add(group);
      this.box(group, [w, 0.16, d], [0, 0.12, 0], 0x5c7082);
      this.box(group, [0.09, h, d - 0.06], [0, h / 2 + 0.08, 0], 0x748c9f);
      const levels = [0.38, 0.85, 1.32, 1.79].filter(y => y < h);
      for (const y of levels) this.box(group, [w, 0.045, d], [0, y, 0], 0xc4d1da);
      for (const x of [-w / 2 + 0.03, w / 2 - 0.03]) for (const z of [-d / 2 + 0.03, d / 2 - 0.03])
        this.box(group, [0.055, h + 0.12, 0.055], [x, h / 2 + 0.08, z], 0x536c82);
      const along = Math.max(2, Math.floor(d / 0.28));
      const products = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1),
        this.mat(0xffffff, { roughness: 0.87 }), along * levels.length * 2);
      const transform = new THREE.Object3D(), color = new THREE.Color(); let i = 0;
      levels.forEach((base, row) => {
        for (const side of [-1, 1]) for (let j = 0; j < along; j++) {
          const ph = 0.24 + ((j * 17 + row * 7 + index) % 6) * 0.021;
          transform.position.set(side * w * 0.30, base + ph / 2 + 0.03, -d / 2 + 0.17 + j * (d - 0.34) / (along - 1));
          transform.scale.set(w * 0.24, ph, Math.min(0.22, d / along * 0.82)); transform.updateMatrix();
          products.setMatrixAt(i, transform.matrix);
          products.setColorAt(i++, color.setHex(palette[(j + row + index * 2) % palette.length]));
        }
      });
      products.receiveShadow = true; group.add(products);
      const sign = label(String(shelf.label || 'AISLE ' + (index + 1)).toUpperCase(), 1.8);
      sign.position.set(0, h + 0.38, -d / 2); group.add(sign);
    });
    this.anchorViews = [];
    (world.anchors || []).forEach((anchor, i) => {
      const height = n(anchor.z, 2.7) || 2.7;
      const group = new THREE.Group(); group.position.set(anchor.x, 0, anchor.y); this.rfGroup.add(group);
      this.cylinder(group, 0.025, height, [0, height / 2, 0], 0x6f8fa9);
      this.box(group, [0.22, 0.13, 0.16], [0, height, 0], 0x172e47);
      const pulse = new THREE.Mesh(new THREE.RingGeometry(0.15, 0.16, 40),
        new THREE.MeshBasicMaterial({ color: C.teal, transparent: true, opacity: 0.35, side: THREE.DoubleSide, depthWrite: false }));
      pulse.rotation.x = -Math.PI / 2; pulse.position.y = height + 0.12; group.add(pulse);
      const sign = label('AP ' + String(i + 1).padStart(2, '0'), 0.88, '#8df8ec');
      sign.position.set(0, height + 0.38, 0); group.add(sign);
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(anchor.x, height, anchor.y), new THREE.Vector3(),
      ]), new THREE.LineDashedMaterial({ color: C.teal, transparent: true, opacity: 0.25, dashSize: 0.17, gapSize: 0.13 }));
      line.computeLineDistances(); this.rfGroup.add(line);
      this.anchorViews.push({ group, pulse, line, x: anchor.x, y: anchor.y, height });
    });
  }
  servo(parent, p, rotation = 0) {
    const group = new THREE.Group(); group.position.set(...p); group.rotation.y = rotation;
    this.box(group, [0.132, 0.118, 0.065], [0, 0.045, 0], 0xb9c7d1, { metalness: 0.45, roughness: 0.34 });
    this.box(group, [0.151, 0.018, 0.083], [0, 0.095, 0], C.blue);
    this.box(group, [0.145, 0.012, 0.079], [0, -0.01, 0], C.blue);
    this.cylinder(group, 0.029, 0.014, [0, 0.035, 0.044], 0xd9e3e9, 'z', { metalness: 0.7, roughness: 0.24 });
    this.cylinder(group, 0.009, 0.02, [0, 0.035, 0.055], C.navy, 'z');
    for (const x of [-0.052, 0.052]) for (const y of [0.003, 0.086])
      this.cylinder(group, 0.004, 0.004, [x, y, 0.035], 0x344e62, 'z');
    parent.add(group); return group;
  }
  wheel() {
    const group = new THREE.Group(), spin = new THREE.Group(); group.add(spin);
    this.cylinder(spin, 0.091, 0.083, [0, 0, 0], C.rubber, 'x', { roughness: 0.9 });
    this.cylinder(spin, 0.062, 0.091, [0, 0, 0], 0xc6d7e2, 'x', { metalness: 0.68, roughness: 0.3 });
    this.cylinder(spin, 0.025, 0.105, [0, 0, 0], C.blue, 'x');
    for (let i = 0; i < 10; i++) {
      const a = i * TAU / 10;
      const roller = new THREE.Mesh(new THREE.CapsuleGeometry(0.024, 0.044, 4, 8), this.mat(C.rubber, { roughness: 0.88 }));
      roller.position.set(0, Math.cos(a) * 0.098, Math.sin(a) * 0.098);
      roller.quaternion.setFromUnitVectors(UP, new THREE.Vector3(0, -Math.sin(a), Math.cos(a)));
      roller.castShadow = true; spin.add(roller);
      this.cylinder(spin, 0.005, 0.096, [0, Math.cos(a) * 0.043, Math.sin(a) * 0.043], 0x546e81, 'x');
    }
    const motor = this.cylinder(group, 0.046, 0.09, [-0.075, 0, 0], 0x30495b, 'x');
    group.userData = { spin, motor }; return group;
  }
  buildRobot() {
    const g = this.robotGroup;
    this.bridge = this.box(g, [0.19, 0.08, 1.25], [0, 0.025, 0], 0xc3d4df, { metalness: 0.7, roughness: 0.3 });
    this.box(g, [0.25, 0.13, 0.43], [0, 0.115, -0.04], C.navy);
    this.box(g, [0.26, 0.012, 0.44], [0, 0.188, -0.04], 0x496c85);
    for (const x of [-0.134, 0.134]) this.box(g, [0.015, 0.016, 0.36], [x, 0.17, -0.04],
      C.teal, { emissive: C.teal, emissiveIntensity: 0.6 });
    this.cylinder(g, 0.026, 0.017, [0, 0.205, 0.09], C.red);
    this.crossbars = [];
    for (const z of [0.56, -0.56]) this.crossbars.push(this.box(g, [0.39, 0.065, 0.13], [0, 0, z], 0x7f9aae, { metalness: 0.6 }));
    this.arms = []; this.wheels = [];
    for (let front = 0; front < 2; front++) for (let side = 0; side < 2; side++) {
      const sign = side ? 1 : -1, z = front ? -0.56 : 0.56;
      const servo1 = this.servo(g, [sign * 0.08, -0.04, z], side ? Math.PI : 0);
      const servo2 = this.servo(g, [sign * 0.074, 0, z + (front ? -0.105 : 0.105)], Math.PI / 2);
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.053, 1, 0.069), this.mat(C.metal, { metalness: 0.62, roughness: 0.35 }));
      arm.castShadow = true; g.add(arm);
      const inner = this.bar(g, [0, 0, 0], [0, -0.4, 0], 0.009, 0x4d6f86);
      const pivot = this.cylinder(g, 0.04, 0.10, [sign * 0.08, -0.075, z], 0x506f87, 'z');
      const wheel = this.wheel(); g.add(wheel); this.wheels.push(wheel);
      const knuckle = this.box(g, [0.065, 0.13, 0.072], [0, 0, 0], 0x7494ab);
      const lowerLink = this.bar(g, [0, 0, 0], [0, 1, 0], 0.009, 0xd1dfe8);
      this.arms.push({ sign, front, z, arm, inner, knuckle, lowerLink, servo1, servo2, pivot });
    }
    this.bar(g, [0, 0.15, -0.17], [0, 0.45, -0.24], 0.018, 0x597d96);
    this.box(g, [0.18, 0.055, 0.11], [0, 0.43, -0.24], 0x172e46);
    for (const x of [-0.06, 0.06]) this.cylinder(g, 0.006, 0.16, [x, 0.54, -0.24], 0x9bb4c9);
    this.radioLight = new THREE.Mesh(new THREE.SphereGeometry(0.02, 12, 8),
      this.mat(C.teal, { emissive: C.teal, emissiveIntensity: 1.2 }));
    this.radioLight.position.set(0, 0.47, -0.18); g.add(this.radioLight);
    this.bar(g, [-0.10, 0.06, -0.4], [-0.18, 0.37, -0.72], 0.018);
    this.bar(g, [0.10, 0.06, -0.4], [0.18, 0.37, -0.72], 0.018);
    this.bar(g, [-0.18, 0.37, -0.72], [0.18, 0.37, -0.72], 0.025, 0x182b3a);
    const name = label('TWIN V / SIM', 0.72);
    name.position.set(0, 0.30, 0.39); g.add(name);
    this.shadow = new THREE.Mesh(new THREE.CircleGeometry(0.83, 64),
      new THREE.MeshBasicMaterial({ color: 0x0c2131, transparent: true, opacity: 0.1, depthWrite: false }));
    this.shadow.rotation.x = -Math.PI / 2; this.scene.add(this.shadow);
  }
  buildLab() {
    this.box(this.labGroup, [18, 0.08, 18], [0, -0.06, 0], 0x456072, { roughness: 0.9 });
    const grid = new THREE.GridHelper(18, 36, 0x96b9cc, 0x69879a); grid.position.y = 0.003;
    grid.material.transparent = true; grid.material.opacity = 0.48; this.labGroup.add(grid);
    const ring = new THREE.Mesh(new THREE.RingGeometry(1.95, 1.99, 96),
      new THREE.MeshBasicMaterial({ color: C.teal, side: THREE.DoubleSide, transparent: true, opacity: 0.8 }));
    ring.rotation.x = -Math.PI / 2; ring.position.y = 0.008; this.labGroup.add(ring);
    const sign = label('MOBILITY LAB / REDUCED-ORDER MODEL', 4.7);
    sign.position.set(0, 1.6, -3.8); this.labGroup.add(sign);
    for (let i = 0; i < 4; i++) {
      const a = i * Math.PI / 2 + Math.PI / 4;
      this.cylinder(this.labGroup, 0.05, 0.36, [Math.cos(a) * 2.8, 0.18, Math.sin(a) * 2.8], C.amber);
    }
    this.labGroup.visible = false;
  }
  buildSafety() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(130 * 3), 3).setUsage(THREE.DynamicDrawUsage));
    this.safetyOutline = new THREE.LineLoop(geometry, new THREE.LineBasicMaterial({ color: C.teal, transparent: true, opacity: 0.82 }));
    this.safetyGroup.add(this.safetyOutline);
    this.safetyDisc = new THREE.Mesh(new THREE.CircleGeometry(1, 64),
      new THREE.MeshBasicMaterial({ color: C.teal, transparent: true, opacity: 0.055, side: THREE.DoubleSide, depthWrite: false }));
    this.safetyDisc.rotation.x = -Math.PI / 2; this.safetyGroup.add(this.safetyDisc);
  }
  person(color = 0x6093b6) {
    const p = new THREE.Group();
    const torso = new THREE.Mesh(new THREE.CapsuleGeometry(0.17, 0.43, 5, 12), this.mat(color));
    torso.position.y = 1.13; torso.castShadow = true; p.add(torso);
    const head = new THREE.Mesh(new THREE.SphereGeometry(0.13, 16, 12), this.mat(0xcbbcad));
    head.position.y = 1.61; head.castShadow = true; p.add(head);
    const legs = [], arms = [];
    for (const sign of [-1, 1]) {
      const leg = new THREE.Group(); leg.position.set(sign * 0.09, 0.86, 0);
      this.cylinder(leg, 0.062, 0.67, [0, -0.34, 0], 0x304454);
      this.box(leg, [0.12, 0.08, 0.24], [0, -0.73, 0.04], 0x1f2b35);
      p.add(leg); legs.push(leg);
      const arm = new THREE.Group(); arm.position.set(sign * 0.2, 1.35, 0);
      this.cylinder(arm, 0.045, 0.48, [0, -0.22, 0], color);
      this.cylinder(arm, 0.046, 0.14, [0, -0.50, 0], 0xcbbcad);
      p.add(arm); arms.push(arm);
    }
    p.userData = { legs, arms }; return p;
  }
  buildFollower() {
    this.follower = this.person(0x6473aa); this.followerGroup.add(this.follower);
    const sign = label('VIRTUAL FOLLOWER', 1.45, '#eaf8fc', '#343d65');
    sign.position.y = 1.96; this.follower.add(sign);
  }
  makeObstacle(o) {
    const g = new THREE.Group(), type = String(o.type || 'box').toLowerCase(); g.userData.type = type;
    if (/person|human|shopper|pedestrian/.test(type)) {
      g.userData.person = this.person(0x578b9d); g.add(g.userData.person);
    } else if (/cart|trolley/.test(type)) {
      const w = n(o.width, 0.64), d = n(o.depth, 0.85);
      this.box(g, [w, 0.035, d], [0, 0.18, 0], 0x7b94a3);
      const basket = this.box(g, [w, 0.48, d * 0.86], [0, 0.75, 0], 0x789aab,
        { transparent: true, opacity: 0.29, depthWrite: false, metalness: 0.7 }); basket.castShadow = false;
      for (const x of [-w / 2, w / 2]) for (const z of [-d * 0.42, d * 0.42]) {
        this.bar(g, [x, 0.15, z], [x, 0.99, z], 0.014, 0x9bb0bd);
        this.cylinder(g, 0.065, 0.045, [x, 0.07, z], C.rubber, 'x');
      }
      for (const y of [0.51, 0.67, 0.84, 0.99]) for (const z of [-d * 0.42, d * 0.42])
        this.bar(g, [-w / 2, y, z], [w / 2, y, z], 0.01, 0x9ab0be);
      this.bar(g, [-w / 2, 1.02, -d * 0.6], [w / 2, 1.02, -d * 0.6], 0.024, C.navy);
      this.box(g, [0.25, 0.28, 0.28], [-0.12, 0.68, 0.08], 0xe8b05e);
      this.box(g, [0.24, 0.23, 0.23], [0.15, 0.65, -0.09], 0x6bb8ae);
    } else {
      const w = n(o.width, n(o.radius, 0.25) * 2), d = n(o.depth, w), h = n(o.height, 0.35);
      this.box(g, [w, h, d], [0, h / 2, 0], 0xbe8b56);
      this.box(g, [w * 0.12, 0.005, d + 0.004], [0, h + 0.004, 0], 0xe8d9ad);
    }
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.42, 0.44, 48),
      new THREE.MeshBasicMaterial({ color: C.amber, side: THREE.DoubleSide, transparent: true, opacity: 0.45, depthWrite: false }));
    ring.rotation.x = -Math.PI / 2; ring.position.y = 0.018;
    ring.scale.setScalar(Math.max(0.7, n(o.radius, 0.4) / 0.42));
    ring.visible = this.layers.truth;
    // Truth toggles the diagnostic footprint, never the physical obstacle.
    g.userData.truthOverlay = ring;
    g.add(ring);
    return g;
  }
  updateObstacles(world) {
    const active = new Set();
    (world.obstacles || []).forEach((o, i) => {
      if (o.active === false || o.enabled === false) return;
      const key = String(o.id ?? i), type = String(o.type || 'box').toLowerCase(); active.add(key);
      let mesh = this.obstacles.get(key);
      if (!mesh || mesh.userData.type !== type) {
        if (mesh) this.obstacleGroup.remove(mesh);
        mesh = this.makeObstacle(o); this.obstacles.set(key, mesh); this.obstacleGroup.add(mesh);
      }
      const p = pos(o); mesh.position.set(n(p.x), n(p.z), n(p.y));
      const vx = n(o.vx), vy = n(o.vy);
      if (Math.hypot(vx, vy) > 0.01) mesh.rotation.y = Math.atan2(vx, vy);
      if (mesh.userData.person) {
        const phase = Math.hypot(vx, vy) > 0.02 ? Math.sin(this.time * 5.5 + i) * 0.28 : 0;
        mesh.userData.person.userData.legs.forEach((leg, k) => { leg.rotation.x = (k ? -1 : 1) * phase; });
        mesh.userData.person.userData.arms.forEach((arm, k) => { arm.rotation.x = (k ? 1 : -1) * phase; });
      }
    });
    for (const [key, mesh] of this.obstacles) if (!active.has(key)) {
      this.obstacleGroup.remove(mesh); mesh.traverse(o => o.geometry?.dispose()); this.obstacles.delete(key);
    }
  }
  updateRoute(snapshot, world) {
    const raw = snapshot.route?.points || world.route || [];
    const points = Array.isArray(raw) ? raw.map(p => Array.isArray(p) ? { x: p[0], y: p[1] } : p) : [];
    const key = JSON.stringify(points.map(p => [p.x, p.y]));
    if (key === this.routeKey) return;
    this.routeKey = key; this.clear(this.routeGroup); if (points.length < 2) return;
    const vertices = points.map(p => new THREE.Vector3(n(p.x), 0.025, n(p.y)));
    const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints(vertices),
      new THREE.LineDashedMaterial({ color: 0x168eaa, transparent: true, opacity: 0.85, dashSize: 0.24, gapSize: 0.14 }));
    line.computeLineDistances(); this.routeGroup.add(line);
    const goal = vertices.at(-1);
    const marker = new THREE.Mesh(new THREE.RingGeometry(0.38, 0.43, 48),
      new THREE.MeshBasicMaterial({ color: C.teal, side: THREE.DoubleSide, transparent: true, opacity: 0.9 }));
    marker.rotation.x = -Math.PI / 2; marker.position.copy(goal); this.routeGroup.add(marker);
    const sign = label('DESTINATION', 1.5, '#a8fff0', '#155258');
    sign.position.set(goal.x, 0.48, goal.z); this.routeGroup.add(sign);
  }
  updateEstimates(perception, snapshot) {
    let items = perception?.estimatedObstacles || perception?.observations || [];
    if (!Array.isArray(items)) items = [];
    const r = snapshot.robot, range = perception?.nearestDistance ?? perception?.range;
    if (!items.length && Number.isFinite(range) && range < 12 && (perception?.hazard || perception?.obstacleAhead)) {
      const yaw = n(r.yaw) + n(perception.bearing);
      items = [{ x: r.x + Math.cos(yaw) * range, y: r.y + Math.sin(yaw) * range, uncertainty: 0.5 }];
    }
    items = items.slice(0, 24);
    while (this.estimates.length < items.length) {
      const group = new THREE.Group();
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.35, 0.38, 48),
        new THREE.MeshBasicMaterial({ color: C.red, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false }));
      ring.rotation.x = -Math.PI / 2; ring.position.y = 0.035; group.add(ring);
      const cylinder = new THREE.Mesh(new THREE.CylinderGeometry(0.35, 0.35, 0.8, 24, 1, true),
        new THREE.MeshBasicMaterial({ color: C.red, transparent: true, opacity: 0.11, side: THREE.DoubleSide, depthWrite: false }));
      cylinder.position.y = 0.43; group.add(cylinder);
      this.estimates.push(group); this.estimateGroup.add(group);
    }
    this.estimates.forEach((mesh, i) => {
      const item = items[i]; mesh.visible = Boolean(item); if (!item) return;
      const p = pos(item); mesh.position.set(n(p.x), 0, n(p.y));
      const scale = Math.max(0.8, Math.min(3, n(item.uncertainty ?? item.radius, 0.35) / 0.35));
      mesh.scale.set(scale, 1, scale);
    });
  }
  update(snapshot, world = {}, perception = {}, dt = 1 / 60) {
    if (this.disposed || !snapshot?.robot) return;
    this.snapshot = snapshot; this.time = n(snapshot.time, this.time + dt);
    if (world !== this.lastWorld) {
      this.lastWorld = world; this.buildStore(world); this.routeKey = '';
      this.clear(this.obstacleGroup); this.obstacles.clear();
    }
    const lab = snapshot.scenario === 'lab' || snapshot.mode === 'lab';
    this.storeGroup.visible = !lab; this.labGroup.visible = lab;
    this.obstacleGroup.visible = !lab;
    for (const [group, layer] of [['rf', 'rf'], ['route', 'route'],
      ['estimate', 'estimates'], ['safety', 'safety'], ['follower', 'follower']])
      this[group + 'Group'].visible = !lab && this.layers[layer];
    if (this.scenario !== String(lab)) { this.scenario = String(lab); this.cameraReady = false; }
    const r = snapshot.robot, cfg = snapshot.config || {};
    const stance = n(r.stance, 30) * Math.PI / 180;
    const tire = n(cfg.wheelRadius ?? cfg.tireRadius, 0.12);
    const rideHeight = n(r.height, Math.cos(stance) * n(cfg.armLength, 0.5) + tire);
    const height = n(r.z, rideHeight), width = n(r.width, 0.16 + Math.sin(stance));
    const yaw = n(r.yaw), angle = Math.PI / 2 - yaw;
    this.robotGroup.position.set(n(r.x), height, n(r.y));
    this.robotGroup.rotation.set(-n(r.pitch), angle, n(r.roll), 'YXZ');
    const air = Math.max(0, height - rideHeight);
    this.shadow.position.set(n(r.x), 0.012, n(r.y)); this.shadow.scale.setScalar(1 + air * 0.30);
    this.shadow.material.opacity = Math.max(0.015, 0.12 - air * 0.07);
    const wheelbase = n(cfg.wheelbase, 1.12), hingeSpacing = n(cfg.hingeSpacing, 0.16);
    const bridgeOffset = n(cfg.bridgeOffset, 0.075);
    const track = n(r.track, width - n(cfg.tireWidth, 0.10));
    this.bridge.scale.z = (wheelbase + 0.13) / 1.25;
    this.crossbars[0].position.z = wheelbase / 2;
    this.crossbars[1].position.z = -wheelbase / 2;
    for (let i = 0; i < 4; i++) {
      const arm = this.arms[i], wx = arm.sign * Math.max(track / 2, 0.18);
      arm.z = (arm.front ? -1 : 1) * wheelbase / 2;
      const top = new THREE.Vector3(arm.sign * hingeSpacing / 2, -bridgeOffset, arm.z);
      arm.pivot.position.copy(top);
      arm.servo1.position.set(top.x, top.y + 0.035, arm.z);
      arm.servo2.position.set(arm.sign * 0.074, top.y + 0.075, arm.z + (arm.front ? -0.105 : 0.105));
      const swing = n(snapshot.servos?.[i * 2 + 1]?.angle) * Math.PI / 180;
      const offset = Math.sin(Math.max(-0.35, Math.min(0.35, swing))) * 0.075;
      const bottom = new THREE.Vector3(wx, tire - rideHeight, arm.z + offset);
      const delta = bottom.clone().sub(top);
      arm.arm.position.copy(top).add(bottom).multiplyScalar(0.5);
      arm.arm.scale.y = delta.length(); arm.arm.quaternion.setFromUnitVectors(UP, delta.normalize());
      this.setBar(arm.inner, top.clone().add(new THREE.Vector3(0, -0.04, -0.055)), bottom.clone().add(new THREE.Vector3(0, 0.025, -0.055)));
      arm.knuckle.position.set(wx, tire - rideHeight + 0.055, arm.z + offset);
      this.setBar(arm.lowerLink, bottom.clone().add(new THREE.Vector3(0, 0.04, 0)), bottom.clone().add(new THREE.Vector3(-arm.sign * 0.075, -0.07, 0)));
      const wheel = this.wheels[i], state = snapshot.wheels?.[i] || {};
      wheel.position.set(wx, tire - rideHeight, arm.z + offset); wheel.userData.motor.position.x = -arm.sign * 0.075;
      const speed = state.angularSpeed ?? state.omega ?? (Number.isFinite(state.rpm) ? state.rpm * TAU / 60 : n(r.v) / tire);
      if (Number.isFinite(state.angle)) wheel.userData.spin.rotation.x = state.angle;
      else wheel.userData.spin.rotation.x += n(speed) * Math.min(dt, 0.1);
    }
    const status = String(snapshot.status || snapshot.reason || '');
    const stopped = /stop|estop|blocked|obstacle/i.test(status), uncertain = !perception.valid || /hold|uncertain|sensor/i.test(status);
    const color = stopped ? C.red : uncertain ? C.amber : C.teal;
    this.radioLight.material.color.setHex(color); this.radioLight.material.emissive.setHex(color);
    const hx = Math.cos(yaw), hy = Math.sin(yaw);
    const stop = Math.max(0.1, Math.min(4.5, n(snapshot.safety?.stoppingDistance, 0.8)));
    const radius = Math.max(0.48, width / 2 + 0.16);
    const points = this.safetyOutline.geometry.attributes.position;
    for (let i = 0; i < 130; i++) {
      const a = i / 129 * TAU, lx = Math.cos(a) * radius, ly = Math.sin(a) * (0.62 + stop / 2) + stop / 2;
      points.setXYZ(i, n(r.x) + hx * ly + hy * lx, 0.025, n(r.y) + hy * ly - hx * lx);
    }
    points.needsUpdate = true; this.safetyOutline.geometry.computeBoundingSphere();
    this.safetyOutline.material.color.setHex(color); this.safetyDisc.material.color.setHex(color);
    this.safetyDisc.position.set(r.x + hx * stop / 2, 0.018, r.y + hy * stop / 2);
    this.safetyDisc.scale.set(radius, 0.62 + stop / 2, 1);
    this.safetyDisc.rotation.set(-Math.PI / 2, 0, -Math.atan2(hx, hy));
    this.updateObstacles(world); this.updateRoute(snapshot, world); this.updateEstimates(perception, snapshot);
    (this.anchorViews || []).forEach((view, i) => {
      const p = view.line.geometry.attributes.position;
      p.setXYZ(0, view.x, view.height, view.y); p.setXYZ(1, r.x, height + 0.48, r.y); p.needsUpdate = true;
      view.line.geometry.computeBoundingSphere(); view.line.computeLineDistances();
      view.line.material.opacity = perception.valid ? 0.28 : 0.10;
      const phase = (this.time * 0.5 + i * 0.2) % 1;
      view.pulse.scale.setScalar(1 + phase * 2.1); view.pulse.material.opacity = 0.38 * (1 - phase);
    });
    this.follower.position.set(r.x - hx * 1.65, 0, r.y - hy * 1.65); this.follower.rotation.y = angle;
    const phase = Math.sin(this.time * 6) * Math.min(0.35, Math.abs(n(r.v)) * 0.6);
    this.follower.userData.legs.forEach((leg, i) => { leg.rotation.x = (i ? -1 : 1) * phase; });
    this.follower.userData.arms.forEach((arm, i) => { arm.rotation.x = (i ? 1 : -1) * phase - 0.25; });
    this.updateCamera(dt);
  }
  updateCamera(dt) {
    const r = this.snapshot.robot, target = new THREE.Vector3(n(r.x), Math.max(0.3, n(r.z, 0.6)), n(r.y));
    const yaw = n(r.yaw), dir = new THREE.Vector3(Math.cos(yaw), 0, Math.sin(yaw));
    const side = new THREE.Vector3(dir.z, 0, -dir.x);
    let desired, look = target.clone(); this.camera.up.set(0, 1, 0);
    if (this.mode === 'top') {
      desired = target.clone().add(new THREE.Vector3(0.001, this.orbit.distance * 1.7, 0.001));
      this.camera.up.set(0, 0, -1); look.y = 0;
    } else if (this.mode === 'robot') {
      desired = target.clone().add(new THREE.Vector3(0, 0.38, 0)).addScaledVector(dir, 0.32);
      look = desired.clone().addScaledVector(dir, 6).add(new THREE.Vector3(0, -0.35, 0));
    } else if (this.mode === 'follow') {
      desired = target.clone().addScaledVector(dir, -this.orbit.distance * 0.64)
        .addScaledVector(side, this.orbit.distance * 0.47).add(new THREE.Vector3(0, this.orbit.distance * 0.57, 0));
      look.addScaledVector(dir, 0.9);
    } else {
      const { distance: d, elevation: e, azimuth: a } = this.orbit;
      desired = target.clone().add(new THREE.Vector3(Math.sin(a) * Math.cos(e) * d, Math.sin(e) * d, Math.cos(a) * Math.cos(e) * d));
    }
    const blend = this.cameraReady ? 1 - Math.exp(-Math.max(0.001, dt) * 7) : 1;
    this.camera.position.lerp(desired, blend); this.target.lerp(look, blend);
    this.camera.lookAt(this.target); this.cameraReady = true;
    this.sun.target.position.set(r.x, 0, r.y);
  }
  setCamera(mode) {
    if (!['orbit', 'follow', 'top', 'robot'].includes(mode)) return;
    this.mode = mode; this.cameraReady = false;
    if (this.snapshot) this.updateCamera(1 / 60);
  }
  setLayers(options = {}) {
    Object.assign(this.layers, options);
    if ('truth' in options) {
      for (const mesh of this.obstacles.values()) {
        if (mesh.userData.truthOverlay) mesh.userData.truthOverlay.visible = this.layers.truth;
      }
    }
  }
  resize(width, height) {
    const rect = this.container.getBoundingClientRect();
    const w = Math.max(2, Math.floor(width || rect.width || 800)), h = Math.max(2, Math.floor(height || rect.height || 500));
    if (this.width === w && this.height === h) return;
    this.width = w; this.height = h; this._renderer.setSize(w, h, false);
    this.camera.aspect = w / h; this.camera.updateProjectionMatrix();
  }
  render() { if (!this.disposed) this._renderer.render(this.scene, this.camera); }
  installControls() {
    const canvas = this._canvas;
    this.onDown = e => {
      if (e.button !== 0 && e.button !== 2) return;
      this.pointer = { x: e.clientX, y: e.clientY, id: e.pointerId };
      canvas.setPointerCapture?.(e.pointerId); this.setCamera('orbit');
    };
    this.onMove = e => {
      if (!this.pointer) return;
      this.orbit.azimuth -= (e.clientX - this.pointer.x) * 0.006;
      this.orbit.elevation = Math.max(0.12, Math.min(1.48, this.orbit.elevation + (e.clientY - this.pointer.y) * 0.005));
      this.pointer.x = e.clientX; this.pointer.y = e.clientY;
    };
    this.onUp = () => { if (this.pointer) canvas.releasePointerCapture?.(this.pointer.id); this.pointer = null; };
    this.onWheel = e => { e.preventDefault(); this.orbit.distance = Math.max(2.2, Math.min(24, this.orbit.distance * Math.exp(e.deltaY * 0.001))); };
    this.onContext = e => e.preventDefault();
    canvas.addEventListener('pointerdown', this.onDown); canvas.addEventListener('pointermove', this.onMove);
    canvas.addEventListener('pointerup', this.onUp); canvas.addEventListener('pointercancel', this.onUp);
    canvas.addEventListener('wheel', this.onWheel, { passive: false }); canvas.addEventListener('contextmenu', this.onContext);
  }
  dispose() {
    if (this.disposed) return; this.disposed = true; this.resizeObserver?.disconnect();
    for (const [event, callback] of [['pointerdown', this.onDown], ['pointermove', this.onMove], ['pointerup', this.onUp],
      ['pointercancel', this.onUp], ['wheel', this.onWheel], ['contextmenu', this.onContext]]) this._canvas.removeEventListener(event, callback);
    this.scene.traverse(o => { o.geometry?.dispose(); o.userData.ownTexture?.dispose(); if (o.isSprite) o.material?.dispose(); });
    for (const material of this.materials.values()) material.dispose();
    this._renderer.dispose();
  }
}
export default View3D;
