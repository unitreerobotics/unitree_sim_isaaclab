// Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
// License: Apache License, Version 2.0
// 3D robot view of the calibration page (arm excitation preview): the robot's URDF model (launcher/urdf_model.py:
// joint tree + simplified visual meshes) rendered with three.js, posed by joint angles, a floor with the safety ring.
import * as THREE from "three";
import { OrbitControls } from "three/addons/OrbitControls.js";

function b64(str, Type) {
  const bin = atob(str), buf = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) buf[i] = bin.charCodeAt(i);
  return new Type(buf.buffer);
}

export class Arm3D {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(35, 1, 0.01, 50);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.addEventListener("change", () => this.render());
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x8a8f98, 1.6));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6); sun.position.set(2, 4, 3); this.scene.add(sun);
    const fill = new THREE.DirectionalLight(0xffffff, 0.6); fill.position.set(-3, 2, -2); this.scene.add(fill);
    this.joints = {}; this.links = {}; this.robot = null; this.floor = null; this.ring = null; this.highlight = [];
    this.resize();
    new ResizeObserver(() => this.resize()).observe(canvas);
    const loop = () => { if (this.controls.update()) this.render(); requestAnimationFrame(loop); };
    requestAnimationFrame(loop);
  }

  resize() {
    const w = this.canvas.clientWidth || this.canvas.width, h = this.canvas.clientHeight || this.canvas.height;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / Math.max(1, h); this.camera.updateProjectionMatrix(); this.render();
  }

  render() { this.renderer.render(this.scene, this.camera); }

  setModel(model) {
    if (this.robot) { this.scene.remove(this.robot); this.robot.traverse((o) => { o.geometry?.dispose(); o.material?.dispose?.(); }); }
    const geoms = model.meshes.map((m) => {
      const g = new THREE.BufferGeometry();
      g.setAttribute("position", new THREE.BufferAttribute(b64(m.p, Float32Array), 3));
      g.setIndex(new THREE.BufferAttribute(b64(m.i, Uint32Array), 1));
      g.computeVertexNormals();
      return g;
    });
    // URDF tree: link object -> (joint origin -> joint motion -> child link object); Z up -> three.js Y up
    const robot = new THREE.Group(); robot.rotation.x = -Math.PI / 2;
    this.links = { [model.base]: new THREE.Group() }; this.joints = {};
    robot.add(this.links[model.base]);
    const byParent = {};
    for (const j of model.joints) (byParent[j.parent] ||= []).push(j);
    const grow = (link) => {
      for (const j of byParent[link] || []) {
        const origin = new THREE.Group();
        origin.position.set(...j.xyz); origin.rotation.set(j.rpy[0], j.rpy[1], j.rpy[2], "ZYX");
        const motion = new THREE.Group(), child = new THREE.Group();
        origin.add(motion); motion.add(child); this.links[link].add(origin);
        this.links[j.child] = child;
        this.joints[j.name] = { ...j, motion, axis: new THREE.Vector3(...j.axis).normalize() };
        grow(j.child);
      }
    };
    grow(model.base);
    this.meshesByLink = {};
    for (const v of model.visuals) {
      const mat = new THREE.MeshStandardMaterial({ color: new THREE.Color(v.color[0], v.color[1], v.color[2]), metalness: 0.15, roughness: 0.55,
        transparent: v.color[3] < 1, opacity: v.color[3] });
      const mesh = new THREE.Mesh(geoms[v.mesh], mat);
      mesh.position.set(...v.xyz); mesh.rotation.set(v.rpy[0], v.rpy[1], v.rpy[2], "ZYX");
      this.links[v.link]?.add(mesh);
      (this.meshesByLink[v.link] ||= []).push(mesh);
    }
    this.robot = robot; this.scene.add(robot);
    robot.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(robot);
    this.box = box;
    this.floorY = box.min.y;
    this._makeFloor(this.ringRadius || 1.3);
    this.view("front");
  }

  _makeFloor(radius) {
    if (this.floor) this.scene.remove(this.floor);
    const g = new THREE.Group();
    const grid = new THREE.GridHelper(Math.max(4, Math.ceil(radius * 2 + 1)), Math.max(8, Math.ceil(radius * 2 + 1) * 2), 0x9aa3ad, 0xc8cdd3);
    grid.material.transparent = true; grid.material.opacity = 0.55; g.add(grid);
    const disc = new THREE.Mesh(new THREE.CircleGeometry(radius, 96), new THREE.MeshBasicMaterial({ color: 0xdc2626, transparent: true, opacity: 0.07, depthWrite: false }));
    disc.rotation.x = -Math.PI / 2; disc.position.y = 0.001; g.add(disc);
    const ring = new THREE.Mesh(new THREE.RingGeometry(radius - 0.025, radius, 128), new THREE.MeshBasicMaterial({ color: 0xdc2626, side: THREE.DoubleSide }));
    ring.rotation.x = -Math.PI / 2; ring.position.y = 0.002; g.add(ring);
    g.position.y = this.floorY ?? 0;
    this.floor = g; this.scene.add(g); this.render();
  }

  setSafeRadius(r) { this.ringRadius = r; if (this.robot) this._makeFloor(r); }

  setJoints(values) {  // {joint name: angle [rad] / position [m]}
    for (const [name, v] of Object.entries(values)) {
      const j = this.joints[name]; if (!j) continue;
      if (j.type === "prismatic") j.motion.position.copy(j.axis).multiplyScalar(v);
      else j.motion.quaternion.setFromAxisAngle(j.axis, v);
    }
    this.render();
  }

  setHighlight(jointNames) {  // links moved by these joints glow (the joint being excited)
    for (const m of this.highlight) m.material.emissive?.setRGB(0, 0, 0);
    this.highlight = [];
    for (const name of jointNames || []) {
      const j = this.joints[name]; if (!j) continue;
      for (const m of this.meshesByLink[j.child] || []) { m.material.emissive.setRGB(0.15, 0.35, 0.9); this.highlight.push(m); }
    }
    this.render();
  }

  view(preset) {
    if (!this.box) return;
    const c = this.box.getCenter(new THREE.Vector3()), size = this.box.getSize(new THREE.Vector3());
    const d = Math.max(size.x, size.y, size.z) * 2.3;
    const dirs = { front: [0.95, 0.35, 0.75], side: [0.05, 0.25, 1.0], top: [0.001, 1.0, 0.001], back: [-0.9, 0.4, -0.6] };
    const v = new THREE.Vector3(...(dirs[preset] || dirs.front)).normalize().multiplyScalar(preset === "top" ? Math.max(d, (this.ringRadius || 1.3) * 3.2) : d);
    // three.js view of the URDF frame: robot forward (+x) = three +x, left (+y) = three -z
    this.controls.target.copy(c);
    this.camera.position.copy(c).add(v);
    this.camera.up.set(preset === "top" ? -1 : 0, preset === "top" ? 0 : 1, 0);
    this.camera.lookAt(c); this.controls.update(); this.render();
  }
}

window.Arm3D = Arm3D;
window.dispatchEvent(new Event("arm3d-ready"));
