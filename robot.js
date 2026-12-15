import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { computeForwardKinematics } from './kinematics.js';

export class RobotSimulator {
  constructor(container, config) {
    this.container = container;
    this.config = config;
    this.jointAngles = [0, -55, 85, -30, 0, 0];
    this.linkUnits = [];
    this.axesHelpers = [];

    this.initScene();
    this.initHelpers();
  }

  initScene() {
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x030712);

    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    this.camera = new THREE.PerspectiveCamera(45, w / h, 0.01, 25);
    this.camera.position.set(1.15, 0.95, 1.35);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(window.devicePixelRatio);
    this.renderer.shadowMap.enabled = true;
    this.container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0.15, 0.35, 0);
    this.controls.enableDamping = true;

    const ambient = new THREE.AmbientLight(0xffffff, 0.8);
    this.scene.add(ambient);

    const dirLight = new THREE.DirectionalLight(0xffffff, 1.3);
    dirLight.position.set(2.5, 4.5, 3);
    dirLight.castShadow = true;
    this.scene.add(dirLight);

    const fillLight = new THREE.DirectionalLight(0x86efac, 0.45);
    fillLight.position.set(-2, 2, -2);
    this.scene.add(fillLight);

    // Зелена координатна мрежа
    const grid = new THREE.GridHelper(3, 30, 0x22c55e, 0x166534);
    this.scene.add(grid);

    window.addEventListener('resize', () => {
      const nw = this.container.clientWidth;
      const nh = this.container.clientHeight;
      this.camera.aspect = nw / nh;
      this.camera.updateProjectionMatrix();
      this.renderer.setSize(nw, nh);
    });
  }

  initHelpers() {
    // Целен маркер за инверзна кинематика (позиција + оски за ориентација)
    const targetGeo = new THREE.SphereGeometry(0.022, 20, 20);
    const targetMat = new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0x7f1d1d });
    this.targetMarker = new THREE.Mesh(targetGeo, targetMat);
    this.targetMarker.position.set(0.3, 0.4, -0.2);

    const targetAxes = new THREE.AxesHelper(0.14);
    this.targetMarker.add(targetAxes);
    this.axesHelpers.push(targetAxes);
    this.scene.add(this.targetMarker);

    // Работен простор (Workspace сфера)
    const wsGeo = new THREE.SphereGeometry(0.85, 32, 24);
    const wsMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      wireframe: true,
      transparent: true,
      opacity: 0.12
    });
    this.workspaceMesh = new THREE.Mesh(wsGeo, wsMat);
    this.workspaceMesh.position.set(0, 0.09, 0);
    this.workspaceMesh.visible = false;
    this.scene.add(this.workspaceMesh);

    // Достижливи точки
    const pts = [];
    for (let i = 0; i < 600; i++) {
      const r = 0.25 + Math.random() * 0.6;
      const theta = Math.random() * Math.PI * 2;
      const phi = Math.random() * Math.PI * 0.65;
      pts.push(
        r * Math.sin(phi) * Math.cos(theta),
        0.1 + r * Math.cos(phi),
        r * Math.sin(phi) * Math.sin(theta)
      );
    }
    const ptsGeo = new THREE.BufferGeometry();
    ptsGeo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    const ptsMat = new THREE.PointsMaterial({ color: 0x34d399, size: 0.015 });
    this.reachablePoints = new THREE.Points(ptsGeo, ptsMat);
    this.reachablePoints.visible = false;
    this.scene.add(this.reachablePoints);
  }

  async loadModels() {
    const loader = new STLLoader();

    // База на подот (y = 0)
    const basePedestal = new THREE.Mesh(
      new THREE.CylinderGeometry(0.08, 0.1, 0.04, 24),
      new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.5, roughness: 0.4 })
    );
    basePedestal.position.set(0, 0.02, 0);
    this.scene.add(basePedestal);

    // Проверка и вчитување на STL фајловите
    const stlPaths = [
      ...this.config.joints.map((j) => j.stl),
      this.config.endEffectorStl
    ];
    for (const path of stlPaths) {
      const geom = await loader.loadAsync(path);
      geom.computeBoundingBox();
    }

    const jointMat = new THREE.MeshStandardMaterial({
      color: 0x64748b,
      metalness: 0.45,
      roughness: 0.35
    });
    const linkMat = new THREE.MeshStandardMaterial({
      color: 0xcbd5e1,
      metalness: 0.3,
      roughness: 0.4
    });

    for (let i = 0; i < 6; i++) {
      const unit = new THREE.Group();

      const jointSphere = new THREE.Mesh(new THREE.SphereGeometry(0.036, 18, 18), jointMat);
      unit.add(jointSphere);

      const strutGeo = new THREE.CylinderGeometry(0.024, 0.028, 1, 16);
      strutGeo.translate(0, 0.5, 0);
      strutGeo.rotateX(Math.PI / 2);
      const strutMesh = new THREE.Mesh(strutGeo, i % 2 === 0 ? linkMat : jointMat);
      unit.add(strutMesh);

      const axes = new THREE.AxesHelper(0.11);
      unit.add(axes);
      this.axesHelpers.push(axes);

      this.scene.add(unit);
      this.linkUnits.push({ unit, strutMesh });
    }

    // Краен ефектор со јасно видливи оски за ротација (Roll, Pitch, Yaw)
    const tipGroup = new THREE.Group();
    const tipMesh = new THREE.Mesh(
      new THREE.BoxGeometry(0.05, 0.03, 0.09),
      new THREE.MeshStandardMaterial({ color: 0xf8fafc, metalness: 0.4, roughness: 0.3 })
    );
    tipGroup.add(tipMesh);

    const tipAxes = new THREE.AxesHelper(0.18);
    tipGroup.add(tipAxes);
    this.axesHelpers.push(tipAxes);

    this.scene.add(tipGroup);
    this.tipGroup = tipGroup;

    this.updatePose(this.jointAngles);
  }

  updatePose(anglesDeg) {
    this.jointAngles = [...anglesDeg];
    const fk = computeForwardKinematics(this.jointAngles, this.config.joints);

    const points = [new THREE.Vector3(0, 0.04, 0)];
    for (let i = 0; i < fk.transforms.length; i++) {
      const pos = new THREE.Vector3();
      pos.setFromMatrixPosition(fk.transforms[i]);
      pos.y = Math.max(0.02, pos.y);
      points.push(pos);
    }

    for (let i = 0; i < this.linkUnits.length; i++) {
      const start = points[i];
      const end = points[i + 1] || start.clone().add(new THREE.Vector3(0, 0.08, 0));
      const dir = new THREE.Vector3().subVectors(end, start);
      const len = Math.max(0.02, dir.length());

      const { unit, strutMesh } = this.linkUnits[i];
      unit.position.copy(start);
      unit.lookAt(end);
      strutMesh.scale.set(1, 1, len);
    }

    const lastPt = points[points.length - 1];
    this.tipGroup.position.copy(lastPt);
    this.tipGroup.quaternion.copy(fk.quaternion);

    return fk;
  }

  setAxesVisible(visible) {
    this.axesHelpers.forEach((a) => (a.visible = visible));
  }

  setWorkspaceVisible(visible) {
    this.workspaceMesh.visible = visible;
  }

  setReachableVisible(visible) {
    this.reachablePoints.visible = visible;
  }

  updateTargetMarker(x, y, z) {
    this.targetMarker.position.set(x, z, -y);
  }

  animateToAngles(targetAngles, onFrameUpdate, durationMs = 700) {
    const startAngles = [...this.jointAngles];
    const startTime = performance.now();

    const step = (now) => {
      const t = Math.min(1, (now - startTime) / durationMs);
      const ease = t < 0.5 ? 2 * t * t : -1 + (4 - 2 * t) * t;
      const current = startAngles.map((s, idx) => s + (targetAngles[idx] - s) * ease);

      const fk = this.updatePose(current);
      onFrameUpdate(current, fk);

      if (t < 1) requestAnimationFrame(step);
    };
    requestAnimationFrame(step);
  }

  startRenderLoop() {
    const animate = () => {
      requestAnimationFrame(animate);
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
    };
    animate();
  }
}