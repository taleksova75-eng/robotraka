import * as THREE from 'three';
import { RobotSimulator } from './robot.js';
import { solveInverseKinematics } from './kinematics.js';

const FALLBACK_CONFIG = {
  robotName: 'Universal Robots UR5 (6-DOF)',
  joints: [
    {
      name: 'Основа (Base)',
      stl: 'models/base.stl',
      dh: { a: 0, d: 0.09, alpha: -Math.PI / 2, thetaOffset: 0 },
      limits: { min: -180, max: 180 },
      color: '#94a3b8'
    },
    {
      name: 'Рамо (Shoulder)',
      stl: 'models/shoulder.stl',
      dh: { a: 0.425, d: 0, alpha: 0, thetaOffset: 0 },
      limits: { min: -180, max: 180 },
      color: '#cbd5e1'
    },
    {
      name: 'Лактот (Elbow)',
      stl: 'models/upperarm.stl',
      dh: { a: 0.392, d: 0, alpha: 0, thetaOffset: 0 },
      limits: { min: -180, max: 180 },
      color: '#94a3b8'
    },
    {
      name: 'Зглоб 1 (Wrist 1)',
      stl: 'models/forearm.stl',
      dh: { a: 0, d: 0.11, alpha: -Math.PI / 2, thetaOffset: 0 },
      limits: { min: -180, max: 180 },
      color: '#cbd5e1'
    },
    {
      name: 'Зглоб 2 (Wrist 2)',
      stl: 'models/wrist1.stl',
      dh: { a: 0, d: 0.095, alpha: Math.PI / 2, thetaOffset: 0 },
      limits: { min: -180, max: 180 },
      color: '#94a3b8'
    },
    {
      name: 'Зглоб 3 (Wrist 3)',
      stl: 'models/wrist2.stl',
      dh: { a: 0, d: 0.085, alpha: 0, thetaOffset: 0 },
      limits: { min: -180, max: 180 },
      color: '#e2e8f0'
    }
  ],
  endEffectorStl: 'models/wrist3.stl'
};

let simulator;
let config = FALLBACK_CONFIG;

async function init() {
  try {
    const res = await fetch('config.json');
    if (res.ok) {
      config = await res.json();
    }
  } catch (err) {
    console.warn('Се користи вградена конфигурација:', err);
  }

  const container = document.getElementById('canvas-container');
  simulator = new RobotSimulator(container, config);
  simulator.startRenderLoop();

  buildFKSliders();
  setupTabs();
  setupEventListeners();

  try {
    await simulator.loadModels();
    const initialFK = simulator.updatePose(simulator.jointAngles);
    refreshTelemetry(simulator.jointAngles, initialFK);
    setStatus('Статус: STL моделите се вчитани.', true);
  } catch (err) {
    console.error('Грешка при вчитување на STL моделите:', err);
    setStatus(`Грешка при STL вчитување: ${err.message}`, false);
  }
}

function buildFKSliders() {
  const host = document.getElementById('joint-sliders');
  host.innerHTML = '';

  config.joints.forEach((joint, idx) => {
    const wrap = document.createElement('div');
    wrap.className = 'slider-group';
    wrap.innerHTML = `
      <label>
        <span>${joint.name}</span>
        <span id="joint-val-${idx}">${simulator.jointAngles[idx].toFixed(1)}°</span>
      </label>
      <input type="range" id="joint-slider-${idx}"
        min="${joint.limits.min}" max="${joint.limits.max}" step="1"
        value="${simulator.jointAngles[idx]}" />
    `;
    host.appendChild(wrap);

    const slider = wrap.querySelector('input');
    slider.addEventListener('input', (e) => {
      const angles = [...simulator.jointAngles];
      angles[idx] = parseFloat(e.target.value);
      const fk = simulator.updatePose(angles);
      refreshTelemetry(angles, fk);
    });
  });
}

function setupTabs() {
  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
      document.querySelectorAll('.tab-content').forEach((c) => c.classList.remove('active'));
      btn.classList.add('active');
      document.getElementById(btn.dataset.tab).classList.add('active');
    });
  });
}

function setupEventListeners() {
  document.getElementById('btn-reset-fk').addEventListener('click', () => {
    const zeroAngles = [0, -55, 85, -30, 0, 0];
    simulator.animateToAngles(zeroAngles, (angles, fk) => {
      syncSlidersToAngles(angles);
      refreshTelemetry(angles, fk);
    });
    setStatus('Ресетирано во почетна положба.', true);
  });

  document.getElementById('chk-axes').addEventListener('change', (e) => {
    simulator.setAxesVisible(e.target.checked);
  });

  document.getElementById('chk-workspace').addEventListener('change', (e) => {
    simulator.setWorkspaceVisible(e.target.checked);
  });

  document.getElementById('chk-reachable').addEventListener('change', (e) => {
    simulator.setReachableVisible(e.target.checked);
  });

  ['ik-x', 'ik-y', 'ik-z', 'ik-roll', 'ik-pitch', 'ik-yaw'].forEach((id) => {
    document.getElementById(id).addEventListener('input', updateIKLabelsAndMarker);
  });
  updateIKLabelsAndMarker();

  document.getElementById('btn-solve-ik').addEventListener('click', () => {
    const tx = parseFloat(document.getElementById('ik-x').value);
    const ty = parseFloat(document.getElementById('ik-y').value);
    const tz = parseFloat(document.getElementById('ik-z').value);

    const roll = parseFloat(document.getElementById('ik-roll').value);
    const pitch = parseFloat(document.getElementById('ik-pitch').value);
    const yaw = parseFloat(document.getElementById('ik-yaw').value);

    const fixedOri = document.getElementById('chk-fixed-ori').checked;
    const posOnly = document.getElementById('chk-pos-only').checked && !fixedOri;

    const targetVec = new THREE.Vector3(tx, tz, -ty);

    const result = solveInverseKinematics(
      targetVec,
      { roll, pitch, yaw },
      simulator.jointAngles,
      config.joints,
      { positionOnly: posOnly, solutionMode: 'elbow-up' }
    );

    if (!result.success) {
      setStatus(`Грешка: ${result.reason}`, false);
      return;
    }

    setStatus('IK решението е пронајдено! Анимирам движење...', true);
    simulator.animateToAngles(result.angles, (angles, fk) => {
      syncSlidersToAngles(angles);
      refreshTelemetry(angles, fk);
    });
  });

  document.getElementById('btn-reset-ik').addEventListener('click', () => {
    document.getElementById('ik-x').value = 0.30;
    document.getElementById('ik-y').value = 0.20;
    document.getElementById('ik-z').value = 0.40;
    document.getElementById('ik-roll').value = 0;
    document.getElementById('ik-pitch').value = 0;
    document.getElementById('ik-yaw').value = 0;
    updateIKLabelsAndMarker();
    setStatus('IK параметрите се ресетирани.', true);
  });
}

function updateIKLabelsAndMarker() {
  const x = parseFloat(document.getElementById('ik-x').value);
  const y = parseFloat(document.getElementById('ik-y').value);
  const z = parseFloat(document.getElementById('ik-z').value);
  const rollDeg = parseFloat(document.getElementById('ik-roll').value);
  const pitchDeg = parseFloat(document.getElementById('ik-pitch').value);
  const yawDeg = parseFloat(document.getElementById('ik-yaw').value);

  document.getElementById('val-ik-x').textContent = x.toFixed(2);
  document.getElementById('val-ik-y').textContent = y.toFixed(2);
  document.getElementById('val-ik-z').textContent = z.toFixed(2);
  document.getElementById('val-ik-roll').textContent = rollDeg;
  document.getElementById('val-ik-pitch').textContent = pitchDeg;
  document.getElementById('val-ik-yaw').textContent = yawDeg;

  simulator.updateTargetMarker(x, y, z);
  simulator.targetMarker.rotation.set(
    THREE.MathUtils.degToRad(pitchDeg),
    THREE.MathUtils.degToRad(yawDeg),
    THREE.MathUtils.degToRad(rollDeg),
    'ZYX'
  );
}

function syncSlidersToAngles(angles) {
  angles.forEach((deg, idx) => {
    const slider = document.getElementById(`joint-slider-${idx}`);
    const label = document.getElementById(`joint-val-${idx}`);
    if (slider) slider.value = deg;
    if (label) label.textContent = `${deg.toFixed(1)}°`;
  });
}

function refreshTelemetry(angles, fk) {
  angles.forEach((deg, idx) => {
    const label = document.getElementById(`joint-val-${idx}`);
    if (label) label.textContent = `${deg.toFixed(1)}°`;
  });

  document.getElementById('ee-x').textContent = fk.position.x.toFixed(3);
  document.getElementById('ee-y').textContent = (-fk.position.z).toFixed(3);
  document.getElementById('ee-z').textContent = fk.position.y.toFixed(3);

  document.getElementById('ee-roll').textContent = fk.rpyDeg.roll.toFixed(1);
  document.getElementById('ee-pitch').textContent = fk.rpyDeg.pitch.toFixed(1);
  document.getElementById('ee-yaw').textContent = fk.rpyDeg.yaw.toFixed(1);
}

function setStatus(msg, isOk) {
  const banner = document.getElementById('status-banner');
  if (!banner) return;
  banner.textContent = msg;
  banner.className = isOk ? 'status-ok' : 'status-err';
}

init();