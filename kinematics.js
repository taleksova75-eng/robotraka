import * as THREE from 'three';

export function dhTransform(a, alpha, d, theta) {
  const ct = Math.cos(theta);
  const st = Math.sin(theta);
  const ca = Math.cos(alpha);
  const sa = Math.sin(alpha);

  const m = new THREE.Matrix4();
  m.set(
    ct, -st * ca,  st * sa, a * ct,
    st,  ct * ca, -ct * sa, a * st,
     0,       sa,       ca,      d,
     0,        0,        0,      1
  );
  return m;
}

export function computeForwardKinematics(anglesDeg, jointsConfig) {
  const transforms = [];
  let current = new THREE.Matrix4().makeRotationX(-Math.PI / 2);

  for (let i = 0; i < jointsConfig.length; i++) {
    const { a, d, alpha, thetaOffset } = jointsConfig[i].dh;
    const theta = THREE.MathUtils.degToRad(anglesDeg[i]) + thetaOffset;
    const T_i = dhTransform(a, alpha, d, theta);
    current = current.clone().multiply(T_i);
    transforms.push(current.clone());
  }

  const position = new THREE.Vector3();
  const quaternion = new THREE.Quaternion();
  const scale = new THREE.Vector3();
  current.decompose(position, quaternion, scale);

  const euler = new THREE.Euler().setFromQuaternion(quaternion, 'ZYX');

  return {
    transforms,
    endEffectorMatrix: current,
    position,
    quaternion,
    rpyDeg: {
      roll: THREE.MathUtils.radToDeg(euler.x),
      pitch: THREE.MathUtils.radToDeg(euler.y),
      yaw: THREE.MathUtils.radToDeg(euler.z)
    }
  };
}

export function computeJacobian(anglesDeg, jointsConfig) {
  const eps = 0.05;
  const epsRad = THREE.MathUtils.degToRad(eps);
  const baseFK = computeForwardKinematics(anglesDeg, jointsConfig);
  const J = Array.from({ length: 6 }, () => Array(6).fill(0));

  for (let j = 0; j < 6; j++) {
    const perturbed = [...anglesDeg];
    perturbed[j] += eps;
    const fkPlus = computeForwardKinematics(perturbed, jointsConfig);

    J[0][j] = (fkPlus.position.x - baseFK.position.x) / epsRad;
    J[1][j] = (fkPlus.position.y - baseFK.position.y) / epsRad;
    J[2][j] = (fkPlus.position.z - baseFK.position.z) / epsRad;

    const qDiff = fkPlus.quaternion.clone().multiply(baseFK.quaternion.clone().invert());
    const angle = 2 * Math.acos(THREE.MathUtils.clamp(qDiff.w, -1, 1));
    const sinHalf = Math.sqrt(Math.max(0, 1 - qDiff.w * qDiff.w));
    if (sinHalf > 1e-6) {
      J[3][j] = ((qDiff.x / sinHalf) * angle) / epsRad;
      J[4][j] = ((qDiff.y / sinHalf) * angle) / epsRad;
      J[5][j] = ((qDiff.z / sinHalf) * angle) / epsRad;
    }
  }
  return J;
}

export function solveInverseKinematics(targetPos, targetRPYDeg, currentAngles, jointsConfig, options = {}) {
  const maxReach = 0.98;
  if (targetPos.length() > maxReach || targetPos.y < -0.05) {
    return { success: false, reason: 'Целната точка е надвор од работниот простор (workspace)!' };
  }

  let q = [...currentAngles];
  const targetQuat = new THREE.Quaternion().setFromEuler(
    new THREE.Euler(
      THREE.MathUtils.degToRad(targetRPYDeg.roll || 0),
      THREE.MathUtils.degToRad(targetRPYDeg.pitch || 0),
      THREE.MathUtils.degToRad(targetRPYDeg.yaw || 0),
      'ZYX'
    )
  );

  const useOrientation = !options.positionOnly;
  const maxIter = 450;

  for (let iter = 0; iter < maxIter; iter++) {
    const fk = computeForwardKinematics(q, jointsConfig);
    const posErr = new THREE.Vector3().subVectors(targetPos, fk.position);

    let oriErr = new THREE.Vector3(0, 0, 0);
    if (useOrientation) {
      const qErr = targetQuat.clone().multiply(fk.quaternion.clone().invert());
      if (qErr.w < 0) qErr.set(-qErr.x, -qErr.y, -qErr.z, -qErr.w);
      oriErr.set(qErr.x * 2, qErr.y * 2, qErr.z * 2);
    }

    const posDist = posErr.length();
    const oriDist = oriErr.length();
    if (posDist < 0.008 && (!useOrientation || oriDist < 0.05)) {
      return { success: true, angles: q };
    }

    const J = computeJacobian(q, jointsConfig);
    const e = [
      posErr.x,
      posErr.y,
      posErr.z,
      useOrientation ? oriErr.x * 0.45 : 0,
      useOrientation ? oriErr.y * 0.45 : 0,
      useOrientation ? oriErr.z * 0.45 : 0
    ];
    const rows = useOrientation ? 6 : 3;

    for (let j = 0; j < 6; j++) {
      let grad = 0;
      for (let i = 0; i < rows; i++) {
        grad += J[i][j] * e[i];
      }
      // Ограничуваме го чекорот по итерација за стабилно движење без скокови
      const rawStepDeg = THREE.MathUtils.radToDeg(grad * 0.25);
      const clampedStep = THREE.MathUtils.clamp(rawStepDeg, -4, 4);
      const { min, max } = jointsConfig[j].limits;
      q[j] = THREE.MathUtils.clamp(q[j] + clampedStep, min, max);
    }
  }

  const finalFK = computeForwardKinematics(q, jointsConfig);
  if (finalFK.position.distanceTo(targetPos) < 0.08) {
    return { success: true, angles: q };
  }

  return { success: false, reason: 'Не може да се постигне целната поза во зададените ограничувања.' };
}