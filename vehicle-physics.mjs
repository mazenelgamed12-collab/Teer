/**
 * Pure vehicle-physics helpers shared by the browser simulation and Node tests.
 * Keep this module free of DOM, Three.js, timers, and global state.
 */

export function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

/** Linearly sample a monotonically increasing [RPM, torque] curve. */
export function sampleTorqueCurve(curve, rpm) {
  if (!Array.isArray(curve) || curve.length < 2) {
    throw new TypeError('Torque curve must contain at least two points.');
  }
  if (!Number.isFinite(rpm)) {
    throw new TypeError('RPM must be finite.');
  }
  for (let i = 0; i < curve.length; i += 1) {
    const point = curve[i];
    if (!Array.isArray(point) || point.length !== 2 || !point.every(Number.isFinite)) {
      throw new TypeError(`Invalid torque-curve point at index ${i}.`);
    }
    if (i > 0 && point[0] <= curve[i - 1][0]) {
      throw new RangeError('Torque-curve RPM values must be strictly increasing.');
    }
  }

  if (rpm <= curve[0][0]) return curve[0][1];
  for (let i = 1; i < curve.length; i += 1) {
    if (rpm <= curve[i][0]) {
      const [rpm0, torque0] = curve[i - 1];
      const [rpm1, torque1] = curve[i];
      const t = (rpm - rpm0) / (rpm1 - rpm0);
      return torque0 + (torque1 - torque0) * t;
    }
  }
  return curve[curve.length - 1][1];
}

/**
 * Load-sensitive tire friction coefficient.
 * An exponent below 1 models the common empirical effect where tire mu falls
 * as vertical load rises. This is a tunable model parameter, not OEM data.
 */
export function loadSensitiveFrictionCoefficient(
  baseMu,
  normalLoadN,
  referenceLoadN,
  loadSensitivityExponent = 0.90,
) {
  if (![baseMu, normalLoadN, referenceLoadN, loadSensitivityExponent].every(Number.isFinite)) {
    throw new TypeError('Tire-load inputs must be finite.');
  }
  if (baseMu < 0 || referenceLoadN <= 0 || loadSensitivityExponent <= 0) {
    throw new RangeError('Tire-load inputs are outside their valid range.');
  }
  if (normalLoadN <= 0 || baseMu === 0) return 0;
  return baseMu * Math.pow(normalLoadN / referenceLoadN, loadSensitivityExponent - 1);
}

/**
 * Return brake torque signed against wheel rotation. At effectively zero
 * wheel and road speed, return zero instead of inventing a forward direction.
 */
export function signedBrakeTorque(
  requestedBrakeTorque,
  wheelOmega,
  rollingOmega,
  speedThreshold = 0.5,
) {
  if (![requestedBrakeTorque, wheelOmega, rollingOmega, speedThreshold].every(Number.isFinite)) {
    throw new TypeError('Brake-torque inputs must be finite.');
  }
  if (requestedBrakeTorque < 0 || speedThreshold < 0) {
    throw new RangeError('Brake torque and speed threshold cannot be negative.');
  }
  const direction = Math.abs(wheelOmega) > speedThreshold
    ? Math.sign(wheelOmega)
    : Math.abs(rollingOmega) > speedThreshold
      ? Math.sign(rollingOmega)
      : 0;
  return requestedBrakeTorque * direction;
}


/**
 * Initialize wheel speed from road speed exactly once. Once initialized, a
 * zero angular velocity is meaningful (a locked wheel) and must be preserved.
 */
export function initializeWheelAngularVelocity(currentOmega, initialized, rollingOmega) {
  if (![currentOmega, rollingOmega].every(Number.isFinite) || typeof initialized !== 'boolean') {
    throw new TypeError('Wheel initialization inputs are invalid.');
  }
  return initialized ? currentOmega : rollingOmega;
}

/**
 * Positive braking slip means the wheel's circumferential speed is slower
 * than road speed. Using magnitudes makes the definition direction-invariant,
 * so ABS can detect excessive slip while moving either forwards or backwards.
 */
export function brakeSlipRatio(wheelSurfaceSpeed, roadSpeed, speedThreshold = 3) {
  if (![wheelSurfaceSpeed, roadSpeed, speedThreshold].every(Number.isFinite)) {
    throw new TypeError('Brake-slip inputs must be finite.');
  }
  if (speedThreshold <= 0) {
    throw new RangeError('Brake-slip speed threshold must be positive.');
  }
  const roadMagnitude = Math.abs(roadSpeed);
  if (roadMagnitude < speedThreshold) return 0;
  return (roadMagnitude - Math.abs(wheelSurfaceSpeed)) / Math.max(roadMagnitude, speedThreshold);
}

/**
 * Integrate wheel angular speed while preventing a single-step sign flip
 * caused by excessive brake torque. A locked wheel stays at zero until the
 * net torque can rotate it in the direction of the road/drive torque.
 */
export function integrateWheelAngularVelocity({
  omega,
  driveTorque,
  signedBrake,
  tireReactionTorque,
  wheelInertia,
  dt,
  rollingOmega = 0,
}) {
  const values = [omega, driveTorque, signedBrake, tireReactionTorque, wheelInertia, dt, rollingOmega];
  if (!values.every(Number.isFinite)) {
    throw new TypeError('Wheel integration inputs must be finite.');
  }
  if (wheelInertia <= 0 || dt <= 0) {
    throw new RangeError('Wheel inertia and timestep must be positive.');
  }

  const netTorque = driveTorque - signedBrake - tireReactionTorque;
  let nextOmega = omega + (netTorque / wheelInertia) * dt;
  const direction = Math.abs(omega) > 1e-4
    ? Math.sign(omega)
    : Math.abs(rollingOmega) > 0.5
      ? Math.sign(rollingOmega)
      : 0;

  if (direction !== 0 && direction * nextOmega < 0) nextOmega = 0;
  return nextOmega;
}

/**
 * Magnitude of the normal collision impulse for two bodies.
 * relativeNormalVelocity is (velocityB - velocityA) dot collisionNormal;
 * negative values mean the bodies are approaching.
 */
export function collisionImpulse(relativeNormalVelocity, massA, massB, restitution = 0.12) {
  if (![relativeNormalVelocity, massA, massB, restitution].every(Number.isFinite)) {
    throw new TypeError('Collision inputs must be finite.');
  }
  if (massA <= 0 || massB <= 0 || restitution < 0 || restitution > 1) {
    throw new RangeError('Collision masses or restitution are outside their valid range.');
  }
  if (relativeNormalVelocity >= 0) return 0;
  return -(1 + restitution) * relativeNormalVelocity / (1 / massA + 1 / massB);
}


/**
 * 2D oriented-rectangle SAT contact for vehicle footprints.
 * Heading convention: forward=(sin(h), cos(h)); right=(cos(h), -sin(h)).
 * Returns a minimum-translation normal from A toward B and penetration depth.
 */
export function orientedBoxContact(a, b) {
  const values = [a.x,a.z,a.heading,a.halfLength,a.halfWidth,b.x,b.z,b.heading,b.halfLength,b.halfWidth];
  if (!values.every(Number.isFinite)) throw new TypeError('Vehicle footprint values must be finite.');
  if ([a.halfLength,a.halfWidth,b.halfLength,b.halfWidth].some(v => v <= 0)) {
    throw new RangeError('Vehicle half dimensions must be positive.');
  }
  const axes = [
    {x:Math.sin(a.heading), z:Math.cos(a.heading)},
    {x:Math.cos(a.heading), z:-Math.sin(a.heading)},
    {x:Math.sin(b.heading), z:Math.cos(b.heading)},
    {x:Math.cos(b.heading), z:-Math.sin(b.heading)},
  ];
  const dx=b.x-a.x, dz=b.z-a.z;
  let minOverlap=Infinity, best=null;
  const radius=(v, axis) =>
    Math.abs((Math.sin(v.heading)*axis.x+Math.cos(v.heading)*axis.z))*v.halfLength+
    Math.abs((Math.cos(v.heading)*axis.x-Math.sin(v.heading)*axis.z))*v.halfWidth;
  for (const axis of axes) {
    const signed=dx*axis.x+dz*axis.z;
    const overlap=radius(a,axis)+radius(b,axis)-Math.abs(signed);
    if (overlap <= 0) return null;
    if (overlap < minOverlap) {
      minOverlap=overlap;
      const sign=signed < 0 ? -1 : 1;
      best={x:axis.x*sign,z:axis.z*sign};
    }
  }
  return {normal:best, depth:minOverlap};
}

/** Effective-mass normal impulse including planar yaw at the contact point. */
export function rigidBodyContactImpulse({
  relativeNormalVelocity, massA, massB, invYawA=0, invYawB=0,
  raX=0, raZ=0, rbX=0, rbZ=0, normalX, normalZ, restitution=0.08,
}) {
  const v=[relativeNormalVelocity,massA,massB,invYawA,invYawB,raX,raZ,rbX,rbZ,normalX,normalZ,restitution];
  if (!v.every(Number.isFinite)) throw new TypeError('Rigid contact inputs must be finite.');
  if (massA<=0||massB<=0||invYawA<0||invYawB<0||restitution<0||restitution>1) throw new RangeError('Invalid rigid contact properties.');
  if (relativeNormalVelocity>=0) return 0;
  const crossA=raX*normalZ-raZ*normalX;
  const crossB=rbX*normalZ-rbZ*normalX;
  const denom=1/massA+1/massB+crossA*crossA*invYawA+crossB*crossB*invYawB;
  return -(1+restitution)*relativeNormalVelocity/denom;
}
