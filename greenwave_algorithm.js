
/*
  GREENWAVE - STEP 8
  Shared simulation and route optimizer.
  For learning and simulation only; NOT real driving advice.
*/

const MPH_TO_MPS = 0.44704;
const MIN_MPH = 25;
const MAX_MPH = 35;

const ACCEL = 2;
const BRAKE = 3;

const GREEN_START_BUFFER = 2;
const GREEN_END_BUFFER = 3;

const EPS = 1e-7;

const SPEEDS = Array.from(
  { length: MAX_MPH - MIN_MPH + 1 },
  (_, i) => MIN_MPH + i
);

// Create five simulated traffic lights
function buildLights(demo = false) {
  const positions = [260, 500, 740, 1000, 1250];
  const cycles = [70, 70, 80, 60, 75];
  const greens = [30, 30, 35, 25, 35];

  const offsets = demo
    ? [6, 35, 35, 0, 15]
    : [12, 25, 8, 20, 15];

  return positions.map((positionMeters, i) => ({
    id: i + 1,
    positionMeters,
    cycleSeconds: cycles[i],
    greenSeconds: greens[i],
    offsetSeconds: offsets[i]
  }));
}

// Find the current phase of a traffic light
function signalPhase(light, time) {
  return (
    (time + light.offsetSeconds) %
    light.cycleSeconds + light.cycleSeconds
  ) % light.cycleSeconds;
}

// Check whether arrival is inside a buffered green window
function isSafeGreen(light, time) {
  const phase = signalPhase(light, time);

  return (
    phase >= GREEN_START_BUFFER - EPS &&
    phase <= light.greenSeconds - GREEN_END_BUFFER + EPS
  );
}

// Calculate how long until the next acceptable green
function secondsUntilSafeGreen(light, time) {
  const phase = signalPhase(light, time);

  if (isSafeGreen(light, time)) {
    return 0;
  }

  if (phase < GREEN_START_BUFFER) {
    return GREEN_START_BUFFER - phase;
  }

  return (
    light.cycleSeconds - phase + GREEN_START_BUFFER
  );
}

// Combine movement segments into one profile
function buildProfile(parts, endSpeedMps) {
  return {
    parts,
    seconds: parts.reduce(
      (sum, p) => sum + p.seconds,
      0
    ),
    endSpeedMps
  };
}

// Calculate travel with acceleration or deceleration
function driveProfile(distance, v0, target) {
  const parts = [];

  const add = (acceleration, seconds) => {
    if (seconds > EPS) {
      parts.push({ acceleration, seconds });
    }
  };

  // Accelerating toward target speed
  if (v0 < target - EPS) {
    const accelDistance =
      (target ** 2 - v0 ** 2) / (2 * ACCEL);

    if (distance <= accelDistance) {
      const vf = Math.sqrt(
        v0 ** 2 + 2 * ACCEL * distance
      );

      add(ACCEL, (vf - v0) / ACCEL);
      return buildProfile(parts, vf);
    }

    add(ACCEL, (target - v0) / ACCEL);
    add(0, (distance - accelDistance) / target);
  }

  // Decelerating toward target speed
  else if (v0 > target + EPS) {
    const brakeDistance =
      (v0 ** 2 - target ** 2) / (2 * BRAKE);

    if (distance <= brakeDistance) {
      const vf = Math.sqrt(
        Math.max(
          0,
          v0 ** 2 - 2 * BRAKE * distance
        )
      );

      add(-BRAKE, (v0 - vf) / BRAKE);
      return buildProfile(parts, vf);
    }

    add(-BRAKE, (v0 - target) / BRAKE);
    add(0, (distance - brakeDistance) / target);
  }

  // Maintain target speed
  else {
    add(0, distance / target);
  }

  return buildProfile(parts, target);
}

// Calculate movement required to stop
function stopProfile(distance, v0, target) {
  const minStopDistance =
    v0 ** 2 / (2 * BRAKE);

  if (distance < minStopDistance - EPS) {
    return null;
  }

  const parts = [];

  const add = (acceleration, seconds) => {
    if (seconds > EPS) {
      parts.push({ acceleration, seconds });
    }
  };

  if (v0 > target) {
    const extra = distance - minStopDistance;

    add(-BRAKE, (v0 - target) / BRAKE);
    add(0, extra / target);
    add(-BRAKE, target / BRAKE);
  } else {
    const accelDistance =
      (target ** 2 - v0 ** 2) / (2 * ACCEL);

    const finalBrakeDistance =
      target ** 2 / (2 * BRAKE);

    if (distance >= accelDistance + finalBrakeDistance) {
      add(ACCEL, (target - v0) / ACCEL);

      add(
        0,
        (distance - accelDistance - finalBrakeDistance) /
          target
      );

      add(-BRAKE, target / BRAKE);
    } else {
      const peak = Math.sqrt(
        (2 * distance + v0 ** 2 / ACCEL) /
        (1 / ACCEL + 1 / BRAKE)
      );

      add(ACCEL, (peak - v0) / ACCEL);
      add(-BRAKE, peak / BRAKE);
    }
  }

  return buildProfile(parts, 0);
}

// Create the initial vehicle state
function initialState(vehicle) {
  return {
    positionMeters: vehicle.positionMeters,
    timeSeconds: vehicle.timeSeconds,

    speedMps:
      vehicle.speedMps ??
      vehicle.speedMph * MPH_TO_MPS,

    lastTargetMph:
      vehicle.speedMps !== undefined
        ? vehicle.speedMps / MPH_TO_MPS
        : vehicle.speedMph,

    stops: 0,
    waitTotal: 0,
    changes: 0,
    steps: []
  };
}

// Simulate approaching one traffic light
function planLeg(state, light, targetMph) {
  const distance =
    light.positionMeters - state.positionMeters;

  if (distance <= EPS) {
    return null;
  }

  const target = targetMph * MPH_TO_MPS;

  const drive = driveProfile(
    distance,
    state.speedMps,
    target
  );

  const green = isSafeGreen(
    light,
    state.timeSeconds + drive.seconds
  );

  const motion = green
    ? drive
    : stopProfile(distance, state.speedMps, target);

  if (!motion) {
    return null;
  }

  const arrival =
    state.timeSeconds + motion.seconds;

  const wait = green
    ? 0
    : secondsUntilSafeGreen(light, arrival);

  const leg = {
    lightNumber: light.id,
    targetMph,
    status: green ? "GREEN" : "STOP",
    arrivalSeconds: arrival,
    waitSeconds: wait,
    parts: motion.parts
  };

  return {
    leg,

    state: {
      positionMeters: light.positionMeters,
      timeSeconds: arrival + wait,

      speedMps: green
        ? motion.endSpeedMps
        : 0,

      lastTargetMph: targetMph,

      stops: state.stops + (green ? 0 : 1),
      waitTotal: state.waitTotal + wait,

      changes:
        state.changes +
        Math.abs(targetMph - state.lastTargetMph),

      steps: [...state.steps, leg]
    }
  };
}

// Score a driving strategy
function score(state, startTime) {
  return (
    state.timeSeconds - startTime +
    3 * state.stops +
    0.08 * state.changes
  );
}

// Simulate maintaining one speed across the route
function fixedSpeedPlan(vehicle, lights, mph) {
  let state = initialState(vehicle);

  for (const light of lights) {
    const result = planLeg(state, light, mph);

    if (!result) {
      return null;
    }

    state = result.state;
  }

  return state;
}

// Find the best combination of target speeds
function adaptivePlan(vehicle, lights, seed = null) {
  const start = initialState(vehicle);

  let best = seed;

  function search(state, index) {
    if (index === lights.length) {
      if (
        !best ||
        score(state, start.timeSeconds) <
          score(best, start.timeSeconds) - EPS
      ) {
        best = state;
      }

      return;
    }

    // Skip routes that cannot beat the current best
    if (
      best &&
      score(state, start.timeSeconds) >=
        score(best, start.timeSeconds) - EPS
    ) {
      return;
    }

    // Test every candidate speed
    for (const mph of SPEEDS) {
      const result = planLeg(
        state,
        lights[index],
        mph
      );

      if (result) {
        search(result.state, index + 1);
      }
    }
  }

  search(start, 0);

  return best;
}

// Display route results
function printPlan(label, plan, startTime) {
  console.log(`\n=== ${label} ===`);

  if (!plan) {
    return console.log("No feasible plan.");
  }

  for (const leg of plan.steps) {
    console.log(
      `Light ${leg.lightNumber}: ${leg.targetMph} mph` +
      ` | ${leg.status}` +
      ` | Arrival: ${leg.arrivalSeconds.toFixed(1)}s` +
      ` | Wait: ${leg.waitSeconds.toFixed(1)}s`
    );
  }

  console.log(`Stops: ${plan.stops}`);

  console.log(
    `Total red-light wait: ${plan.waitTotal.toFixed(1)}s`
  );

  console.log(
    `Remaining trip time: ${
      (plan.timeSeconds - startTime).toFixed(1)
    }s`
  );

  console.log(
    `Weighted score: ${score(plan, startTime).toFixed(1)}`
  );
}

// Make the algorithm available to Step 9
module.exports = {
  MPH_TO_MPS,
  EPS,
  buildLights,
  isSafeGreen,
  secondsUntilSafeGreen,
  initialState,
  planLeg,
  adaptivePlan,
  fixedSpeedPlan,
  printPlan,
  score
};

// Execute Step 8 only when this file runs directly
if (require.main === module) {
  const car = {
    positionMeters: 0,
    speedMph: 25,
    timeSeconds: 0
  };

  const lights = buildLights(false);

  const baseline = fixedSpeedPlan(
    car,
    lights,
    car.speedMph
  );

  const candidates = SPEEDS
    .map(mph => fixedSpeedPlan(car, lights, mph))
    .filter(Boolean);

  candidates.sort(
    (a, b) =>
      score(a, car.timeSeconds) -
      score(b, car.timeSeconds)
  );

  const bestFixed = candidates[0];

  const bestAdaptive = adaptivePlan(
    car,
    lights,
    bestFixed
  );

  printPlan(
    "CURRENT SPEED",
    baseline,
    car.timeSeconds
  );

  printPlan(
    "BEST FIXED SPEED",
    bestFixed,
    car.timeSeconds
  );

  printPlan(
    "STEP 8: BUFFERED ADAPTIVE PLAN",
    bestAdaptive,
    car.timeSeconds
  );
}
