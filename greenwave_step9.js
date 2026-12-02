
/*
  GREENWAVE - STEP 9
  Real-time adaptive speed recommendations.

  Uses the algorithm from greenwave_algorithm.js.
  Simulation only - NOT real-world driving advice.
*/

// Import functions from Step 8
const {
  MPH_TO_MPS,
  EPS,
  buildLights,
  isSafeGreen,
  initialState,
  adaptivePlan
} = require("./greenwave_algorithm");

// Change to false for original Step 8 signals
const DEMO_CORRIDOR = true;

// Recalculate recommendations every 5 seconds
const UPDATE_SECONDS = 5;

// Optimize the next three traffic lights
const LOOK_AHEAD_LIGHTS = 3;

// Load traffic-light data
const lights = buildLights(DEMO_CORRIDOR);

// Move the car using acceleration/braking calculations
function moveVehicle(vehicle, parts, maxSeconds) {
  let remaining = maxSeconds;

  for (const part of parts) {
    if (remaining <= EPS) {
      return false;
    }

    const dt = Math.min(
      part.seconds,
      remaining
    );

    // Update position
    vehicle.positionMeters +=
      vehicle.speedMps * dt +
      0.5 * part.acceleration * dt * dt;

    // Update speed
    vehicle.speedMps = Math.max(
      0,
      vehicle.speedMps + part.acceleration * dt
    );

    // Update simulation time
    vehicle.timeSeconds += dt;

    remaining -= dt;

    // Recalculate if the planned movement is incomplete
    if (dt < part.seconds - EPS) {
      return false;
    }
  }

  return true;
}

// STEP 9: Run the real-time driving simulation
function runLiveSimulation() {
  const vehicle = {
    positionMeters: 0,
    speedMps: 25 * MPH_TO_MPS,
    timeSeconds: 0,

    nextLightIndex: 0,
    stops: 0,
    waitTotal: 0,
    waitUntil: null
  };

  console.log(
    "\n=== STEP 9: REAL-TIME REPLANNING ==="
  );

  console.log(
    "Signal setup:",
    DEMO_CORRIDOR ? "DEMO" : "ORIGINAL"
  );

  // Run until all five lights are completed
  for (
    let iteration = 0;
    iteration < 1000 &&
    vehicle.nextLightIndex < lights.length &&
    vehicle.timeSeconds < 500;
    iteration++
  ) {

    // Handle waiting at a red light
    if (vehicle.waitUntil !== null) {
      const dt = Math.min(
        UPDATE_SECONDS,
        Math.max(
          0,
          vehicle.waitUntil - vehicle.timeSeconds
        )
      );

      vehicle.timeSeconds += dt;
      vehicle.waitTotal += dt;

      // Continue when the next safe green begins
      if (
        vehicle.timeSeconds >= vehicle.waitUntil - EPS
      ) {
        vehicle.waitUntil = null;
        vehicle.nextLightIndex++;

        console.log(
          `Light ${vehicle.nextLightIndex}: released at ` +
          `${vehicle.timeSeconds.toFixed(1)}s`
        );
      }

      continue;
    }

    // Identify the next three intersections
    const upcoming = lights.slice(
      vehicle.nextLightIndex,
      vehicle.nextLightIndex + LOOK_AHEAD_LIGHTS
    );

    // Get the current vehicle position and speed
    const state = initialState(vehicle);

    // Calculate the best adaptive speed plan
    const plan = adaptivePlan(
      state,
      upcoming
    );

    if (!plan || !plan.steps.length) {
      console.log(
        "No feasible plan with current constraints. " +
        "Simulation stopped."
      );

      break;
    }

    // Use the first recommendation from the new plan
    const leg = plan.steps[0];

    console.log(
      `Time: ${vehicle.timeSeconds.toFixed(1)}s` +
      ` | Position: ${vehicle.positionMeters.toFixed(0)}m` +
      ` | Current: ${(vehicle.speedMps /
        MPH_TO_MPS).toFixed(1)} mph` +
      ` | Next light: ${leg.lightNumber}` +
      ` | Recommended: ${leg.targetMph} mph` +
      ` | Expected: ${leg.status}`
    );

    // Move for up to five seconds
    const arrived = moveVehicle(
      vehicle,
      leg.parts,
      UPDATE_SECONDS
    );

    // Recalculate if we haven't reached the light
    if (!arrived) {
      continue;
    }

    const light = lights[vehicle.nextLightIndex];

    // Correct tiny floating-point position errors
    vehicle.positionMeters = light.positionMeters;

    // Check whether the car crossed during green
    if (leg.status === "GREEN") {
      if (!isSafeGreen(light, vehicle.timeSeconds)) {
        throw new Error(
          "Crossing fell outside predicted green buffer."
        );
      }

      vehicle.nextLightIndex++;

      console.log(
        `Passed light ${vehicle.nextLightIndex} GREEN` +
        ` at ${vehicle.timeSeconds.toFixed(1)}s`
      );
    } else {
      // Stop and wait for the next safe green
      vehicle.speedMps = 0;
      vehicle.stops++;

      vehicle.waitUntil =
        leg.arrivalSeconds + leg.waitSeconds;

      console.log(
        `STOPPED at light ${leg.lightNumber}` +
        ` at ${vehicle.timeSeconds.toFixed(1)}s`
      );
    }
  }

  // Display final results
  console.log("\n=== FINAL RESULTS ===");

  console.log(
    `Lights completed: ${vehicle.nextLightIndex}/${lights.length}`
  );

  console.log(`Stops: ${vehicle.stops}`);

  console.log(
    `Total waiting: ${vehicle.waitTotal.toFixed(1)}s`
  );

  console.log(
    `Total travel time: ${vehicle.timeSeconds.toFixed(1)}s`
  );
}

// Start the simulation
runLiveSimulation();
