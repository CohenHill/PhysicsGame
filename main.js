// Basic 2D physics launcher game using Matter.js
const { Engine, Render, Runner, Bodies, Body, Composite, Composites, Events, World, Vector } = Matter;

const WIDTH = window.innerWidth - 340;
const HEIGHT = window.innerHeight;

const engine = Engine.create();
const world = engine.world;

const ORIGIN = { x: 140, y: 0 };
const GOAL_SIZE = { w: 120, h: 80 };
const GOAL_BOUNDS = { minX: 320, maxX: 640, minY: 180, maxY: 380 };

const canvas = document.getElementById('world');
canvas.width = WIDTH; canvas.height = HEIGHT;

const render = Render.create({
  canvas, engine, options:{ width: WIDTH, height: HEIGHT, wireframes:false, background: 'transparent' }
});
Render.run(render);
const runner = Runner.create(); Runner.run(runner, engine);

// Ground and walls
World.add(world, [
  Bodies.rectangle(WIDTH/2, HEIGHT + 50, WIDTH, 100, { isStatic:true }),
  Bodies.rectangle(-50, HEIGHT/2, 100, HEIGHT, { isStatic:true }),
  Bodies.rectangle(WIDTH+50, HEIGHT/2, 100, HEIGHT, { isStatic:true })
]);

// Goal (a sensor) - MOVEABLE
let goalPos = { x: 609, y: 232 };
const goal = Bodies.rectangle(goalPos.x, goalPos.y, GOAL_SIZE.w, GOAL_SIZE.h, { isStatic:true, isSensor:true, render:{ fillStyle: 'rgba(255,200,0,0.12)', strokeStyle:'#fb0', lineWidth:3 } });
World.add(world, goal);

// Check if a given goal position is reachable by sampling angle/rpm combos
function isReachable(testX, testY, maxChecks = 2000) {
  const savedGoal = { x: goalPos.x, y: goalPos.y };
  goalPos = { x: testX, y: testY };
  // Determine spin to use during tests (if rollers purchased use current roller value)
  const spinRPM = state.purchased.rollers ? +topRoller.value : 0;

  // Angle bounds from UI (fallback to sensible defaults)
  const angleMin = parseFloat(hoodEl.min || -20);
  const angleMax = parseFloat(hoodEl.max || 60);
  const rpmMin = 1000;
  const rpmMax = Math.max(6000, state.speed * 1.5);

  let checks = 0;
  // Coarse search first: step angles then rpm
  for (let angle = Math.max(-30, angleMin); angle <= angleMax; angle += 1) {
    for (let rpm = rpmMin; rpm <= rpmMax; rpm += 250) {
      checks++;
      const res = simulateTrajectory(rpm * getFlywheelMultiplier(), angle, spinRPM);
      if (res.inGoal) {
        goalPos = savedGoal;
        return true;
      }
      if (checks >= maxChecks) {
        goalPos = savedGoal;
        return false;
      }
    }
  }

  // No hit found in coarse search
  goalPos = savedGoal;
  return false;
}

// Move goal to random location (keep it reachable from launcher). If sampling fails, fallback to a safe position.
function moveGoal() {
  const MAX_ATTEMPTS = 20;
  let placed = false;
  const spinRPM = state.purchased.rollers ? +topRoller.value : 0;
  const angleMin = parseFloat(hoodEl.min || -20);
  const angleMax = parseFloat(hoodEl.max || 60);
  const rpmMin = 1500;
  const rpmMax = Math.max(6000, state.speed * 1.5);

  // Try sampling angle/rpm combinations and use the simulated impact point when it lands in-goal
  for (let attempt = 0; attempt < MAX_ATTEMPTS && !placed; attempt++) {
    const testAngle = angleMin + Math.random() * (angleMax - angleMin);
    const testRPM = rpmMin + Math.floor(Math.random() * 20) * ((rpmMax - rpmMin) / 20);
    const res = simulateTrajectory(testRPM * getFlywheelMultiplier(), testAngle, spinRPM);
    if (res.inGoal) {
      // clamp within bounds and ensure visible change
      const nx = Math.min(GOAL_BOUNDS.maxX, Math.max(GOAL_BOUNDS.minX, res.x));
      const ny = Math.min(GOAL_BOUNDS.maxY, Math.max(GOAL_BOUNDS.minY, res.y));
      const dx = nx - goalPos.x, dy = ny - goalPos.y;
      if (Math.sqrt(dx*dx + dy*dy) < 10) continue; // too small, try again
      goalPos.x = nx; goalPos.y = ny; Body.setPosition(goal, goalPos);
      placed = true; break;
    }
  }

  if (!placed) {
    // fallback: random jitter inside bounds to ensure the goal moves
    let nx = GOAL_BOUNDS.minX + Math.random() * (GOAL_BOUNDS.maxX - GOAL_BOUNDS.minX);
    let ny = GOAL_BOUNDS.minY + Math.random() * (GOAL_BOUNDS.maxY - GOAL_BOUNDS.minY);
    const ddx = nx - goalPos.x, ddy = ny - goalPos.y;
    if (Math.sqrt(ddx*ddx + ddy*ddy) < 20) {
      nx = Math.min(GOAL_BOUNDS.maxX, Math.max(GOAL_BOUNDS.minX, goalPos.x + (Math.random() > 0.5 ? 30 : -30)));
      ny = Math.min(GOAL_BOUNDS.maxY, Math.max(GOAL_BOUNDS.minY, goalPos.y + (Math.random() > 0.5 ? 20 : -20)));
    }
    goalPos.x = nx; goalPos.y = ny; Body.setPosition(goal, goalPos);
  }
}

let ball = null;
function spawnBall(){
  if (ball) World.remove(world, ball);
  // spawn at launcher origin
  const ORIG = { x: ORIGIN.x, y: HEIGHT - 120 };
  ball = Bodies.circle(ORIG.x, ORIG.y, 12, { restitution:0.6, friction:0.02, density:0.002, render:{ fillStyle:'#ffffff' } });
  World.add(world, ball);
  startTime = performance.now();
}

// Simulation projectile (used when using RK4 integrator)
let simProjectile = null;

// Use the frc-fire-control style physics constants and unit conversions.
// 100 px == 1.0 m (scale). Tune values if needed for gameplay feel.
const scale = 100; // pixels per meter
const phys = {
  ballMassKg: 0.215, // typical FRC ball
  ballDiameterM: 0.1501,
  dragCoeff: 0.47,
  magnusCoeff: 0.2,
  airDensity: 1.225,
  wheelDiameterM: 0.1016,
  slipFactor: 0.6,
  exitHeightM: 0.43,
  magnusSign: 1.0, // +1 for topspin (lift), -1 for backspin
  gravity: 9.81
};

const area = Math.PI * Math.pow(phys.ballDiameterM / 2.0, 2);
const kDrag = (phys.airDensity * phys.dragCoeff * area) / (2.0 * phys.ballMassKg);
const kMagnus = (phys.airDensity * phys.magnusCoeff * area) / (2.0 * phys.ballMassKg);

// Prestige and upgrade system
const state = {
  hoodAngle: 44, speed: 6000, money: 500, lastScore: 0, shotCount: 0,
  prestige: 0, totalEarned: 0,
  // All upgrades
  purchased: {},
  // Volley state
  volleyQueue: [], volleyFiring: false
};

const upgrades = {
  // LAUNCHER CATEGORY
  launcher: [
    { id: 'hood', name: 'Extended Hood Range', cost: 150, desc: 'Expands hood angle range to (-180 to 180)°', effect: () => { document.getElementById('hood').min = '-180'; document.getElementById('hood').max = '180'; } },
    { id: 'rollers', name: 'Top/Bottom Rollers', cost: 250, desc: 'Control ball spin', effect: () => { document.getElementById('rollerControls').style.display = 'block'; } },
    { id: 'volley', name: 'Multi-Ball Volley', cost: 700, desc: 'Fire multiple balls in sequence', effect: () => { document.getElementById('volleyControls').style.display = 'block'; } },
    { id: 'launchPrecision', name: 'Launch Precision', cost: 350, desc: '+5% aim accuracy', effect: () => {} },
    { id: 'launcherStability', name: 'Launcher Stability', cost: 400, desc: '+8% consistency', effect: () => {} },
    { id: 'advancedAim', name: 'Advanced Aiming', cost: 600, desc: '+15% auto-aim accuracy', effect: () => {} },
  ],
  // MATERIALS CATEGORY
  materials: [
    { id: 'material', name: 'Better Flywheel', cost: 300, desc: '+12% exit velocity', mult: 1.12 },
    { id: 'moi', name: 'Higher MOI', cost: 400, desc: '+8% effective speed', mult: 1.08 },
    { id: 'titanium', name: 'Titanium Wheel', cost: 800, desc: '+15% durability & speed', mult: 1.15 },
    { id: 'carbonComposite', name: 'Carbon Composite', cost: 1200, desc: '+18% speed, -5% cost', mult: 1.18 },
    { id: 'superalloy', name: 'Superalloy', cost: 2000, desc: '+25% speed peak', mult: 1.25 },
  ],
  // EFFICIENCY CATEGORY
  efficiency: [
    { id: 'autoHood', name: 'Auto-Hood Aiming', cost: 500, desc: 'Auto aim angle to goal', effect: () => { document.getElementById('autoControls').style.display = 'block'; } },
    { id: 'autoRPM', name: 'Auto-RPM Tuning', cost: 600, desc: 'Auto tune speed for goal', effect: () => { document.getElementById('autoControls').style.display = 'block'; } },
    { id: 'predictedArc', name: 'Predicted Arc', cost: 800, desc: 'Show ball trajectory preview', effect: () => {} },
    { id: 'fasterReload', name: 'Faster Reload', cost: 400, desc: '+20% reload speed', mult: 1.20 },
    { id: 'hydrauLoader', name: 'Hydraulic Loader', cost: 1000, desc: '+40% reload speed', mult: 1.40 },
    { id: 'quantumLoader', name: 'Quantum Loader', cost: 3000, desc: '+80% reload speed', mult: 1.80 },
  ],
  // MULTIPLIERS CATEGORY
  multipliers: [
    { id: 'moneyMult1', name: 'Money x1.5', cost: 1500, desc: '+50% money per shot', mult: 1.5, moneyMult: true },
    { id: 'moneyMult2', name: 'Money x2.0', cost: 3000, desc: '+100% money per shot', mult: 2.0, moneyMult: true },
    { id: 'moneyMult3', name: 'Money x3.0', cost: 6000, desc: '+200% money per shot', mult: 3.0, moneyMult: true },
    { id: 'shotBonus1', name: 'Shot Bonus x1.2', cost: 800, desc: '+20% points per shot', mult: 1.2, shotMult: true },
    { id: 'shotBonus2', name: 'Shot Bonus x1.5', cost: 2000, desc: '+50% points per shot', mult: 1.5, shotMult: true },
    { id: 'speedBonus', name: 'Speed Rewards', cost: 1200, desc: 'Faster shots = more points', speedMult: true },
  ],
  // PASSIVE CATEGORY
  passive: [
    { id: 'idleIncome1', name: 'Idle Income I', cost: 2000, desc: '+$1/sec while idle' },
    { id: 'idleIncome2', name: 'Idle Income II', cost: 5000, desc: '+$2/sec while idle' },
    { id: 'idleIncome3', name: 'Idle Income III', cost: 10000, desc: '+$5/sec while idle' },
    { id: 'lucky', name: 'Lucky Shot', cost: 3000, desc: '+10% chance for 2x money' },
    { id: 'goldenBall', name: 'Golden Ball', cost: 8000, desc: 'Goals worth +50%' },
  ],
  // PRESTIGE CATEGORY
  prestige: [
    { id: 'prestigeI', name: 'Prestige Multiplier I', cost: 100, prestige: true, desc: '+1% per prestige level' },
    { id: 'prestigeII', name: 'Prestige Multiplier II', cost: 500, prestige: true, desc: '+2% per prestige level' },
    { id: 'prestigeIII', name: 'Prestige Multiplier III', cost: 2000, prestige: true, desc: '+5% per prestige level' },
    { id: 'prestigePackage', name: 'Prestige Package', cost: 5000, prestige: true, desc: '+10% per prestige & fast resets' },
  ]
};

// Flatten upgrades for easier lookup
const allUpgrades = {};
Object.values(upgrades).forEach(cat => cat.forEach(u => { allUpgrades[u.id] = u; }));

// Calculate multipliers from upgrades
function getFlywheelMultiplier() {
  let mult = 1.0;
  Object.keys(state.purchased).forEach(id => {
    const u = allUpgrades[id];
    if (u && u.mult && !u.moneyMult && !u.shotMult) mult *= u.mult;
  });
  return mult;
}

function getIncomeMultiplier() {
  let mult = 1.0 + (state.prestige * 0.02); // 2% per prestige by default
  Object.keys(state.purchased).forEach(id => {
    const u = allUpgrades[id];
    if (u && u.moneyMult) mult *= u.mult;
  });
  return mult;
}

function getShotMultiplier() {
  let mult = 1.0;
  Object.keys(state.purchased).forEach(id => {
    const u = allUpgrades[id];
    if (u && u.shotMult) mult *= u.mult;
  });
  return mult;
}

function getSpeedMultiplier(flightTimeSec) {
  let mult = 1.0;
  if (state.purchased.speedBonus) {
    // Reward faster shots: max bonus at 0.5s, no bonus at 5s
    const speedFactor = Math.max(0, 1 - flightTimeSec / 5);
    mult = 1.0 + (speedFactor * 0.5); // up to +50% for very fast shots
  }
  return mult;
}

// UI bindings
const moneyEl = document.getElementById('money');
const lastScoreEl = document.getElementById('lastScore');
const shotCountEl = document.getElementById('shotCount');
const timeEl = document.getElementById('time');
const prestigeEl = document.getElementById('prestigeCount');
const multIncomeEl = document.getElementById('multIncome');
const multShotsEl = document.getElementById('multShots');
const hoodEl = document.getElementById('hood');
const hoodVal = document.getElementById('hoodVal');
const speedEl = document.getElementById('speed');
const speedVal = document.getElementById('speedVal');
const launchBtn = document.getElementById('launchBtn');
const resetBtn = document.getElementById('resetBtn');
const rebirthBtn = document.getElementById('rebirthBtn');
const rollerControls = document.getElementById('rollerControls');
const topRoller = document.getElementById('topRoller');
const botRoller = document.getElementById('botRoller');
const topVal = document.getElementById('topVal');
const botVal = document.getElementById('botVal');
const volleyControls = document.getElementById('volleyControls');
const volleySize = document.getElementById('volleySize');
const volleySizeVal = document.getElementById('volleySizeVal');
const volleyRate = document.getElementById('volleyRate');
const volleyRateVal = document.getElementById('volleyRateVal');
const fireVolley = document.getElementById('fireVolley');
const autoControls = document.getElementById('autoControls');
const autoAimToggle = document.getElementById('autoAimToggle');
const autoRPMToggle = document.getElementById('autoRPMToggle');

// Tab system
const tabBtns = document.querySelectorAll('.tab-btn');
tabBtns.forEach(btn => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.tab-btn').forEach(b => b.classList.remove('active'));
    document.querySelectorAll('.tab-content').forEach(t => t.classList.remove('active'));
    btn.classList.add('active');
    const tabId = btn.dataset.tab;
    document.getElementById(tabId).classList.add('active');
  });
});

moneyEl.textContent = state.money;
lastScoreEl.textContent = state.lastScore;
shotCountEl.textContent = state.shotCount;
prestigeEl.textContent = state.prestige;
hoodVal.textContent = state.hoodAngle;
speedVal.textContent = state.speed;

hoodEl.addEventListener('input', ()=>{ state.hoodAngle = +hoodEl.value; hoodVal.textContent = hoodEl.value; });
speedEl.addEventListener('input', ()=>{ state.speed = +speedEl.value; speedVal.textContent = speedEl.value; });

// Enable hood control by default - player needs to adjust it
  hoodEl.min = "-5";
  hoodEl.max = "45";
hoodEl.value = state.hoodAngle;
hoodEl.disabled = false;
speedEl.value = state.speed;

topRoller.addEventListener('input', ()=> topVal.textContent = topRoller.value);
botRoller.addEventListener('input', ()=> botVal.textContent = botRoller.value);
volleySize.addEventListener('input', ()=> volleySizeVal.textContent = volleySize.value);
volleyRate.addEventListener('input', ()=> volleyRateVal.textContent = volleyRate.value);

topVal.textContent = topRoller.value;
botVal.textContent = botRoller.value;
volleySizeVal.textContent = volleySize.value;
volleyRateVal.textContent = volleyRate.value;

// Prestige button
rebirthBtn.addEventListener('click', () => {
  const prestigeGain = Math.floor(Math.sqrt(state.totalEarned / 1000));
  if (prestigeGain > 0) {
    state.prestige += prestigeGain;
    state.money = 500;
    state.totalEarned = 0;
    state.shotCount = 0;
    state.purchased = {};
    updateUpgradesUI();
    updateUI();
  }
});

fireVolley.onclick = ()=> startVolley();

function updateUI() {
  moneyEl.textContent = Math.max(0, Math.floor(state.money));
  lastScoreEl.textContent = Math.round(state.lastScore);
  shotCountEl.textContent = state.shotCount;
  prestigeEl.textContent = state.prestige;
  multIncomeEl.textContent = getIncomeMultiplier().toFixed(1);
  multShotsEl.textContent = getShotMultiplier().toFixed(1);
  // Also update hood value display
  hoodVal.textContent = state.hoodAngle;
}

function updateUpgradesUI() {
  Object.entries(upgrades).forEach(([category, items]) => {
    const tabEl = document.getElementById(category);
    if (!tabEl) return;
    tabEl.innerHTML = '';
    items.forEach(u => {
      const btn = document.createElement('button');
      btn.className = 'upgrade-btn';
      btn.textContent = `${u.name} - $${u.cost}`;
      if (state.purchased[u.id]) {
        btn.disabled = true;
        btn.textContent += ' ✓';
      }
      btn.addEventListener('click', () => {
        if (state.money >= u.cost && !state.purchased[u.id]) {
          state.money -= u.cost;
          state.purchased[u.id] = true;
          updateUpgradesUI();
          updateUI();
          if (u.effect) u.effect();
        }
      });
      tabEl.appendChild(btn);
    });
  });
}

let startTime = 0;

// Trajectory simulator mirrors the live RK4 projectile so preview and aiming stay consistent.
function simulateTrajectory(rpm, angleDeg, spinRPM = 0) {
  const angleRad = angleDeg * Math.PI / 180;
  const exitVelMps = phys.slipFactor * rpm * Math.PI * phys.wheelDiameterM / 60.0;
  const testSim = {
    pos: { x: ORIGIN.x, y: HEIGHT - 120 },
    vel: {
      x: Math.cos(angleRad) * exitVelMps * scale,
      y: -Math.sin(angleRad) * exitVelMps * scale
    },
    spinRPM
  };
  
  for (let step = 0; step < 500; step++) {
    rk4Step(testSim, 1 / 60);
    
    if (testSim.pos.x >= goalPos.x - GOAL_SIZE.w / 2 && testSim.pos.x <= goalPos.x + GOAL_SIZE.w / 2 &&
        testSim.pos.y >= goalPos.y - GOAL_SIZE.h / 2 && testSim.pos.y <= goalPos.y + GOAL_SIZE.h / 2) {
      return { x: testSim.pos.x, y: testSim.pos.y, hit: true, inGoal: true };
    }
    
    if (testSim.pos.y > HEIGHT - 60) return { x: testSim.pos.x, y: testSim.pos.y, hit: true, inGoal: false };
  }
  return { x: testSim.pos.x, y: testSim.pos.y, hit: false, inGoal: false };
}

// Find best angle to reach goal
function findBestAngleForGoal(rpm, spinRPM = 0) {
  let bestAngle = parseFloat(hoodEl.value) || 25;
  let bestDist = Infinity;
  const angleMin = parseFloat(hoodEl.min || -180);
  const angleMax = parseFloat(hoodEl.max || 180);
  const step = Math.max(1, Math.floor((angleMax - angleMin) / 80));

  // First pass: look for any angle that hits (coarse sampling)
  for (let angle = angleMin; angle <= angleMax; angle += step) {
    const result = simulateTrajectory(rpm, angle, spinRPM);
    if (result.inGoal) {
      return angle; // Found a hit, return immediately
    }
  }

  // Second pass: finer search around best candidates
  for (let angle = angleMin; angle <= angleMax; angle += 1) {
    const result = simulateTrajectory(rpm, angle, spinRPM);
    const dx = result.x - goalPos.x, dy = result.y - goalPos.y;
    const dist = Math.sqrt(dx*dx + dy*dy);
    if (dist < bestDist) {
      bestDist = dist;
      bestAngle = angle;
    }
  }
  return bestAngle;
}

// Find best RPM to reach goal
function findBestRPMForGoal(angleDeg, spinRPM = 0) {
  let bestRPM = 3000, bestDist = Infinity;
  
  // First pass: look for any RPM that hits
  for (let rpm = 1500; rpm <= 5500; rpm += 100) {
    const result = simulateTrajectory(rpm, angleDeg, spinRPM);
    if (result.inGoal) {
      return rpm; // Found a hit, return immediately
    }
  }
  
  // Second pass: if no hit found, return closest
  for (let rpm = 1500; rpm <= 5500; rpm += 100) {
    const result = simulateTrajectory(rpm, angleDeg, spinRPM);
    const dx = result.x - goalPos.x, dy = result.y - goalPos.y;
    const dist = Math.sqrt(dx*dx + dy*dy);
    if (dist < bestDist) {
      bestDist = dist;
      bestRPM = rpm;
    }
  }
  return bestRPM;
}

function launch(){
  // prepare a RK4-simulated projectile and remove physics body
  const ORIG = { x: ORIGIN.x, y: HEIGHT - 120 };
  if (ball) { World.remove(world, ball); ball = null; }
  
  // Get RPM first (might be needed for angle calculation)
  let rpm = state.speed;
  rpm *= getFlywheelMultiplier();
  
  // Get hood angle
  let angle = state.hoodAngle;

  // Spin in RPM: only top roller imparts spin (per request)
  let spinRPM = 0;
  if (state.purchased.rollers) spinRPM = +topRoller.value;
  
  // If both auto features enabled, search for best combination
  if (state.purchased.autoHood && autoAimToggle.checked && state.purchased.autoRPM && autoRPMToggle.checked) {
    // Search for best angle + RPM combination
    let bestScore = Infinity;
    let bestAngle = 25, bestRPM = 3000;
    let found = false;
    
    const angleMin = parseFloat(hoodEl.min || -180);
    const angleMax = parseFloat(hoodEl.max || 180);
    const angleStep = Math.max(1, Math.floor((angleMax - angleMin) / 40));
    const rpmMaxTest = Math.max(5500, state.speed * 1.5);
    for (let testAngle = angleMin; testAngle <= angleMax && !found; testAngle += angleStep) {
      for (let testRPM = 1500; testRPM <= rpmMaxTest; testRPM += 200) {
        const result = simulateTrajectory(testRPM, testAngle, spinRPM);
        if (result.inGoal) {
          bestAngle = testAngle;
          bestRPM = testRPM;
          found = true;
          break; // Found a hit, exit both loops
        }
        const dx = result.x - goalPos.x, dy = result.y - goalPos.y;
        const dist = Math.sqrt(dx*dx + dy*dy);
        if (dist < bestScore) {
          bestScore = dist;
          bestAngle = testAngle;
          bestRPM = testRPM;
        }
      }
    }
    angle = bestAngle;
    rpm = bestRPM;
  } else if (state.purchased.autoHood && autoAimToggle.checked) {
    angle = findBestAngleForGoal(rpm, spinRPM);
  } else if (state.purchased.autoRPM && autoRPMToggle.checked) {
    rpm = findBestRPMForGoal(angle, spinRPM);
  }
  
  const angleRad = angle * Math.PI/180;
  const exitVelMps = phys.slipFactor * rpm * Math.PI * phys.wheelDiameterM / 60.0; // m/s
  // convert to pixels/sec
  const initV = { x: Math.cos(angleRad) * exitVelMps * scale, y: -Math.sin(angleRad) * exitVelMps * scale };

  simProjectile = {
    pos: { x: ORIG.x, y: ORIG.y },
    vel: { x: initV.x, y: initV.y },
    spinRPM: spinRPM, // RPM (positive -> topspin)
    born: performance.now()
  };
  startTime = performance.now();
}

launchBtn.onclick = ()=> launch();
resetBtn.onclick = ()=> spawnBall();

function startVolley() {
  if (!state.purchased.volley) return;
  const size = parseInt(volleySize.value);
  const rate = parseInt(volleyRate.value);
  state.volleyQueue = [];
  // Allow very fast volleying: down to 30ms per ball
  const minRate = Math.max(30, rate);
  for (let i = 0; i < size; i++) {
    state.volleyQueue.push(i * minRate);
  }
  state.volleyFiring = true;
  fireNextInVolley();
}

function fireNextInVolley() {
  if (state.volleyQueue.length === 0) {
    state.volleyFiring = false;
    return;
  }
  const delay = state.volleyQueue.shift();
  setTimeout(() => {
    launch();
    fireNextInVolley();
  }, delay);
}

// scoring when ball enters goal sensor
Events.on(engine, 'collisionStart', e=>{
  e.pairs.forEach(p=>{
    if ((p.bodyA === ball && p.bodyB === goal) || (p.bodyB === ball && p.bodyA === goal)){
      const now = performance.now();
      const timeSec = Math.max(0.1, (now - startTime)/1000);
      const dx = ball.position.x - goal.position.x;
      const dy = ball.position.y - goal.position.y;
      const dist = Math.sqrt(dx*dx + dy*dy);
      const maxDist = 100; // for normalization
      const accuracyFactor = Math.max(0, 1 - (dist / maxDist));
      const speedFactor = Math.max(0, 1 - Math.min(5, timeSec)/5);
      let points = Math.round(100 * (0.5*accuracyFactor + 0.5*speedFactor) );
      // Apply shot multiplier
      points *= getShotMultiplier();
      // Apply speed bonus for fast shots
      points *= getSpeedMultiplier(timeSec);
      state.money += points * getIncomeMultiplier();
      state.totalEarned += points * getIncomeMultiplier();
      state.lastScore = Math.round(points * getIncomeMultiplier());
      state.shotCount++;
      moveGoal(); // Move goal after successful shot
      updateUI();
      // remove ball after scoring
      setTimeout(()=>{ if(ball) World.remove(world, ball); ball = null; }, 300);
    }
  })
});

// Draw overlay (launcher, aim, goal indicator)
Events.on(render, 'afterRender', ()=>{
  const ctx = render.context;
  ctx.save();
  // launcher origin
  const ORIG = { x: ORIGIN.x, y: HEIGHT - 120 };
  // draw base
  ctx.fillStyle = '#113'; ctx.strokeStyle = '#0ff'; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.rect(ORIG.x - 28, ORIG.y + 12, 56, 14); ctx.fill(); ctx.stroke();
  // origin circle
  ctx.beginPath(); ctx.fillStyle = '#fff'; ctx.arc(ORIG.x, ORIG.y, 6, 0, Math.PI*2); ctx.fill(); ctx.strokeStyle='rgba(0,0,0,0.2)'; ctx.stroke();
  // aim line
  let displayAngle = state.hoodAngle;
  if (state.purchased.autoHood && autoAimToggle && autoAimToggle.checked) {
    // Show computed angle for auto-aim
    let rpm = state.speed * getFlywheelMultiplier();
    const displaySpinRPM = state.purchased.rollers ? +topRoller.value : 0;
    if (state.purchased.autoRPM && autoRPMToggle && autoRPMToggle.checked) {
      // Quick search for angle
      displayAngle = findBestAngleForGoal(rpm, displaySpinRPM);
    } else {
      displayAngle = findBestAngleForGoal(rpm, displaySpinRPM);
    }
  }
  const angleRad = (displayAngle) * Math.PI/180;
  let displayRPM = state.speed * getFlywheelMultiplier();
  const len = 140 + (displayRPM / 20);
  const endX = ORIG.x + Math.cos(angleRad) * len;
  const endY = ORIG.y - Math.sin(angleRad) * len;
  ctx.strokeStyle = 'rgba(255,255,255,0.95)'; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(ORIG.x, ORIG.y); ctx.lineTo(endX, endY); ctx.stroke();
  // arrow head
  ctx.fillStyle = 'rgba(255,255,255,0.95)';
  ctx.beginPath(); ctx.moveTo(endX, endY);
  ctx.lineTo(endX - 8 * Math.cos(angleRad - 0.5), endY + 8 * Math.sin(angleRad - 0.5));
  ctx.lineTo(endX - 8 * Math.cos(angleRad + 0.5), endY + 8 * Math.sin(angleRad + 0.5));
  ctx.closePath(); ctx.fill();
  // soft arc showing hood direction range marker
  ctx.beginPath(); ctx.fillStyle = 'rgba(255,255,255,0.06)'; ctx.moveTo(ORIG.x, ORIG.y);
  ctx.arc(ORIG.x, ORIG.y, 140, -angleRad - 0.15, -angleRad + 0.15, true);
  ctx.closePath(); ctx.fill();

  // auto-aim and auto-rpm status indicator
  let autoStatus = '';
  if (state.purchased.autoHood && autoAimToggle && autoAimToggle.checked) autoStatus += 'AIM ';
  if (state.purchased.autoRPM && autoRPMToggle && autoRPMToggle.checked) autoStatus += 'RPM';
  if (autoStatus) {
    ctx.fillStyle = '#9f0'; ctx.font = 'bold 12px Arial'; ctx.fillText('AUTO: ' + autoStatus, ORIG.x - 40, ORIG.y - 35);
  }

  // dashed line to goal center
  const g = goal.position;
  ctx.strokeStyle = 'rgba(255,200,0,0.9)'; ctx.setLineDash([6,6]); ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(ORIG.x, ORIG.y); ctx.lineTo(g.x, g.y); ctx.stroke(); ctx.setLineDash([]);
  // label goal
  ctx.fillStyle = '#fb0'; ctx.font = '14px Arial'; ctx.fillText('GOAL', g.x - 24, g.y - 46);
  // highlight goal bounds
  const w = GOAL_SIZE.w, h = GOAL_SIZE.h;
  ctx.strokeStyle = 'rgba(251,176,0,0.9)'; ctx.lineWidth = 2; ctx.beginPath(); ctx.rect(g.x - w/2, g.y - h/2, w, h); ctx.stroke();
  
  // Draw predicted arc if upgrade purchased
  if (state.purchased.predictedArc && simProjectile) {
    ctx.strokeStyle = 'rgba(0, 255, 100, 0.5)'; ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(simProjectile.pos.x, simProjectile.pos.y);
    // Simulate next 100 steps to show arc
    let testSim = { pos: { x: simProjectile.pos.x, y: simProjectile.pos.y }, vel: { x: simProjectile.vel.x, y: simProjectile.vel.y }, spinRPM: simProjectile.spinRPM };
    for (let i = 0; i < 100; i++) {
      rk4Step(testSim, 1/60);
      if (i % 5 === 0) ctx.lineTo(testSim.pos.x, testSim.pos.y);
      if (testSim.pos.y > HEIGHT - 60) break;
    }
    ctx.stroke();
  }

  ctx.restore();
});

// RK4 integrator for projectile with drag and Magnus
function derivatives(p, v, spinRPM){
  // p: position in pixels, v: velocity in pixels/sec, spinRPM = RPM
  // convert velocity to m/s
  const vx = v.x / scale; const vy = v.y / scale;
  const speed = Math.sqrt(vx*vx + vy*vy);

  // drag acceleration (m/s^2)
  const ax_drag = (speed > 0) ? -kDrag * speed * vx : 0;
  const ay_drag = (speed > 0) ? -kDrag * speed * vy : 0;

  // Magnus lift: use kMagnus * |v|^2 scaled by spin magnitude (normalize RPM to typical range)
  const spinFactor = spinRPM / 3000.0; // 3000 RPM typical baseline
  const magnus = phys.magnusSign * kMagnus * speed * speed * spinFactor; // m/s^2 upward when positive

  // in world coords: y is vertical (positive down), so gravity is +g downward
  const ax_m = ax_drag; // Magnus acts mostly vertical for axisymmetric top/bottom spin
  const ay_m = phys.gravity + ay_drag - magnus; // subtract magnus to lift upwards (reduce downward accel)

  // convert back to pixels/sec^2
  return { ax: ax_m * scale, ay: ay_m * scale };
}

function rk4Step(sim, dt){
  // state: pos (px), vel (px/s)
  const s1_v = { x: sim.vel.x, y: sim.vel.y };
  const a1 = derivatives(sim.pos, s1_v, sim.spinRPM);

  const s2_v = { x: sim.vel.x + a1.ax * dt/2, y: sim.vel.y + a1.ay * dt/2 };
  const a2 = derivatives({ x: sim.pos.x + s1_v.x * dt/2, y: sim.pos.y + s1_v.y * dt/2 }, s2_v, sim.spinRPM);

  const s3_v = { x: sim.vel.x + a2.ax * dt/2, y: sim.vel.y + a2.ay * dt/2 };
  const a3 = derivatives({ x: sim.pos.x + s2_v.x * dt/2, y: sim.pos.y + s2_v.y * dt/2 }, s3_v, sim.spinRPM);

  const s4_v = { x: sim.vel.x + a3.ax * dt, y: sim.vel.y + a3.ay * dt };
  const a4 = derivatives({ x: sim.pos.x + s3_v.x * dt, y: sim.pos.y + s3_v.y * dt }, s4_v, sim.spinRPM);

  // update position and velocity
  sim.pos.x += (dt/6) * (s1_v.x + 2*s2_v.x + 2*s3_v.x + s4_v.x);
  sim.pos.y += (dt/6) * (s1_v.y + 2*s2_v.y + 2*s3_v.y + s4_v.y);

  sim.vel.x += (dt/6) * (a1.ax + 2*a2.ax + 2*a3.ax + a4.ax);
  sim.vel.y += (dt/6) * (a1.ay + 2*a2.ay + 2*a3.ay + a4.ay);
}

// simulation update loop: run RK4 when simProjectile exists
(function simTick(){
  const dt = 1/60; // fixed timestep (seconds)
  if (simProjectile){
    rk4Step(simProjectile, dt);
    // check ground
    if (simProjectile.pos.y > HEIGHT - 60){
      // hit ground -> stop sim and respawn
      simProjectile = null; spawnBall();
    }
    // check goal collision (goal is axis-aligned rectangle)
    if (simProjectile){
      const g = goal.position; const w = GOAL_SIZE.w, h = GOAL_SIZE.h;
      if (simProjectile.pos.x > g.x - w/2 && simProjectile.pos.x < g.x + w/2 && simProjectile.pos.y > g.y - h/2 && simProjectile.pos.y < g.y + h/2){
        const now = performance.now();
        const timeSec = Math.max(0.01, (now - startTime)/1000);
        const dx = simProjectile.pos.x - g.x; const dy = simProjectile.pos.y - g.y;
        const dist = Math.sqrt(dx*dx + dy*dy);
        const maxDist = 100;
        const accuracyFactor = Math.max(0, 1 - (dist / maxDist));
        const speedFactor = Math.max(0, 1 - Math.min(5, timeSec)/5);
        let points = Math.round(100 * (0.5*accuracyFactor + 0.5*speedFactor) );
        // Apply shot multiplier
        points *= getShotMultiplier();
        // Apply speed bonus for fast shots
        points *= getSpeedMultiplier(timeSec);
        state.money += points * getIncomeMultiplier(); 
        state.totalEarned += points * getIncomeMultiplier();
        state.lastScore = Math.round(points * getIncomeMultiplier());
        state.shotCount++;
        moveGoal(); // Move goal after successful shot
        updateUI();
        simProjectile = null; spawnBall();
      }
    }
  }
  requestAnimationFrame(simTick);
})();

// draw simulated projectile on top
Events.on(render, 'afterRender', ()=>{
  const ctx = render.context;
  if (simProjectile){
    ctx.save();
    const projRadius = (phys.ballDiameterM * scale) / 2.0; ctx.beginPath(); ctx.fillStyle = '#fff'; ctx.arc(simProjectile.pos.x, simProjectile.pos.y, projRadius, 0, Math.PI*2); ctx.fill();
    ctx.strokeStyle = 'rgba(0,0,0,0.2)'; ctx.stroke();
    // small spin indicator
    ctx.strokeStyle = 'rgba(255,255,255,0.7)'; ctx.beginPath(); ctx.moveTo(simProjectile.pos.x, simProjectile.pos.y - 6); ctx.lineTo(simProjectile.pos.x + 8, simProjectile.pos.y - 6); ctx.stroke();
    ctx.restore();
  }
});

// HUD update loop
(function tick(){
  if (startTime) timeEl.textContent = ((performance.now() - startTime)/1000).toFixed(2);
  requestAnimationFrame(tick);
})();

// initial spawn with a fixed reachable goal so the first shot is learnable
spawnBall(); updateUI(); updateUpgradesUI(); Body.setPosition(goal, goalPos);
