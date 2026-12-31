const { test } = require('node:test');
const assert = require('node:assert/strict');
const { spawn } = require('node:child_process');
const { chromium } = require('playwright');
const fs = require('node:fs');
const net = require('node:net');
const path = require('node:path');

const projectRoot = path.resolve(__dirname, '../..');
const serverBinary = process.env.ROBOT_SIMULATOR_SERVER_BINARY ||
  path.join(projectRoot, 'build/robot_simulator_server');
const baseUrl = 'http://127.0.0.1:8080';
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

async function assertPortFree() {
  await new Promise((resolve, reject) => {
    const probe = net.connect({ host: '127.0.0.1', port: 8080 });
    probe.once('connect', () => {
      probe.destroy();
      reject(new Error('Port 8080 already has a listening server'));
    });
    probe.once('error', error => {
      if (error.code === 'ECONNREFUSED') resolve();
      else reject(error);
    });
  });
}

async function startBackend() {
  if (!fs.existsSync(serverBinary)) {
    throw new Error('Build the C++ server first: cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build --parallel');
  }
  await assertPortFree();
  const child = spawn(serverBinary, [], { cwd: projectRoot, stdio: ['ignore', 'ignore', 'pipe'] });
  let stderr = '';
  child.stderr.on('data', chunk => { stderr += chunk.toString(); });
  for (let attempt = 0; attempt < 100; attempt++) {
    if (child.exitCode !== null) break;
    try {
      const response = await fetch(`${baseUrl}/api/health`, { signal: AbortSignal.timeout(500) });
      if (response.ok && child.exitCode === null) return child;
    } catch { /* Wait until the owned server is ready. */ }
    await wait(100);
  }
  await stopBackend(child);
  throw new Error(`The C++ server did not start: ${stderr || 'no error output'}`);
}

async function stopBackend(child) {
  if (child.exitCode !== null) return;
  await new Promise(resolve => {
    const timeout = setTimeout(() => child.kill('SIGKILL'), 3000);
    child.once('exit', () => { clearTimeout(timeout); resolve(); });
    child.kill('SIGTERM');
  });
}

async function newPage(browser) {
  const page = await browser.newPage({ viewport: { width: 1280, height: 900 } });
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto(baseUrl);
  await page.waitForFunction(() => !document.querySelector('#initialize').disabled);
  return { page, errors };
}

async function initialize(page) {
  await page.click('#initialize');
  await page.waitForFunction(() => !document.querySelector('#step').disabled);
  assert.equal(await page.locator('#metric-step').innerText(), '0');
}

test('smoke tests against the real C++ HTTP server', { timeout: 240000 }, async t => {
  const server = await startBackend();
  let browser;
  try {
    browser = await chromium.launch({ headless: true });

    await t.test('Initialize, Step and Reset reflect the server snapshot', async () => {
      const { page, errors } = await newPage(browser);
      try {
        await initialize(page);
        assert.equal(await page.locator('#metric-position').innerText(), '-8.00, 0.00');
        await page.click('#step');
        await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '1');
        const snapshot = await (await fetch(`${baseUrl}/api/simulation/state`)).json();
        assert.equal(await page.locator('#metric-position').innerText(),
          `${snapshot.robot_pose.x.toFixed(2)}, ${snapshot.robot_pose.y.toFixed(2)}`);
        assert.notEqual(snapshot.robot_pose.x, -8);
        assert.equal(await page.evaluate(() => state.trajectory.length), 2);
        await page.click('#initialize');
        await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '0');
        assert.equal(await page.evaluate(() => state.trajectory.length), 1);
        await page.click('#step');
        await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '1');
        await page.click('#reset');
        await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '0');
        assert.equal(await page.locator('#metric-position').innerText(), '-8.00, 0.00');
        assert.equal(await page.evaluate(() => state.trajectory.length), 1);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('invalid scene shows an error and preserves the active session', async () => {
      const { page, errors } = await newPage(browser);
      try {
        await page.locator('[data-path="robot.pose.x"]').fill('100');
        await page.click('#initialize');
        await page.waitForFunction(() => document.querySelector('#message').textContent.includes('Inicjalizacja nie została potwierdzona'));
        assert.equal(await page.locator('#message').evaluate(node => node.classList.contains('error')), true);
        const snapshot = await (await fetch(`${baseUrl}/api/simulation/state`)).json();
        assert.equal(snapshot.robot_pose.x, -8);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('Start, Pause and Reset serialize requests and clear the displayed run', async () => {
      const { page, errors } = await newPage(browser);
      let activeSteps = 0, maxActiveSteps = 0, stepRequests = 0;
      page.on('request', request => {
        if (request.url().endsWith('/api/simulation/step')) {
          activeSteps++;
          stepRequests++;
          maxActiveSteps = Math.max(maxActiveSteps, activeSteps);
        }
      });
      const complete = request => {
        if (request.url().endsWith('/api/simulation/step')) activeSteps--;
      };
      page.on('requestfinished', complete);
      page.on('requestfailed', complete);
      try {
        await initialize(page);
        await page.selectOption('#pace', '100');
        await page.click('#start');
        assert.equal(await page.locator('#reset').isDisabled(), true);
        await page.waitForFunction(() => Number(document.querySelector('#metric-step').textContent) >= 3);
        await page.click('#pause');
        await page.waitForFunction(() => !document.querySelector('#reset').disabled);
        const pausedCount = stepRequests;
        await wait(250);
        assert.equal(stepRequests, pausedCount);
        assert.equal(maxActiveSteps, 1);
        await page.click('#reset');
        await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '0');
        await wait(250);
        assert.equal(await page.locator('#metric-step').innerText(), '0');
        assert.equal(await page.evaluate(() => state.trajectory.length), 1);
        assert.equal(activeSteps, 0);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('goal navigation and trajectory survive a browser reload', async () => {
      const { page, errors } = await newPage(browser);
      try {
        const scene = JSON.parse(fs.readFileSync(path.join(projectRoot, 'scenarios/navigation_detour.json'), 'utf8'));
        await page.locator('#scene-file').setInputFiles({ name: 'detour.json', mimeType: 'application/json',
          buffer: Buffer.from(JSON.stringify(scene)) });
        await initialize(page);
        await page.locator('#goal-x').fill('4.5');
        await page.locator('#goal-y').fill('0.5');
        await page.click('#navigate');
        await page.waitForFunction(() => document.querySelector('#navigation-status').textContent === 'W drodze');
        assert.equal(await page.evaluate(() => state.navigationPath.some(point => point.y !== 0.5)), true);
        await page.selectOption('#pace', '100');
        await page.click('#start');
        await page.waitForFunction(() => document.querySelector('#run-state').textContent === 'Cel osiągnięty',
          null, { timeout: 50000 });
        const snapshot = await (await fetch(`${baseUrl}/api/simulation/state`)).json();
        assert.equal(snapshot.navigation.status, 'GoalReached');
        assert.ok(Math.hypot(snapshot.robot_pose.x - 4.5, snapshot.robot_pose.y - 0.5) <= 0.05);
        assert.equal(await page.locator('#start').isDisabled(), true);
        assert.equal(await page.locator('#step').isDisabled(), true);
        assert.equal(await page.locator('#navigate').isDisabled(), false);
        const trailLength = await page.evaluate(() => state.trajectory.length);
        assert.ok(trailLength > 1);

        await page.reload();
        await page.waitForFunction(() => document.querySelector('#navigation-status').textContent === 'Cel osiągnięty');
        assert.equal(await page.evaluate(() => state.trajectory.length), trailLength);
        assert.equal(await page.evaluate(() => state.navigationPath.at(-1).x), 4.5);
        await page.locator('#goal-x').fill('3.5');
        await page.click('#navigate');
        await page.waitForFunction(() => document.querySelector('#navigation-status').textContent === 'W drodze');
        await page.click('#reset');
        await page.waitForFunction(() => document.querySelector('#navigation-status').textContent === 'Brak celu');
        assert.deepEqual(await page.evaluate(() => state.navigationPath), []);
        assert.equal(await page.evaluate(() => state.trajectory.length), 1);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('unreachable goal preserves the active route and session', async () => {
      const { page, errors } = await newPage(browser);
      try {
        const scene = JSON.parse(fs.readFileSync(path.join(projectRoot, 'scenarios/navigation_unreachable.json'), 'utf8'));
        await page.locator('#scene-file').setInputFiles({ name: 'unreachable.json', mimeType: 'application/json',
          buffer: Buffer.from(JSON.stringify(scene)) });
        await initialize(page);
        await page.locator('#goal-x').fill('-3.5');
        await page.locator('#goal-y').fill('0.5');
        await page.click('#navigate');
        await page.waitForFunction(() => document.querySelector('#navigation-status').textContent === 'W drodze');
        const routeBefore = await (await fetch(`${baseUrl}/api/simulation/path`)).json();
        const stateBefore = await (await fetch(`${baseUrl}/api/simulation/state`)).json();

        await page.locator('#goal-x').fill('4.5');
        await page.click('#navigate');
        await page.waitForFunction(() => document.querySelector('#message').textContent.includes('Nie udało się wyznaczyć trasy'));
        assert.deepEqual(await (await fetch(`${baseUrl}/api/simulation/path`)).json(), routeBefore);
        assert.deepEqual(await (await fetch(`${baseUrl}/api/simulation/state`)).json(), stateBefore);
        assert.deepEqual(await page.evaluate(() => state.navigationPath), routeBefore.waypoints);
        assert.equal(await page.locator('#step').isDisabled(), false);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    const serverState = async () => (await fetch(`${baseUrl}/api/simulation/state`)).json();
    const text = (page, selector) => page.locator(selector).innerText();
    const waitForRunState = (page, value) => page.waitForFunction(
      expected => document.querySelector('#run-state').textContent === expected, value, { timeout: 40000 });
    const screenPoint = async (page, world) => {
      const box = await page.locator('#scene-canvas').boundingBox();
      const point = await page.evaluate(target => worldToScreen(target), world);
      return { x: box.x + point.x, y: box.y + point.y };
    };
    const initializeDefault = async page => {
      await page.locator('#scene-file').setInputFiles(path.join(projectRoot, 'scenarios/defaul.json'));
      await page.waitForFunction(() => document.querySelector('#message').textContent.includes('Wczytano projekt'));
      await initialize(page);
    };

    await t.test('scan builds the robot map, which observed navigation can use', async () => {
      const { page, errors } = await newPage(browser);
      try {
        await initializeDefault(page);
        assert.equal(await text(page, '#metric-map'), 'brak');
        await page.selectOption('#map-source', 'observed');
        await page.locator('#goal-x').fill('-7');
        await page.locator('#goal-y').fill('0');
        await page.click('#navigate');
        await page.waitForFunction(() => document.querySelector('#message').textContent.includes('No observed map exists'));
        assert.equal(await page.locator('#step').isDisabled(), false);
        await page.selectOption('#pace', '10');
        await page.click('#tab-scan');
        await page.click('#scan');
        await page.waitForFunction(() => document.querySelector('#message').textContent.includes('Skan zakończony'),
          null, { timeout: 40000 });
        assert.equal((await serverState()).scan_status, 'Complete');
        assert.equal(await text(page, '#metric-scan'), 'Zakończony');
        const map = await (await fetch(`${baseUrl}/api/simulation/map`)).json();
        assert.equal(await page.evaluate(() => state.map.revision), map.revision);
        assert.match(await text(page, '#metric-map'), /komórek/);
        await page.click('#tab-goal');
        await page.click('#navigate');
        await waitForRunState(page, 'Nawigacja');
        await page.click('#start');
        await waitForRunState(page, 'Cel osiągnięty');
        await page.click('#reset');
        await page.waitForFunction(() => document.querySelector('#metric-map').textContent === 'brak');
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('clicking the canvas picks a goal and exploration reaches it', async () => {
      const { page, errors } = await newPage(browser);
      try {
        await initializeDefault(page);
        const target = await screenPoint(page, { x: -4, y: 1 });
        await page.mouse.click(target.x, target.y);
        assert.ok(Math.abs(Number(await page.locator('#goal-x').inputValue()) + 4) < 0.1);
        assert.ok(Math.abs(Number(await page.locator('#goal-y').inputValue()) - 1) < 0.1);
        await page.selectOption('#pace', '10');
        await page.click('#explore');
        await waitForRunState(page, 'Eksploracja');
        assert.equal(await page.locator('#explore').isDisabled(), true);
        await page.click('#pause');
        await waitForRunState(page, 'Eksploracja · pauza');
        await page.click('#start');
        await page.waitForFunction(() => document.querySelector('#message').textContent.includes('cel osiągnięty'),
          null, { timeout: 40000 });
        const snapshot = await serverState();
        assert.equal(snapshot.exploration_status, 'Reached');
        assert.match(await text(page, '#metric-exploration'), /Cel osiągnięty · skany: \d+/);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('Stop cancels exploration', async () => {
      const { page, errors } = await newPage(browser);
      try {
        await initializeDefault(page);
        await page.locator('#goal-x').fill('12');
        await page.locator('#goal-y').fill('0');
        await page.click('#explore');
        await page.waitForFunction(() => Number(document.querySelector('#metric-step').textContent) >= 3);
        await page.click('#stop');
        await page.waitForFunction(() => document.querySelector('#message').textContent === 'Robot zatrzymany.');
        const stopped = await serverState();
        assert.equal(stopped.exploration_status, 'Cancelled');
        assert.equal(stopped.control_mode, 'Idle');
        await wait(300);
        assert.equal((await serverState()).simulation_step, stopped.simulation_step);
        assert.equal(await page.locator('#explore').isDisabled(), false);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('manual drive moves only while a key or button is held', async () => {
      const { page, errors } = await newPage(browser);
      const released = async () => {
        await page.waitForFunction(() => !state.driving && !state.busy);
        const snapshot = await serverState();
        assert.equal(snapshot.control_mode, 'Idle');
        await wait(300);
        assert.equal((await serverState()).simulation_step, snapshot.simulation_step);
        return snapshot;
      };
      try {
        await initializeDefault(page);
        await page.click('#tab-manual');
        await page.keyboard.down('ArrowUp');
        await page.waitForFunction(() => Number(document.querySelector('#metric-step').textContent) >= 3);
        await page.keyboard.up('ArrowUp');
        const forward = await released();
        assert.ok(forward.robot_pose.x > -8);
        const button = await page.locator('[data-drive="left"]').boundingBox();
        await page.mouse.move(button.x + button.width / 2, button.y + button.height / 2);
        await page.mouse.down();
        await page.waitForFunction(step => Number(document.querySelector('#metric-step').textContent) >= step,
          forward.simulation_step + 2);
        await page.mouse.up();
        const turned = await released();
        assert.ok(turned.robot_pose.theta > forward.robot_pose.theta);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });

    await t.test('true obstacles can be hidden from the view', async () => {
      const { page, errors } = await newPage(browser);
      try {
        await initializeDefault(page);
        await page.uncheck('#show-sensors');
        await page.uncheck('#show-grid');
        const color = () => page.evaluate(() => {
          const point = worldToScreen({ x: 8, y: 1 });
          const ratio = devicePixelRatio;
          return Array.from(document.querySelector('#scene-canvas').getContext('2d')
            .getImageData(point.x * ratio, point.y * ratio, 1, 1).data).slice(0, 3);
        });
        const shown = await color();
        await page.uncheck('#show-obstacles');
        assert.notDeepEqual(await color(), shown);
        assert.deepEqual(errors, []);
      } finally { await page.close(); }
    });
  } finally {
    if (browser) await browser.close();
    await stopBackend(server);
  }
});
