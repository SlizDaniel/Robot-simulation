const { test } = require('node:test');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');
const http = require('node:http');
const fs = require('node:fs/promises');
const path = require('node:path');
const delay = ms => new Promise(resolve => setTimeout(resolve, ms));

// Real browser interactions with a deterministic implementation of the existing HTTP contract.
// Network failures are injected without modifying or relying on a running C++ server.
test('editor, playback, synchronization and responsive canvas', { timeout: 60000 }, async () => {
  const root = path.resolve(__dirname, '..');
  const server = http.createServer(async (req, res) => {
    const file = req.url === '/' ? 'index.html' : req.url.slice(1);
    if (!['index.html', 'app.js', 'styles.css'].includes(file)) { res.writeHead(404).end(); return; }
    res.setHeader('Content-Type', file.endsWith('.js') ? 'text/javascript' : file.endsWith('.css') ? 'text/css' : 'text/html');
    res.end(await fs.readFile(path.join(root, file)));
  });
  await new Promise(resolve => server.listen(0, '127.0.0.1', resolve));
  let browser;
  try {
    browser = await chromium.launch({ headless: true });
    const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
    const errors = [];
    page.on('pageerror', error => errors.push(error.message));
    let config = null, snapshot = null, routePath = [], trajectory = [];
    let failConfig = false, hangStep = false, terminalNextStep = null;
    let shiftSnapshotAfterInit = true, mismatchConfigOnce = false;
    let inFlight = 0, maxInFlight = 0, stepRequests = 0;
    const sensors = ['front_left', 'front', 'front_right'].map((role, id) => ({
      id, role, relative_pose: { x: 0, y: 0, theta: (1 - id) * Math.PI / 4 },
      min_distance: 0, max_distance: 20, field_of_view: Math.PI / 2,
    }));
    function resetSnapshot() {
      snapshot = { robot_pose: { ...config.robot.pose }, robot_velocity: { ...config.robot.velocity },
        simulation_step: 0, simulation_time: 0, stopped: false, update: null,
        navigation: { status: 'Idle', active_waypoint_index: 0, waypoint_count: 0, goal: null } };
      routePath = [];
      trajectory = [{ ...snapshot.robot_pose }];
    }
    await page.route('**/api/**', async route => {
      const endpoint = new URL(route.request().url()).pathname;
      const reply = (body, status = 200) => route.fulfill({ status, contentType: 'application/json', body: JSON.stringify(body) });
      if (endpoint.endsWith('/health')) return reply({ status: 'ok', backend: 'cpp' });
      if (endpoint.endsWith('/init')) {
        assert.equal(route.request().method(), 'POST');
        config = route.request().postDataJSON();
        assert.equal(config.sensors, undefined);
        resetSnapshot(); return reply(snapshot);
      }
      if (endpoint.endsWith('/config') && failConfig) return route.abort();
      if (!config) return reply({ error: 'Simulation is not initialized' }, 409);
      if (endpoint.endsWith('/config')) {
        if (mismatchConfigOnce) {
          mismatchConfigOnce = false;
          return reply({ ...config, environment: { ...config.environment, width: config.environment.width + 1 }, sensors });
        }
        if (shiftSnapshotAfterInit) {
          snapshot.robot_pose.x += 1;
          trajectory[0] = { ...snapshot.robot_pose };
          shiftSnapshotAfterInit = false;
        }
        return reply({ ...config, sensors });
      }
      if (endpoint.endsWith('/state')) return reply(snapshot);
      if (endpoint.endsWith('/path')) return reply({ navigation: snapshot.navigation, waypoints: routePath });
      if (endpoint.endsWith('/trajectory')) {
        const from = Number(new URL(route.request().url()).searchParams.get('from') || 0);
        if (!Number.isInteger(from) || from < 0 || from > trajectory.length) return reply({ error: 'Invalid from' }, 400);
        const poses = trajectory.slice(from, from + 500);
        return reply({ from, next_index: from + poses.length, total_count: trajectory.length, poses });
      }
      if (endpoint.endsWith('/goal')) {
        const goal = route.request().postDataJSON();
        if (goal.x === 999) return reply({ error: 'Goal is unreachable' }, 422);
        routePath = [{ x: snapshot.robot_pose.x, y: snapshot.robot_pose.y }, goal];
        snapshot.navigation = { status: 'FollowingPath', active_waypoint_index: 0,
          waypoint_count: routePath.length, goal };
        return reply({ navigation: snapshot.navigation, waypoints: routePath });
      }
      if (endpoint.endsWith('/reset')) { resetSnapshot(); return reply(snapshot); }
      if (endpoint.endsWith('/step')) {
        stepRequests++;
        if (hangStep) return;
        inFlight++; maxInFlight = Math.max(maxInFlight, inFlight);
        await delay(60);
        snapshot.simulation_step++;
        snapshot.simulation_time = snapshot.simulation_step * config.simulation.dt;
        snapshot.robot_pose.x += 0.1;
        trajectory.push({ ...snapshot.robot_pose });
        snapshot.update = { step_accepted: true, stop_reason: 'None', raycast_results: sensors.map(s => ({
          sensor_id: s.id, object_detected: true, distance_to_object: 3, detection_type: 'OBJECTDETECTED',
        })) };
        if (snapshot.navigation.status === 'FollowingPath') snapshot.navigation.active_waypoint_index = 1;
        if (terminalNextStep) {
          snapshot.navigation.status = terminalNextStep;
          if (terminalNextStep === 'GoalReached') {
            snapshot.navigation.active_waypoint_index = snapshot.navigation.waypoint_count;
          }
          terminalNextStep = null;
        }
        inFlight--; return reply(snapshot);
      }
      throw new Error(`Unexpected endpoint ${endpoint}`);
    });
    const url = `http://127.0.0.1:${server.address().port}`;
    await page.goto(url);
    await page.waitForFunction(() => !document.querySelector('#initialize').disabled);
    await page.click('#initialize');
    await page.waitForFunction(() => !document.querySelector('#step').disabled);
    assert.equal(await page.locator('#metric-position').innerText(), '-7.00, 0.00');
    await page.uncheck('#show-sensors');
    const coordinates = await page.evaluate(() => {
      const center = worldToScreen({ x: 0, y: 0 });
      const upper = worldToScreen({ x: 0, y: 2 });
      const robot = worldToScreen(state.snapshot.robot_pose);
      const obstacle = worldToScreen(state.active.obstacles[0].pose);
      const context = document.querySelector('#scene-canvas').getContext('2d');
      const ratio = devicePixelRatio;
      const colorAt = point => Array.from(context.getImageData(point.x * ratio, point.y * ratio, 1, 1).data).slice(0, 3);
      return { center, upper, roundTrip: screenToWorld(robot.x, robot.y),
        robotColor: colorAt(robot), obstacleColor: colorAt(obstacle), view: state.view };
    });
    assert.equal(coordinates.center.x, coordinates.view.centerX);
    assert.equal(coordinates.center.y, coordinates.view.centerY);
    assert.ok(coordinates.upper.y < coordinates.center.y);
    assert.ok(Math.abs(coordinates.roundTrip.x + 7) < 1e-9);
    assert.deepEqual(coordinates.robotColor, [226, 166, 94]);
    assert.deepEqual(coordinates.obstacleColor, [191, 112, 104]);
    await page.check('#show-sensors');
    const goalRegion = () => page.evaluate(() => {
      const point = worldToScreen({ x: -4, y: 0 });
      const ratio = devicePixelRatio;
      return Array.from(document.querySelector('#scene-canvas').getContext('2d').getImageData(
        Math.round((point.x - 7) * ratio), Math.round((point.y - 7) * ratio),
        15 * ratio, 15 * ratio).data);
    });
    const beforeRoute = await goalRegion();
    await page.locator('#goal-x').fill('-4');
    await page.locator('#goal-y').fill('0');
    await page.click('#navigate');
    await page.waitForFunction(() => document.querySelector('#navigation-status').textContent === 'W drodze');
    assert.deepEqual(await page.evaluate(() => state.navigationPath.at(-1)), { x: -4, y: 0 });
    assert.notDeepEqual(await goalRegion(), beforeRoute);
    await page.locator('#goal-x').fill('999');
    await page.click('#navigate');
    await page.waitForFunction(() => document.querySelector('#message').textContent.includes('Goal is unreachable'));
    assert.deepEqual(await page.evaluate(() => state.navigationPath.at(-1)), { x: -4, y: 0 });
    await page.click('#step');
    await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '1');
    assert.equal(await page.locator('#navigation-progress').innerText(), '2 z 2');
    assert.equal(await page.evaluate(() => state.trajectory.length), 2);
    await page.selectOption('#pace', '100');
    await page.click('#start');
    await page.waitForFunction(() => Number(document.querySelector('#metric-step').textContent) >= 3);
    await page.click('#pause');
    await page.waitForFunction(() => !document.querySelector('#reset').disabled);
    const paused = stepRequests; await delay(300); assert.equal(stepRequests, paused);
    assert.equal(maxInFlight, 1);
    for (let index = 0; index < 501; index++) {
      trajectory.push({ ...snapshot.robot_pose, x: snapshot.robot_pose.x + (index + 1) * 0.001 });
    }
    snapshot.robot_pose = { ...trajectory.at(-1) };
    snapshot.simulation_step += 501;
    await page.click('#reconnect');
    await page.waitForFunction(() => !document.querySelector('#reset').disabled);
    assert.equal(await page.evaluate(() => state.trajectory.length), trajectory.length);
    assert.deepEqual(await page.evaluate(() => state.navigationPath.at(-1)), { x: -4, y: 0 });
    assert.equal(await page.locator('#goal-x').inputValue(), '-4');
    await page.click('#reset');
    await page.waitForFunction(() => document.querySelector('#metric-step').textContent === '0');
    assert.deepEqual(await page.evaluate(() => state.navigationPath), []);
    assert.equal(await page.locator('#navigation-status').innerText(), 'Brak celu');
    const x = page.locator('[data-path="robot.pose.x"]');
    await x.fill('');
    assert.equal(await page.locator('#add-obstacle').isDisabled(), true);
    assert.equal(await page.locator('#navigate').isDisabled(), true);
    assert.equal(await page.locator('#reset').isDisabled(), false);
    await page.click('#reset');
    assert.equal(await x.inputValue(), '');
    await page.click('#undo'); assert.equal(Number(await x.inputValue()), config.robot.pose.x);
    await x.fill('-7');
    await page.click('#discard'); assert.equal(Number(await x.inputValue()), config.robot.pose.x);
    await page.click('#add-obstacle');
    assert.equal(await page.locator('.obstacle-card').count(), 2);
    await page.locator('[data-duplicate="1"]').click();
    assert.equal(await page.locator('.obstacle-card').count(), 3);
    await page.click('#undo'); assert.equal(await page.locator('.obstacle-card').count(), 2);
    const downloadEvent = page.waitForEvent('download');
    await page.click('#export-scene');
    const download = await downloadEvent;
    const exported = JSON.parse(await fs.readFile(await download.path(), 'utf8'));
    assert.equal(exported.obstacles.length, 2); assert.equal(exported.sensors, undefined);
    exported.robot.pose.x = -6;
    await page.locator('#scene-file').setInputFiles({ name: 'scene.json', mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(exported)) });
    await page.waitForFunction(() => document.querySelector('[data-path="robot.pose.x"]').value === '-6');
    await page.locator('#scene-file').setInputFiles({ name: 'bad.json', mimeType: 'application/json', buffer: Buffer.from('{}') });
    await page.waitForFunction(() => document.querySelector('#message').textContent.includes('Import odrzucony'));
    assert.equal(await x.inputValue(), '-6');
    mismatchConfigOnce = true;
    await page.click('#initialize');
    await page.waitForFunction(() => document.querySelector('#run-state').textContent === 'Wymaga synchronizacji');
    await page.click('#reconnect');
    await page.waitForFunction(() => !document.querySelector('#step').disabled);
    failConfig = true;
    await page.click('#initialize');
    await page.waitForFunction(() => document.querySelector('#run-state').textContent === 'Wymaga synchronizacji');
    assert.equal(await page.locator('#step').isDisabled(), true);
    failConfig = false;
    await page.click('#reconnect');
    await page.waitForFunction(() => !document.querySelector('#step').disabled);
    hangStep = true;
    const beforeTimeout = stepRequests;
    await page.click('#step');
    await page.waitForFunction(() => document.querySelector('#message').textContent.includes('8 s'), null, { timeout: 12000 });
    assert.equal(stepRequests, beforeTimeout + 1);
    hangStep = false;
    await page.click('#reconnect');
    await page.waitForFunction(() => !document.querySelector('#step').disabled);
    terminalNextStep = 'GoalReached';
    const beforeGoal = stepRequests;
    await page.click('#start');
    await page.waitForFunction(() => document.querySelector('#run-state').textContent === 'Cel osiągnięty');
    await delay(250);
    assert.equal(stepRequests, beforeGoal + 1);
    assert.equal(await page.locator('#start').isDisabled(), true);
    assert.equal(await page.locator('#step').isDisabled(), true);
    await page.click('#reset');
    await page.waitForFunction(() => !document.querySelector('#step').disabled);
    terminalNextStep = 'Failed';
    const beforeFailure = stepRequests;
    await page.click('#start');
    await page.waitForFunction(() => document.querySelector('#run-state').textContent === 'Nawigacja nieudana');
    await delay(250);
    assert.equal(stepRequests, beforeFailure + 1);
    assert.equal(await page.locator('#start').isDisabled(), true);
    assert.equal(await page.locator('#step').isDisabled(), true);
    await page.click('#reset');
    await page.waitForFunction(() => !document.querySelector('#step').disabled);
    await page.click('#zoom-in'); await page.click('#fit-scene');
    await page.uncheck('#show-sensors'); await page.check('#show-sensors');
    await page.locator('[data-path="robot.pose.theta"]').fill('0.3');
    const box = await page.locator('#scene-canvas').boundingBox();
    const scale = Math.min((box.width - 76) / 30, (box.height - 76) / 12);
    await page.mouse.move(box.x + box.width / 2 - 6 * scale, box.y + box.height / 2);
    await page.mouse.down();
    await page.mouse.move(box.x + box.width / 2 + 15 * scale, box.y + box.height / 2, { steps: 4 });
    await page.mouse.up();
    const boundaryX = Number(await x.inputValue());
    assert.ok(boundaryX + (2 * Math.cos(0.3) + 1.5 * Math.sin(0.3)) / 2 <= 15 + 1e-12);
    assert.ok(boundaryX > 13);
    await page.click('#discard');
    await page.screenshot({ path: '/tmp/robot-frontend-desktop.png', fullPage: true });
    await page.setViewportSize({ width: 390, height: 844 });
    await page.screenshot({ path: '/tmp/robot-frontend-mobile.png', fullPage: true });
    assert.equal(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
    assert.equal(await page.evaluate(() => document.querySelector('.stage-column').getBoundingClientRect().top < document.querySelector('.editor').getBoundingClientRect().top), true);
    assert.deepEqual(errors, []);
  } finally {
    if (browser) await browser.close();
    await new Promise(resolve => server.close(resolve));
  }
});
