const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../static/studio.js'), 'utf8');
function fixture(replies, oldScale='') {
  const elements = new Map(), commands = [];
  function element(id) {
    if (!elements.has(id)) elements.set(id, {textContent: '', hidden: true});
    return elements.get(id);
  }
  const storage = {getItem(key) {return key==='shaft-view'?oldScale:'';}};
  const ctx = vm.createContext({
    document: {querySelector:()=>null,getElementById: element, querySelectorAll: () => []},
    location: {hash: ''}, window: {addEventListener() {}},
    sessionStorage: storage, localStorage: storage, CalibrationGuide: {onStageChange() {}},
    ShaftChart: {calibrationFeed:()=>()=>null,recentPoints: p => p},
    async fetch(url, options) {
      commands.push(JSON.parse(options.body).command);
      const response = replies.shift();
      if (response instanceof Error) throw response;
      if (response?.httpError) return {ok:false,json:async()=>({error:response.httpError})};
      return {ok: true, json: async () => response};
    }
  });
  vm.runInContext(source, ctx);
  vm.runInContext("render = () => {}; state = {calibration: {state: 'running'}}; notice('');", ctx);
  return {element, commands, run: code => vm.runInContext(code, ctx)};
}
const live = () => ({trace: {points: []}, calibration: {state: 'running'}});

test('the shaft chart always fits the visible angles even with a saved old scale preference',()=>{
  for(const oldScale of ['full','multi','fit']) assert.equal(fixture([],oldScale).run('angleMode'),'fit');
});
test('a missed status poll clears on recovery and preserves the separate command notice', async () => {
  const ui = fixture([new Error('Failed to fetch'), live()]);
  await ui.run("notice('Motion interlock active.'); tick()");
  assert.equal(ui.run('state.telemetry_fresh'),false);
  assert.match(ui.element('workspace-link').textContent, /Calibration status may be out of date/);
  await ui.run('tick()');
  assert.equal(ui.element('workspace-link').hidden, true);
  assert.equal(ui.element('notification').textContent, 'Motion interlock active.');
  assert.deepEqual(ui.commands, ['state', 'state']);
});
test('loss after a successful start retries only the state poll', async () => {
  const ui = fixture([{run_id: 'running-id'}, new Error('Failed to fetch'), live()]);
  assert.equal((await ui.run("action('calibrate')")).run_id, 'running-id');
  await ui.run('tick()');
  assert.deepEqual(ui.commands, ['calibrate', 'state', 'state']);
  assert.equal(ui.element('workspace-link').hidden, true);
});
test('an unconfirmed motion command is not resent on reconnect', async () => {
  const ui = fixture([new Error('Failed to fetch'), live()]);
  await ui.run("action('calibrate')");
  await ui.run('tick()');
  assert.match(ui.element('notification').textContent, /Response lost for calibrate/);
  assert.deepEqual(ui.commands, ['calibrate', 'state']);
});

test('structured status errors preserve launcher guidance and clear on a good poll', async () => {
  const failed='Studio could not display the current data. Check the calibration report.';
  const denied='Open the workspace using its local launcher.';
  const ui=fixture([{httpError:failed},{httpError:denied},live()]);
  await ui.run("notice('Motion interlock active.'); tick()");
  assert.equal(ui.element('workspace-link').textContent,failed);
  await ui.run('tick()');
  assert.equal(ui.element('workspace-link').textContent,denied);
  await ui.run('tick()');
  assert.equal(ui.element('workspace-link').hidden,true);
  assert.equal(ui.element('notification').textContent,'Motion interlock active.');
  assert.deepEqual(ui.commands,['state','state','state']);
});
