// 直接运行 car_console.html 的内联脚本，只替换浏览器/串口边界。
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const path = require('node:path');
const source = fs.readFileSync(path.join(__dirname, '../Tools/car_console.html'), 'utf8')
  .match(/<script>([\s\S]*?)<\/script>/)[1];

function makeCtx2d() {
  return {
    setTransform() {}, clearRect() {}, beginPath() {}, moveTo() {}, lineTo() {},
    stroke() {}, fillText() {}, setLineDash() {},
    lineWidth: 0, strokeStyle: '', fillStyle: '', font: '', textAlign: '', textBaseline: ''
  };
}

function harness() {
  const nodes = new Map();
  const sent = [];
  let now = 1000;
  const timers = [];
  const intervals = [];

  function element(tag = 'div') {
    return {
      tagName: tag.toUpperCase(), value: '', disabled: false, checked: false,
      textContent: '', innerHTML: '', className: '', children: [],
      attributes: {}, listeners: {}, style: {}, scrollTop: 0, scrollHeight: 0,
      classList: {add() {}, remove() {}, toggle() {}},
      setAttribute(k, v) { this.attributes[k] = v; },
      getAttribute(k) { return this.attributes[k] ?? null; },
      addEventListener(name, handler) { (this.listeners[name] ||= []).push(handler); },
      appendChild(node) { this.children.push(node); },
      getContext() { return makeCtx2d(); },
      dispatchEvent(ev) { for (const h of this.listeners[ev.type] || []) h({target: this}); }
    };
  }

  const document = {
    documentElement: {dataset: {}},
    activeElement: null,
    createElement: tag => element(tag),
    getElementById(id) {
      if (!nodes.has(id)) nodes.set(id, element(id.startsWith('chart') ? 'canvas' : 'div'));
      return nodes.get(id);
    },
    body: {appendChild() {}}
  };

  const context = vm.createContext({
    document,
    navigator: {serial: {addEventListener() {}, requestPort: async () => ({})}},
    window: {addEventListener() {}, devicePixelRatio: 1},
    performance: {now: () => now},
    setTimeout(fn, ms) { timers.push({fn, at: now + ms}); return timers.length; },
    clearTimeout() {},
    setInterval(fn, ms) { intervals.push({fn, ms, next: now + ms}); return intervals.length; },
    clearInterval() {},
    requestAnimationFrame() { return 0; },
    getComputedStyle() { return {getPropertyValue: () => '#e8edf3'}; },
    Event: class {constructor(type) { this.type = type; }},
    Uint8Array, DataView, TextEncoder, console, sent
  });

  vm.runInContext(source, context);
  const run = code => vm.runInContext(code, context);
  run('S.writer = {write: async bytes => sent.push([...bytes])};');

  async function advance(ms) {
    now += ms;
    for (const timer of [...timers]) {
      if (timer.at <= now) { timers.splice(timers.indexOf(timer), 1); timer.fn(); }
    }
    for (const iv of intervals) {
      while (iv.next <= now) { iv.fn(); iv.next += iv.ms; }
    }
    await flush();
  }

  return {run, S: run('S'), sent, nodes, advance};
}

async function flush() {
  for (let i = 0; i < 40; i++) await Promise.resolve();
}

function i16(v) {
  const u = v < 0 ? v + 0x10000 : v;
  return [(u >> 8) & 0xFF, u & 0xFF];
}
function frame(type, fields) {
  const body = [type, ...fields];
  return body.concat(body.reduce((a, b) => a ^ b, 0));
}
function a5(left, right, state) {
  return frame(0xA5, [...i16(left), ...i16(right), state]);
}
function a7(kTarget, kCmd, kTrack, wRef, wGyro, wCmd, vCmd, chassis) {
  const fields = [];
  const push = v => fields.push(...i16(v));
  push(kTarget); push(kCmd); push(kCmd); push(kTrack); push(0); fields.push(0);
  push(wRef); push(wGyro); push(wCmd); push(vCmd); push(chassis); push(0);
  return frame(0xA7, fields);
}
function aa(out0, out1, base, turn) {
  return frame(0xAA, [...i16(out0), ...i16(out1), ...i16(base), ...i16(turn)]);
}
function ab(index, value) {
  const u = value < 0 ? value + 0x100000000 : value;
  return frame(0xAB, [index, (u >>> 24) & 0xFF, (u >>> 16) & 0xFF, (u >>> 8) & 0xFF, u & 0xFF]);
}

test('下行帧与固件黄金向量一致', () => {
  const h = harness();
  assert.deepEqual(JSON.parse(h.run('JSON.stringify([...buildFrame(1)])')), [0xC3, 0x3C, 1, 0, 21]);
  assert.deepEqual(JSON.parse(h.run('JSON.stringify([...buildFrame(2)])')), [0xC3, 0x3C, 2, 0, 42]);
  assert.equal(h.run('crc8([49,50,51,52,53,54,55,56,57])'), 0xF4);

  // 台架：CMD9 子命令2 + 使能 + u16 速度 + i16 曲率（-1500 = 0xFA24）
  const bench = JSON.parse(h.run('JSON.stringify([...buildFrame(9,[2,1,1,44,0xFA,0x24,0])])'));
  assert.deepEqual(bench.slice(0, 11), [0xC3, 0x3C, 9, 7, 2, 1, 1, 44, 0xFA, 0x24, 0]);
  assert.equal(bench[11], h.run('crc8([9,7,2,1,1,44,0xFA,0x24,0])'));

  // 参数写入：index 12，值 1234
  const pw = JSON.parse(h.run('JSON.stringify([...buildFrame(11,[12,0,0,4,210])])'));
  assert.deepEqual(pw.slice(0, 9), [0xC3, 0x3C, 11, 5, 12, 0, 0, 4, 210]);
  assert.equal(pw[9], h.run('crc8([11,5,12,0,0,4,210])'));

  assert.deepEqual(JSON.parse(h.run('JSON.stringify([...buildFrame(12,[255])])')),
    [0xC3, 0x3C, 12, 1, 255, h.run('crc8([12,1,255])')]);
  assert.deepEqual(JSON.parse(h.run('JSON.stringify([...buildFrame(13)])')),
    [0xC3, 0x3C, 13, 0, h.run('crc8([13,0])')]);
});

test('A5/A7/AA/AB 上行解析与 XOR 校验', () => {
  const h = harness();
  const {run, S} = h;

  run(`parseFrames(new Uint8Array(${JSON.stringify([0x00, ...a5(100, -101, 1)])}))`);
  assert.equal(S.rpm[0], 100);
  assert.equal(S.rpm[1], -101);
  assert.equal(S.carState, 1);

  run(`parseFrames(new Uint8Array(${JSON.stringify(a7(1000, 500, 250, 800, -536, 400, 1200, 3000))}))`);
  assert.equal(S.diag.kTarget, 1);
  assert.equal(S.diag.kCmd, 0.5);
  assert.equal(S.diag.kTrack, 0.25);
  assert.equal(S.diag.wRef, 0.8);
  assert.equal(S.diag.wGyro, -0.536);
  assert.equal(S.diag.wCmd, 0.4);
  assert.equal(S.diag.vCmd, 1.2);
  assert.equal(S.diag.chassis, 3);

  run(`parseFrames(new Uint8Array(${JSON.stringify(aa(-10, 100, 1000, -500))}))`);
  assert.deepEqual([S.pwm.out0, S.pwm.out1, S.pwm.base, S.pwm.turn], [-10, 100, 1000, -500]);

  S.params[78] = null;
  S.paramsGot = 0;
  run(`parseFrames(new Uint8Array(${JSON.stringify(ab(78, 1234))}))`);
  assert.equal(S.params[78], 1234);
  assert.equal(S.paramsGot, 1);
});

test('坏校验被丢弃，后续帧仍能同步', () => {
  const h = harness();
  const bad = a5(1, 2, 1);
  bad[bad.length - 1] ^= 0xFF;
  h.run(`parseFrames(new Uint8Array(${JSON.stringify([...bad, ...a5(50, 60, 0)])}))`);
  assert.equal(h.S.rpm[0], 50);
  assert.equal(h.S.rpm[1], 60);
  assert.equal(h.S.carState, 0);
});

test('分片帧保留到下一个数据块', () => {
  const h = harness();
  const full = a5(7, 8, 0);
  // 第一块只到 3 字节，残帧留在 globalThis.rx；第二块拼接后完整解析。
  const left = h.run(`(globalThis.rx = parseFrames(new Uint8Array(${JSON.stringify(full.slice(0, 3))}))).length`);
  assert.equal(left, 3);
  h.run(`parseFrames(new Uint8Array([...globalThis.rx, ...${JSON.stringify(full.slice(3))}]))`);
  assert.equal(h.S.rpm[0], 7);
  assert.equal(h.S.rpm[1], 8);
});

test('参数编辑：80 项界面参数、缩放显示、越界钳制、节流下发', async () => {
  const h = harness();
  const {run, S, sent, advance} = h;
  assert.equal(run('Object.keys(paramUI).length'), 80);
  S.connected = true;

  assert.equal(run('scaledText(PARAM_META[11], 125)'), '1.25');
  assert.equal(run('rawFromInput(PARAM_META[11], "1.25")'), 125);

  // 超范围 RPM 被钳到 900
  run(`paramUI[0].control.value='99999'; paramUI[0].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[0], 900);

  run('flushParamWrites()');
  await advance(50);
  const pw = sent.map(b => [...b]).find(b => b[2] === 11);
  assert.ok(pw, 'CMD 11 应已发送');
  assert.equal(pw[4], 0);
  assert.equal((pw[5] << 24) | (pw[6] << 16) | (pw[7] << 8) | pw[8], 900);

  // 黄障偏移 idx88：范围 15..35 cm，越界钳制
  run(`paramUI[88].control.value='99'; paramUI[88].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[88], 35);
  run(`paramUI[88].control.value='2'; paramUI[88].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[88], 15);

  // 出断加速上限 idx89：原始值 20..200（0.20..2.00 m/s²），步进 10
  run(`paramUI[89].control.value='0.05'; paramUI[89].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[89], 20);
  run(`paramUI[89].control.value='9'; paramUI[89].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[89], 200);

  // 出环加速上限 idx90：原始值 20..200（0.20..2.00 m/s²），步进 10
  run(`paramUI[90].control.value='0.05'; paramUI[90].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[90], 20);
  run(`paramUI[90].control.value='9'; paramUI[90].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[90], 200);

  // 数独初退距离 idx91：0..100 cm，步进 5
  run(`paramUI[91].control.value='999'; paramUI[91].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[91], 100);
  run(`paramUI[91].control.value='-5'; paramUI[91].control.dispatchEvent(new Event('change'))`);
  assert.equal(S.params[91], 0);
});

test('台架启动自动 ARM 并下发速度/曲率，停止发送关闭帧', async () => {
  const h = harness();
  const {run, S, sent, advance} = h;
  S.connected = true;
  S.carState = 0;
  S.bench.speed = 300;
  S.bench.curvature = -1500;

  run('enableBench()');
  await advance(50);   // 先让 ARM 的写操作完成，sleep 定时器才会挂上
  await advance(300);  // 再越过 200 ms 的 ARM 稳定等待
  assert.ok(sent.some(b => b[2] === 1), '应先发送 CMD 1 ARM');
  const bench = sent.map(b => [...b]).filter(b => b[2] === 9).pop();
  assert.ok(bench, '应发送 CMD 9');
  assert.deepEqual(bench.slice(4, 10), [2, 1, 1, 44, 0xFA, 0x24]);

  sent.length = 0;
  run('disableBench()');
  await advance(60);
  const off = sent.map(b => [...b]).filter(b => b[2] === 9).pop();
  assert.ok(off);
  assert.equal(off[5], 0);
});

test('自动发车 / 读取参数 / Flash 保存命令', async () => {
  const h = harness();
  const {run, S, sent, advance} = h;
  S.connected = true;

  run('setAutoLaunch(true)');
  await advance(20);
  assert.ok(sent.map(b => [...b]).some(b => b[2] === 10 && b[4] === 1));

  sent.length = 0;
  run('readAllParams()');
  await advance(20);
  assert.ok(sent.map(b => [...b]).some(b => b[2] === 12 && b[4] === 0xFF));

  sent.length = 0;
  S.carState = 1;
  run('saveFlash()');
  await advance(20);
  assert.ok(!sent.some(b => b[2] === 13), 'RUN 状态禁止保存');

  S.carState = 0;
  run('saveFlash()');
  await advance(20);
  assert.ok(sent.some(b => b[2] === 13), 'STOP 状态允许保存');
});

test('A9 发车状态映射到面板', () => {
  const h = harness();
  const {run, S, nodes} = h;
  // flags: bit0 预备 + bit1 视觉启用 + bit5 链路在线 = 0x23
  run(`parseFrames(new Uint8Array(${JSON.stringify(frame(0xA9, [0, 4, 0x23, 1, 2, 1]))}))`);
  assert.equal(S.launch.cond, 0);
  assert.equal(S.launch.phase, 4);
  assert.equal(S.launch.element, 1);
  assert.equal(S.launch.confirm, 2);
  run('renderPanel()');
  assert.equal(nodes.get('l-armed').textContent, '已预备');
  assert.equal(nodes.get('l-element').textContent, '环岛');
  assert.equal(nodes.get('l-vision').textContent, '在线');
  assert.equal(nodes.get('l-cond').textContent, '可以发车');
});

test('遥测超时后链路指示变为超时', async () => {
  const h = harness();
  const {run, S, nodes, advance} = h;
  S.connected = true;
  S.lastRxAt = 1000;
  run('renderPanel()');
  assert.equal(nodes.get('link-pill').textContent, '遥测: OK');
  await advance(900);
  run('renderPanel()');
  assert.equal(nodes.get('link-pill').textContent, '遥测: 超时');
});

test('心跳与台架刷新按周期发送', async () => {
  const h = harness();
  const {S, sent, advance} = h;
  S.connected = true;
  await advance(100);
  assert.ok(sent.some(b => b[2] === 5), '应发送 CMD 5 心跳');
});
