// 55.1 第 5 条自检：空格在任何焦点下都是“停”。
//
// 跑法（arm-control 下）：
//     node tools/s55_1_5_space_selfcheck.mjs
//
// 和 tools/s54_1_1_confirm_selfcheck.mjs 一样：没有无头浏览器，把 web/dialog.js（不 import
// three.js、只碰 DOM 的那一块）拿到 node 里，配最小 DOM 替身 + 记请求的假 fetch。
// “空格 = 停”的判定在 dialog.js 的 spaceMeansStop() 里，app.js 的 keydown 只调它。
// 用例名字带条号：s55_1_5_*。

import fs from 'node:fs';
import path from 'node:path';

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), '..');
const APP = path.join(ROOT, 'web', 'app.js');
const DIALOG = path.join(ROOT, 'web', 'dialog.js');

const fails = [];
function check(name, ok, detail = '') {
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? `  — ${detail}` : ''}`);
  if (!ok) fails.push(name);
}

// ---------------------------------------------------------------- 最小 DOM（带焦点）
class El {
  constructor(tag) {
    this.tag = tag;
    this.tagName = String(tag).toUpperCase();     // 真 DOM 是大写的 tagName
    this.children = [];
    this.parent = null;
    this.id = '';
    this.className = '';
    this.style = {};
    this.textContent = '';
    this.value = '';
    this.type = '';
    this._html = '';
    this.listeners = {};
  }
  appendChild(c) { this.children.push(c); c.parent = this; return c; }
  remove() {
    if (this.id) delete doc._byId[this.id];
    if (this.parent) {
      this.parent.children = this.parent.children.filter((x) => x !== this);
      this.parent = null;
    }
  }
  set innerHTML(v) { this._html = v; if (v === '') this.children = []; }
  get innerHTML() { return this._html; }
  addEventListener(t, f) { (this.listeners[t] = this.listeners[t] || []).push(f); }
  click() { (this.listeners.click || []).forEach((f) => f({})); }
  focus() { doc.activeElement = this; }
}

const doc = {
  _byId: {},
  activeElement: null,
  body: new El('body'),
  getElementById(id) { return this._byId[id] || null; },
  createElement(tag) { return new El(tag); },
};
doc.body.appendChild = function (c) {
  this.children.push(c);
  c.parent = this;
  if (c.id) doc._byId[c.id] = c;
  return c;
};

globalThis.document = doc;
globalThis.window = globalThis;
globalThis.console = console;

function walk(el, out = []) {
  out.push(el);
  (el.children || []).forEach((c) => walk(c, out));
  return out;
}
function btn(box, label) {
  return walk(box).find((e) => e.tag === 'button' && e.textContent === label);
}
function input(box) {
  return walk(box).find((e) => e.tag === 'input');
}

// 假 fetch：记录每一条请求
const requests = [];
globalThis.fetch = (url, opts) => {
  requests.push({ url, body: opts && opts.body });
  return Promise.resolve({ ok: true, json: () => Promise.resolve({ ok: true }) });
};

// 一个键盘事件：preventDefault / stopImmediatePropagation 记下来
function key(code, extra = {}) {
  const ev = { code, key: code === 'Space' ? ' ' : code, prevented: false, stopped: false, ...extra };
  ev.preventDefault = () => { ev.prevented = true; };
  ev.stopImmediatePropagation = () => { ev.stopped = true; };
  return ev;
}
const tick = (ms = 20) => new Promise((r) => setTimeout(r, ms));

const D = await import(DIALOG);

// ---------------------------------------------------------------- 用例
{
  // s55_1_5_no_autofocus：确认框弹出来不自动把焦点给“确定”
  requests.length = 0;
  const p = D.nonBlockingConfirm('测试：不自动聚焦');
  await tick();
  const box = doc.getElementById('nb-confirm');
  const okBtn = btn(box, '确定');
  check('s55_1_5_no_autofocus 确认框弹出来时焦点不在“确定”上',
    !!okBtn && doc.activeElement !== okBtn, `焦点=${doc.activeElement && doc.activeElement.tag}`);
  // 用户用鼠标点了“确定”以后（焦点落在它上面）再按空格，也不该把框再确认一次
  okBtn.click();
  await p;
}

{
  // s55_1_5_space_on_ok：PC 点名的那条——确认框开着、焦点在“确定”上按空格
  //   → 发了停、框按取消、确认以后才发的那条请求没发
  requests.length = 0;
  let stops = 0;
  let after = 'not-run';
  const doStop = () => { stops += 1; requests.push({ url: '/api/stop（按停）' }); };
  (async () => {
    if (!await D.nonBlockingConfirm('确认以中点设零？')) return;
    after = 'ran';
    await fetch('/api/calib/m47/set_zero_midpoint', { body: '{}' });   // 确认以后才会发的请求
  })();
  await tick();
  const box = doc.getElementById('nb-confirm');
  const okBtn = btn(box, '确定');
  okBtn.focus();                                   // 焦点在“确定”上
  const handled = D.spaceMeansStop(key('Space'), doStop);
  await tick(40);
  const confirmReq = requests.filter((r) => String(r.url).includes('set_zero_midpoint'));
  check('s55_1_5_space_on_ok 确认框开着、焦点在“确定”上按空格 → 发了停、框按取消、确认的请求没发',
    handled === true && stops === 1 && after === 'not-run' && confirmReq.length === 0
    && doc.getElementById('nb-confirm') === null,
    `停=${stops} 后续=${after} 确认请求=${confirmReq.length} 框还在=${!!doc.getElementById('nb-confirm')}`);
}

{
  // s55_1_5_space_on_ok_twice：框已经取消以后再按空格，还是“停”（不会多停一次）
  let stops = 0;
  D.nonBlockingConfirm('再来一个');
  await tick();
  D.spaceMeansStop(key('Space'), () => { stops += 1; });
  D.spaceMeansStop(key('Space'), () => { stops += 1; });
  check('s55_1_5_space_twice 框取消以后再按空格只发一次停（第二次是新的按键，各停各的）',
    stops === 2 && doc.getElementById('nb-confirm') === null, `停=${stops}`);
}

{
  // s55_1_5_space_on_button：没有确认框、焦点在鼠标点过的按钮上 → 停，而且不让浏览器点那个按钮
  const b = doc.createElement('button');
  b.className = 'btn';
  let clicked = 0;
  b.addEventListener('click', () => { clicked += 1; });
  doc.body.appendChild(b);
  b.click();                                       // 鼠标点过一次
  b.focus();                                       // 一直带着焦点
  let stops = 0;
  const ev = key('Space');
  const handled = D.spaceMeansStop(ev, () => { stops += 1; });
  check('s55_1_5_space_on_button 焦点在点过的按钮上按空格 → 停 + preventDefault（按钮不会再被点一次）',
    handled && stops === 1 && ev.prevented && clicked === 1, `停=${stops} prevented=${ev.prevented} 按钮点击=${clicked}`);
}

{
  // s55_1_5_space_in_input：在输入框里打字，空格还是空格
  const inp = doc.createElement('input');
  doc.body.appendChild(inp);
  inp.focus();
  let stops = 0;
  const ev = key('Space');
  const handled = D.spaceMeansStop(ev, () => { stops += 1; });
  check('s55_1_5_space_in_input 焦点在输入框里按空格 → 不停、不拦（正常打字）',
    handled === false && stops === 0 && !ev.prevented, `停=${stops} prevented=${ev.prevented}`);
  inp.value = 'a';
}

{
  // s55_1_5_space_in_prompt：输入框（nbPrompt）开着时按空格 = 打字，框不会被取消
  const p = D.nbPrompt('标记原因：', '');
  await tick();
  const box = doc.getElementById('nb-confirm');
  input(box).focus();
  let stops = 0;
  const handled = D.spaceMeansStop(key('Space'), () => { stops += 1; });
  check('s55_1_5_space_in_prompt 输入框开着时按空格 = 打字（不停、框还在）',
    handled === false && stops === 0 && doc.getElementById('nb-confirm') === box, `停=${stops}`);
  box && D.NB_STATE.cur && D.NB_STATE.cur.close(false);
  await p;
}

{
  // s55_1_5_other_keys：别的键不当成停
  const b = doc.createElement('button');
  doc.body.appendChild(b);
  b.focus();
  let stops = 0;
  const handledM = D.spaceMeansStop(key('KeyM'), () => { stops += 1; });
  const handledE = D.spaceMeansStop(key('Enter'), () => { stops += 1; });
  check('s55_1_5_other_keys M / Enter 不是停（Enter 点按钮照旧）', !handledM && !handledE && stops === 0, `停=${stops}`);
}

{
  // s55_1_5_wired：app.js 的 keydown 确实只走 spaceMeansStop（接线检查；逻辑在上面的用例里）
  const src = fs.readFileSync(APP, 'utf8').split('\n');
  const calls = src.filter((ln) => /^\s*spaceMeansStop\(e, doStop\);/.test(ln));
  const oldReturn = src.filter((ln) => /\['INPUT', 'TEXTAREA', 'SELECT', 'BUTTON'\]/.test(ln));
  const importsIt = src.some((ln) => /^import .*spaceMeansStop.* from '\.\/dialog\.js'/.test(ln));
  check('s55_1_5_wired app.js 的 keydown 调 spaceMeansStop(e, doStop)、旧的“焦点在按钮上就 return”没有了',
    calls.length === 1 && oldReturn.length === 0 && importsIt,
    `调用=${calls.length} 旧写法=${oldReturn.length} import=${importsIt}`);
}

{
  // ---- 56.2 第 1 条：只有“打字的输入框”里空格不算停 ----
  const mk = (tag, attrs = {}) => { const x = doc.createElement(tag); Object.assign(x, attrs); doc.body.appendChild(x); return x; };
  const stopCount = () => { let n = 0; return { run: () => { n += 1; }, get: () => n }; };
  const press = (el) => { el.focus(); const sc = stopCount(); const ev = key('Space'); const handled = D.spaceMeansStop(ev, sc.run); return { handled, stops: sc.get(), prevented: ev.prevented }; };

  // 勾选框：停，勾不变
  {
    const cb = mk('input', { type: 'checkbox' });
    cb.checked = false;
    const r = press(cb);
    // 真浏览器里空格的默认动作是切换勾；preventDefault 了就不切（DOM 替身不会自己切，只核拦了）
    check('s56_2_1_space_on_checkbox 焦点在勾选框上按空格 → 停 + preventDefault（勾不变）',
      r.handled && r.stops === 1 && r.prevented && cb.checked === false,
      `停=${r.stops} prevented=${r.prevented} 勾=${cb.checked}`);
  }
  // 下拉框：停，不展开
  {
    const se = mk('select');
    se.appendChild(doc.createElement('option'));
    const r = press(se);
    check('s56_2_1_space_on_select 焦点在下拉框上按空格 → 停 + preventDefault（下拉框不展开）',
      r.handled && r.stops === 1 && r.prevented, `停=${r.stops} prevented=${r.prevented}`);
  }
  // 单选、滑块、按钮：都是停
  {
    const rs = [press(mk('input', { type: 'radio' })), press(mk('input', { type: 'range' })), press(mk('button'))];
    check('s56_2_1_space_on_radio_range_button 焦点在单选 / 滑块 / 按钮上按空格 → 都是停',
      rs.every((r) => r.handled && r.stops === 1 && r.prevented), rs.map((r) => `${r.stops}/${r.prevented}`).join(' '));
  }
  // 数字、文字输入框：不停
  {
    const num = mk('input', { type: 'number' }); num.value = '12';
    const txt = mk('input'); txt.value = 'ab';
    const ta = mk('textarea');
    const r1 = press(num), r2 = press(txt), r3 = press(ta);
    check('s56_2_1_space_in_number_input 焦点在数字 / 文字输入框、文本域里按空格 → 不停、不拦（打字）',
      !r1.handled && r1.stops === 0 && !r1.prevented && !r2.handled && !r3.handled,
      `数字 停=${r1.stops} 文字 停=${r2.stops} 文本域 停=${r3.stops}`);
  }
  // 日期 / 取色这类不是打字的 INPUT：停
  {
    const d = press(mk('input', { type: 'date' }));
    const c = press(mk('input', { type: 'color' }));
    check('s56_2_1_space_on_date_color 日期 / 取色框上按空格 → 停（不是打字的地方）',
      d.handled && d.stops === 1 && c.handled && c.stops === 1, `日期 停=${d.stops} 取色 停=${c.stops}`);
  }
  // contenteditable：打字的地方，不停
  {
    const ce = mk('div');
    Object.defineProperty(ce, 'isContentEditable', { value: true });
    const r = press(ce);
    check('s56_2_1_space_in_contenteditable 焦点在 contenteditable 里按空格 → 不停（打字）',
      !r.handled && r.stops === 0, `停=${r.stops}`);
  }
  // keyup 那一道和 keydown 用同一个判法
  {
    const src = fs.readFileSync(APP, 'utf8');
    const up = src.slice(src.indexOf("window.addEventListener('keyup'"), src.indexOf("window.addEventListener('keyup'") + 420);
    check('s56_2_1_keyup_same_rule app.js 的 keyup 那一道用 isTypingTarget()（和 keydown 同一个判法），不再放过 SELECT',
      /isTypingTarget\(document\.activeElement\)/.test(up) && !/SELECT/.test(up), up.replace(/\s+/g, ' ').slice(0, 90));
  }
  // 确认框开着、焦点在勾选框上：停 + 取消
  {
    let after = 'not-run';
    (async () => { if (!await D.nonBlockingConfirm('确认？')) return; after = 'ran'; })();
    await tick();
    const cb = doc.createElement('input'); cb.type = 'checkbox'; doc.body.appendChild(cb);
    const r = press(cb);
    await tick(30);
    check('s56_2_1_space_checkbox_with_dialog 确认框开着、焦点在勾选框上按空格 → 停 + 框按取消',
      r.handled && r.stops === 1 && after === 'not-run' && !doc.getElementById('nb-confirm'), `停=${r.stops} 后续=${after}`);
  }
}


console.log(`\n结果：${fails.length === 0 ? '过（0 条没过）' : `不过（${fails.length} 条没过）`}`);
fails.forEach((f) => console.log('  没过： ' + f));
process.exit(fails.length === 0 ? 0 : 1);
