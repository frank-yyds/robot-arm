// 54.1 第 1 条自检：网页的确认框必须真的等用户点，点“取消”以后执行器一条请求都收不到。
//
// 跑法（arm-control 下）：
//     node tools/s54_1_1_confirm_selfcheck.mjs
//
// 这台机器上没有无头浏览器，所以把 web/dialog.js（不 import three.js、只碰 DOM 的那一块）
// 单独拿到 node 里跑，配一个最小的 DOM 替身 + 一个把 fetch 记下来的假 fetch。
// 用例名字带条号（54.6 第 1 条）：s54_1_1_*。

import fs from 'node:fs';
import path from 'node:path';

// tools/ 的上一级就是 arm-control（web/ 在它下面）
const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), '..');
const APP = path.join(ROOT, 'web', 'app.js');
const DIALOG = path.join(ROOT, 'web', 'dialog.js');

const fails = [];
function check(name, ok, detail = '') {
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? `  — ${detail}` : ''}`);
  if (!ok) fails.push(name);
}

// ---------------------------------------------------------------- 最小 DOM
class El {
  constructor(tag) {
    this.tag = tag;
    this.children = [];
    this.parent = null;
    this.id = '';
    this.className = '';
    this.style = {};
    this.dataset = {};
    this.textContent = '';
    this.value = '';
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
  focus() {}
}

const doc = {
  _byId: {},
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

// 递归找按钮/输入框（dialog.js 的结构：box > [msg, row]，row > [取消, 确定]）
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

const D = await import(DIALOG);

// ---------------------------------------------------------------- 用例
{
  // s54_1_1_resolve_pending：await 之前不会往下走
  requests.length = 0;
  const order = [];
  const p = D.nonBlockingConfirm('测试一');
  order.push('called');
  await new Promise((r) => setTimeout(r, 30));
  order.push('after-tick');
  const box = doc.getElementById('nb-confirm');
  check('s54_1_1_resolve_pending 框弹出来以后 await 还挂着（没有自动放行）',
    order.join(',') === 'called,after-tick', `order=${order.join(',')}`);
  btn(box, '确定').click();
  const r = await p;
  check('s54_1_1_resolve_true 点“确定” resolve(true)', r === true, `resolve=${r}`);
}

{
  // s54_1_1_cancel_false + 取消以后一条请求都没有
  requests.length = 0;
  let after = 'not-run';
  (async () => {
    if (!await D.nonBlockingConfirm('测试二')) return;
    after = 'ran';
  })();
  await new Promise((r) => setTimeout(r, 30));
  const box = doc.getElementById('nb-confirm');
  btn(box, '取消').click();
  await new Promise((r) => setTimeout(r, 30));
  check('s54_1_1_cancel_false 点“取消” resolve(false)、后面的请求不发',
    after === 'not-run' && requests.length === 0,
    `after=${after} 请求数=${requests.length}`);
}

{
  // s54_1_1_callback：老的 callback 写法也拿到 ok（contextmenu 那种）
  const got = [];
  const p = D.nonBlockingConfirm('测试三', (ok) => got.push(ok));
  const box = doc.getElementById('nb-confirm');
  btn(box, '确定').click();
  const r = await p;
  check('s54_1_1_callback 回调拿到 ok，和 resolve 一致',
    got.length === 1 && got[0] === true && r === true && got[0] === r, `cb=${got} resolve=${r}`);
}

{
  // s54_1_1_single_box：新框来的时候旧框按取消
  const pOld = D.nonBlockingConfirm('旧');
  const pNew = D.nonBlockingConfirm('新');
  const oldVal = await pOld;
  const box = doc.getElementById('nb-confirm');
  const stillOpen = !!box;
  btn(box, '确定').click();
  const newVal = await pNew;
  check('s54_1_1_single_box 新框顶掉旧框，旧框按取消、新框仍要人点',
    oldVal === false && stillOpen && newVal === true,
    `旧=${oldVal} 新框在=${stillOpen} 新=${newVal}`);
}

{
  // s54_1_1_prompt：输入框给文字，取消给 null
  const p = D.nbPrompt('输入', 'x');
  const box = doc.getElementById('nb-confirm');
  const inp = input(box);
  inp.value = 'abc';
  btn(box, '确定').click();
  const v1 = await p;
  const p2 = D.nbPrompt('再输入', 'y');
  btn(doc.getElementById('nb-confirm'), '取消').click();
  const v2 = await p2;
  check('s54_1_1_prompt nbPrompt 确定给文字、取消给 null',
    v1 === 'abc' && v2 === null, `确定=${v1} 取消=${v2}`);
}

{
  // s54_1_1_no_double_resolve：点两次“确定”只 resolve 一次
  let n = 0;
  const p = D.nonBlockingConfirm('测试四');
  p.then(() => { n += 1; });
  const box = doc.getElementById('nb-confirm');
  const okBtn = btn(box, '确定');
  okBtn.click();
  okBtn.click();
  await p;
  await new Promise((r) => setTimeout(r, 20));
  check('s54_1_1_no_double_resolve 连点两次只结算一次', n === 1, `结算次数=${n}`);
}

// ---------------------------------------------------------------- app.js 的用法
{
  // s54_1_1_every_confirm_awaited：39 处确认框都真的 await 了（没有漏的 callback 写法）
  const src = fs.readFileSync(APP, 'utf8');
  const lines = src.split('\n');
  const bare = lines.filter((ln) => {
    const t = ln.trim();
    if (t.startsWith('//')) return false;
    return /(?<!\.\w*)nonBlockingConfirm\(/.test(ln)
      && !/await nonBlockingConfirm\(/.test(ln)
      && !/function nonBlockingConfirm/.test(ln)
      && !/import .*nonBlockingConfirm/.test(ln);
  });
  check('s54_1_1_every_confirm_awaited 网页里每个确认框都 await（或明确的 callback 写法）',
    bare.length === 0, bare.length ? `漏的：${bare.slice(0, 3).join(' | ')}` : '0 处漏');
}

{
  // s54_1_1_no_native_modal：没有原生 alert/prompt/confirm
  const src = fs.readFileSync(APP, 'utf8');
  const bad = src.split('\n').filter((ln) => {
    const t = ln.trim();
    if (t.startsWith('//')) return false;
    return /(?<![.\w])(alert|prompt|confirm)\(/.test(ln)
      && !/nbAlert\(|nbPrompt\(|nonBlockingConfirm\(/.test(ln);
  });
  check('s54_1_1_no_native_modal 没有原生 alert() / prompt() / confirm()',
    bad.length === 0, bad.length ? `还剩：${bad.slice(0, 3).join(' | ')}` : '0 处');
}

{
  // s54_1_1_dialog_module：dialog.js 不依赖 three.js（能在 node 里单独跑）
  const src = fs.readFileSync(DIALOG, 'utf8');
  check('s54_1_1_dialog_module web/dialog.js 没有 import three / app.js 的全局',
    !/^import /m.test(src) && !/THREE\./.test(src), '没有 import');
}

console.log(`\n结果：${fails.length === 0 ? '过（0 条没过）' : `不过（${fails.length} 条没过）`}`);
fails.forEach((f) => console.log('  没过： ' + f));
process.exit(fails.length === 0 ? 0 : 1);
