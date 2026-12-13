// 54.1 第 1 条：不阻塞的确认框 / 提示 / 输入。
//
// 抽成独立模块（不 import three.js、不碰 app.js 的全局状态），这样：
//   * app.js 里所有 `if (!await nonBlockingConfirm(...)) return;` 都是真的等用户点；
//   * 自检能在 node 里用最小的 DOM 替身单独测（tools/s54_1_1_confirm_selfcheck.mjs）。
//
// 语义：
//   * 点“确定” resolve(true)，点“取消” resolve(false)；resolve 之前调用方不会往下走；
//   * 同一时刻只有一个框：新框来的时候，旧框按“取消”处理；
//   * 回调 cb(ok) 在 resolve 之前调用（兼容老的 callback 写法）。

export const NB_STATE = { cur: null };

export function nonBlockingConfirm(text, cb) {
  // 54.1 第 1 条：返回 Promise——点“确定”才 resolve(true)、点“取消”resolve(false)；
  // resolve 之前调用方的 `if (!await ...) return;` 一定停在那里，请求不会先发出去。
  // 同一时刻只有一个框：新框来的时候，旧框按“取消”处理。
  return new Promise((resolve) => {
    if (NB_STATE.cur) NB_STATE.cur.close(false);
    let box = document.getElementById('nb-confirm');
    if (!box) {
      box = document.createElement('div');
      box.id = 'nb-confirm';
      box.style.cssText = 'position:fixed;right:16px;bottom:16px;z-index:9999;max-width:420px;'
        + 'background:#0f1a24;border:1px solid #4da3ff;border-radius:8px;padding:10px 12px;'
        + 'color:#cfe0f0;font-size:13px;box-shadow:0 4px 18px rgba(0,0,0,.45);white-space:pre-wrap';
      document.body.appendChild(box);
    }
    box.innerHTML = '';
    const msg = document.createElement('div');
    msg.textContent = text;
    const row = document.createElement('div');
    row.style.cssText = 'margin-top:8px;display:flex;gap:8px;justify-content:flex-end';
    let settled = false;
    const close = (ok) => {
      if (settled) return;
      settled = true;
      NB_STATE.cur = null;
      box.remove();
      try { if (cb) cb(ok); } catch (e) { console.error(e); }
      resolve(ok);
    };
    NB_STATE.cur = { close };
    const ok = document.createElement('button');
    ok.textContent = '确定';
    ok.className = 'btn primary';
    ok.addEventListener('click', () => close(true));
    const no = document.createElement('button');
    no.textContent = '取消';
    no.className = 'btn';
    no.addEventListener('click', () => close(false));
    row.appendChild(no);
    row.appendChild(ok);
    box.appendChild(msg);
    box.appendChild(row);
    // 55.1 第 5 条：不自动把焦点给“确定”（原来 ok.focus()，用户想按停、一按空格就确认了）
  });
}

// 55.1 第 5 条 + 56.2 第 1 条：空格在任何焦点下都是“停”，**只有在打字的输入框里**不算。
//   * 打字的输入框 = 文字 / 数字这类 INPUT、TEXTAREA、contenteditable；
//   * 勾选框、单选、滑块、下拉框、按钮上按空格都是停，preventDefault
//     （勾不变、下拉框不展开、按钮不被再点一次——鼠标点过的控件会一直带着焦点）；
//   * 确认框开着时按空格 = 停 + 这个框按“取消”（等确认的那个请求不会发出去）；
//   * 返回 true 表示这次按键已经当成“停”处理了。
const TYPING_INPUT_TYPES = new Set(['text', 'search', 'url', 'tel', 'email', 'password', 'number']);

// 这个元素是不是“正在打字的地方”（空格要留给打字）。导出给 keyup 那一道用同一个判法。
export function isTypingTarget(el) {
  if (!el || !el.tagName) return false;
  const t = String(el.tagName).toUpperCase();
  if (t === 'TEXTAREA') return true;
  if (t === 'INPUT') return TYPING_INPUT_TYPES.has(String(el.type || 'text').toLowerCase());
  // contenteditable（富文本框）：元素自己或者祖先标了 contenteditable
  try {
    if (el.isContentEditable) return true;
  } catch (err) { /* 旧的 DOM 替身没有这个属性 */ }
  return false;
}

export function spaceMeansStop(e, doStop) {
  if (!e || e.code !== 'Space') return false;
  if (e.isComposing || e.ctrlKey || e.metaKey || e.altKey) return false;
  if (isTypingTarget(document.activeElement)) return false;
  e.preventDefault();
  if (e.stopImmediatePropagation) e.stopImmediatePropagation();
  if (NB_STATE.cur) NB_STATE.cur.close(false);
  doStop();
  return true;
}

// 54.1 第 1 条：alert / prompt 同样不能卡心跳，换成同一个不阻塞的框。
export function nbAlert(text) {
  return nonBlockingConfirm(String(text), null);
}

export function nbPrompt(text, dflt = '') {
  // 返回 Promise<string|null>：确定给输入框里的文字，取消给 null。仍是同一个不阻塞的框。
  return new Promise((resolve) => {
    if (NB_STATE.cur) NB_STATE.cur.close(false);
    let box = document.getElementById('nb-confirm');
    if (!box) {
      box = document.createElement('div');
      box.id = 'nb-confirm';
      box.style.cssText = 'position:fixed;right:16px;bottom:16px;z-index:9999;max-width:420px;'
        + 'background:#0f1a24;border:1px solid #4da3ff;border-radius:8px;padding:10px 12px;'
        + 'color:#cfe0f0;font-size:13px;box-shadow:0 4px 18px rgba(0,0,0,.45);white-space:pre-wrap';
      document.body.appendChild(box);
    }
    box.innerHTML = '';
    const msg = document.createElement('div');
    msg.textContent = text;
    const inp = document.createElement('input');
    inp.value = dflt;
    inp.style.cssText = 'margin-top:8px;width:100%;padding:4px 6px;border-radius:6px;'
      + 'background:#0b1219;color:#cfe0f0;border:1px solid #27384a';
    const row = document.createElement('div');
    row.style.cssText = 'margin-top:8px;display:flex;gap:8px;justify-content:flex-end';
    let settled = false;
    const close = (ok) => {
      if (settled) return;
      settled = true;
      NB_STATE.cur = null;
      box.remove();
      resolve(ok ? inp.value : null);
    };
    NB_STATE.cur = { close };
    const ok = document.createElement('button');
    ok.textContent = '确定';
    ok.className = 'btn primary';
    ok.addEventListener('click', () => close(true));
    const no = document.createElement('button');
    no.textContent = '取消';
    no.className = 'btn';
    no.addEventListener('click', () => close(false));
    inp.addEventListener('keydown', (e) => { if (e.key === 'Enter') close(true); });
    row.appendChild(no);
    row.appendChild(ok);
    box.appendChild(msg);
    box.appendChild(inp);
    box.appendChild(row);
    inp.focus();
  });
}
