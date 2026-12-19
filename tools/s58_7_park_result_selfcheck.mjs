// 58.1 第 7 条自检：网页“可以直接使能 / 要断电”的提示读的是 s.park.park_result。
//
// 跑法（arm-control 下）：
//     node tools/s58_7_park_result_selfcheck.mjs
//
// 这台机器上没有无头浏览器，app.js 又 import 了 three.js，所以和 s55_1_5 一样：
// 把 app.js 里算 parkedOnly / stopNotParked 的那几行**原文**切出来，在 node 里对着
// 三种 state 真跑一遍（不改那几行、不抄一份逻辑）。用例名字带条号：s58_7_*。

import fs from 'node:fs';
import path from 'node:path';

const ROOT = path.resolve(path.dirname(new URL(import.meta.url).pathname), '..');
const APP = path.join(ROOT, 'web', 'app.js');

const fails = [];
function check(name, ok, detail = '') {
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${name}${detail ? `  — ${detail}` : ''}`);
  if (!ok) fails.push(name);
}

const lines = fs.readFileSync(APP, 'utf8').split('\n');
const pick = (re) => lines.find((l) => re.test(l));
const lLat = pick(/^\s*const latS = s\.disabled_latch \|\| \{\};/);
const lPr = pick(/^\s*const parkResult = .*s\.park\b.*park_result/);
const lParked = pick(/^\s*const parkedOnly = .*parkResult === 'parked';/);
const lNot = pick(/^\s*const stopNotParked = .*parkResult !== 'parked';/);
check('s58_7_reads_park_field app.js 从 s.park.park_result 取停机结果，不再读 s.park_result',
  !!(lLat && lPr && lParked && lNot) && !/s\.park_result\b/.test(lines.slice(1130, 1150).join('\n')),
  `${lPr && lPr.trim()}`);

if (lLat && lPr && lParked && lNot) {
  const decide = new Function('s', [lLat, lPr, lParked, lNot,
    'return { parkedOnly, stopNotParked };'].join('\n'));
  const lat = { park_stop: true, disabled_latch: false };
  const a = decide({ disabled_latch: lat, park: { park_result: 'parked' } });
  check('s58_7_normal_park_shows_direct_enable mock 正常停机走完（park_result=parked）→ 显示“可以直接使能”、不说断电',
    a.parkedOnly === true && a.stopNotParked === false, JSON.stringify(a));
  const b = decide({ disabled_latch: lat, park: { park_result: 'catch_failed' } });
  check('s58_7_catch_failed_no_direct_enable catch_failed → 不显示“可以直接使能”',
    b.parkedOnly === false && b.stopNotParked === true, JSON.stringify(b));
  const c = decide({ disabled_latch: lat, park: { park_result: 'disable_failed' } });
  check('s58_7_disable_failed_no_direct_enable disable_failed / 就地失能（dropped_onto_shelf）→ 不显示',
    c.parkedOnly === false && c.stopNotParked === true
    && decide({ disabled_latch: lat, park: { park_result: 'dropped_onto_shelf' } }).parkedOnly === false,
    JSON.stringify(c));
  const d = decide({ disabled_latch: { park_stop: true, disabled_latch: true }, park: { park_result: 'parked' } });
  check('s58_7_latch_wins 对照：有真锁存时即使是 parked 也不说“可以直接使能”',
    d.parkedOnly === false, JSON.stringify(d));
}

console.log(fails.length ? `\n结果：${fails.length} 条没过` : '\n结果：过（0 条没过）');
for (const f of fails) console.log('  没过：' + f);
process.exit(fails.length ? 1 : 0);
