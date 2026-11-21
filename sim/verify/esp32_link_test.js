/**
 ******************************************************************************
 * @file           : esp32_link_test.js
 * @brief          : sim/esp32_link.js 的解包用例（node 直跑，无需浏览器）
 ******************************************************************************
 * 用法：node sim/verify/esp32_link_test.js
 *
 * 断言：
 *   L1 [beat] 行的四个摇杆与按键位解对（btn 低有效 → 取反）
 *   L2 固件 PS2 行（keys 已取反）解对
 *   L3 垃圾行 / 短行返回 null，并计入 bad
 *   L4 跨包断行：一帧被拆成两次 feed，仍能拼出一帧
 *   L5 摇杆换算与固件 axis() 同一套（半轴归一化 + 死区 + invert）
 *   L6 断线帧（conn=0）connected=false
 ******************************************************************************
 */
"use strict";

const Link = require("../esp32_link.js");

let failed = 0;
function check(ok, name, detail) {
  if (!ok) { failed++; }
  console.log((ok ? "  PASS  " : "  FAIL  ") + name + (detail ? "        " + detail : ""));
}

/* L1 [beat] 行 */
{
  const line = "[beat] conn=1 tx0=0xFF dpad=0 btn=FF3F lx=128 ly=000 rx=200 ry=020";
  const f = Link.parseLine(line);
  const ok = f && f.connected && f.src === "beat" &&
    f.lx === 128 && f.ly === 0 && f.rx === 200 && f.ry === 20 &&
    f.buttons === 0x00C0;                       // ~0xFF3F & 0xFFFF
  check(ok, "L1 [beat] 解出四轴 + 按键（低有效取反）",
    f ? "buttons=0x" + f.buttons.toString(16).toUpperCase() + " lx=" + f.lx + " ry=" + f.ry : "null");
  check(Link.pressed(f, "Down") && Link.pressed(f, "Left") && !Link.pressed(f, "Start"),
    "L1b 位序与 Ps2Button 一致（Down=6 / Left=7 / Start=3）");
}

/* L2 固件 PS2 行（keys 已经取反） */
{
  const line = "PS2 online=1 mode=73 keys=00C0 LX=128 LY=000 RX=200 RY=020 M=100,100,100,100 STOP=0";
  const f = Link.parseLine(line);
  const ok = f && f.connected && f.src === "ps2" && f.buttons === 0x00C0 &&
    f.rx === 200 && f.ry === 20;
  check(ok, "L2 固件 PS2 行解对（keys 直接当按下位图）",
    f ? "buttons=0x" + f.buttons.toString(16).toUpperCase() : "null");
}

/* L3 垃圾行 */
{
  const dec = Link.create();
  dec.feed("hello world\n###\n[beat] conn=1 tx0=0xFF dpad=0 btn=FFFF lx=128 ly=128 rx=128 ry=128\n");
  const st = dec.stats();
  const frames = dec.take();
  check(st.lines === 3 && frames.length === 1 && st.bad === 2,
    "L3 垃圾行计入 bad、不影响好行", "lines=" + st.lines + " frames=" + frames.length + " bad=" + st.bad);
}

/* L4 跨包断行 */
{
  const dec = Link.create();
  dec.feed("[beat] conn=1 tx0=0xFF dpad=0 btn=");
  const half = dec.take();
  dec.feed("FFFF lx=030 ly=200 rx=128 ry=128\n");
  const rest = dec.take();
  check(half.length === 0 && rest.length === 1 && rest[0].lx === 30 && rest[0].ly === 200,
    "L4 断成两半仍能拼成整帧", "half=" + half.length + " rest=" + rest.length);
}

/* L5 摇杆换算 == 固件 axis() */
{
  const a = Link.axisPercent;
  const cases = [
    [0, true, 16, 100, "推上(0x00)+invert → +100"],
    [255, true, 16, -100, "推下(0xFF)+invert → -100"],
    [0, false, 16, -100, "推左(0x00) → -100"],
    [255, false, 16, 100, "推右(0xFF) → +100"],
    [128, false, 16, 0, "中位 → 0"],
    [138, false, 16, 0, "死区内（138−128=10 < 16）→ 0"],
    [150, false, 16, 5, "死区外一点 → +5（整数截断，同固件）"]
  ];
  let ok = true, detail = [];
  cases.forEach(function (c) {
    const got = a(c[0], c[1], c[2]);
    if (Math.abs(got - c[3]) > 1e-9) { ok = false; }
    detail.push(c[0] + "→" + got.toFixed(0));
  });
  check(ok, "L5 摇杆换算与固件 axis() 一致（含死区/半轴归一化）", detail.join(" "));
}

/* L6 断线 */
{
  const line = "[beat] conn=0 tx0=0x00 dpad=0 btn=FFFF lx=128 ly=128 rx=128 ry=128";
  const f = Link.parseLine(line);
  check(f && f.connected === false && f.buttons === 0,
    "L6 conn=0 → connected=false、无按键");
}

console.log(failed === 0 ? "\nPASS（6 组）" : "\nFAIL（" + failed + " 项）");
process.exit(failed === 0 ? 0 : 1);
