/**
 ******************************************************************************
 * @file           : esp32_panel.js
 * @brief          : 给 sim/index.html 挂一个「ESP32 手柄输入」浮层（Web Serial）
 ******************************************************************************
 * 只做三件事，不碰页面已有逻辑：
 *   1. 用 Web Serial 读 ESP32 的 USB 串口（**921600** 8N1，与 ps2_bridge.ino 的 Serial.begin 一致），
 *      按行喂给 esp32_link.js
 *   2. 右摇杆 → CFG.stick.x / y（推右 = +x 前伸、推上 = +y 抬升，与固件 arm_axis_percent 同一套）
 *   3. Start → 回中立位 (221, 80)；其余按键只在浮层里回显
 *
 * 一旦开始驱动就自动打开页面自己的摇杆闭环（stkSetRunning），
 * 因此「限位 / 贴边滑 / 速度上限」全部走仿真页原本那套，和固件同一逻辑。
 *
 * 若浏览器不给 Web Serial（file:// 下常见），在本目录起个静态服务再开：
 *   python -m http.server 8000      →  http://localhost:8000/index.html
 ******************************************************************************
 */
(function () {
  "use strict";

  if (typeof window === "undefined" || !window.Esp32Link) { return; }

  var LINK = window.Esp32Link.create();
  var BAUD = 921600;         // 与 ps2_bridge.ino 的 Serial.begin(921600) 一致；改了固件这里必须同步
  var DEADZONE = 8;          // 原始计数 —— 对齐固件 kArmDeadzone；给页面之前必须把 CFG.stick.deadzone 清零，别切两次
  var NEUTRAL = { x: 221.0, y: 80.0 };  // = 固件 kNeutralPose（工具模型 r=235 环带上）

  /**
   * @brief 取页面的调试钩子
   * @details 页面里的 CFG / stkSetRunning / applyTarget 全在 IIFE 里，外部脚本拿不到；
   *          唯一出口是 window.__sim。拿不到就说明这个 index.html 版本没有钩子。
   */
  function pageApi() {
    return (window.__sim && typeof window.__sim.stick === "object") ? window.__sim : null;
  }

  var port = null;
  var reader = null;
  var running = false;
  var frames = 0;
  var lastFrameMs = 0;
  var lastRate = { t: 0, n: 0, hz: 0 };
  var prevStart = false;
  var states = {};

  /* ---------------- 浮层 ---------------- */

  function el(tag, css, text) {
    var e = document.createElement(tag);
    if (css) { e.style.cssText = css; }
    if (text) { e.textContent = text; }
    return e;
  }

  var box = el("div",
    "position:fixed;right:12px;bottom:12px;z-index:9999;width:250px;" +
    "background:rgba(10,16,24,.94);border:1px solid #1d2b3a;border-radius:8px;" +
    "padding:9px 10px;font:11px/1.55 ui-monospace,Consolas,monospace;color:#9fb3c8;" +
    "box-shadow:0 6px 18px rgba(0,0,0,.45)");
  var head = el("div", "display:flex;align-items:center;gap:6px;margin-bottom:6px");
  var title = el("div", "flex:1;color:#e8eef7;font-weight:600", "ESP32 手柄");
  var btn = el("button",
    "background:#12303a;color:#22d3ee;border:1px solid #1f5b68;border-radius:5px;" +
    "padding:3px 7px;font:11px ui-monospace,monospace;cursor:pointer", "连接");
  head.appendChild(title);
  head.appendChild(btn);

  var status = el("div", "color:#7d93a8;margin-bottom:5px", "未连接");
  var raw = el("div", "color:#8fa7bd;white-space:pre;margin-bottom:4px", "lx —  ly —  rx —  ry —");
  var keys = el("div", "color:#5f768c;white-space:pre", "keys —");
  var hint = el("div", "color:#40566b;margin-top:5px",
    "右摇杆 = 末端速度 · Start = 回中立位");

  box.appendChild(head);
  box.appendChild(status);
  box.appendChild(raw);
  box.appendChild(keys);
  box.appendChild(hint);

  function mount() {
    if (document.body) { document.body.appendChild(box); }
    else { setTimeout(mount, 60); }
  }
  mount();

  /* ---------------- 串口 ---------------- */

  function setStatus(text, color) {
    status.textContent = text;
    status.style.color = color || "#7d93a8";
  }

  async function connect() {
    if (!navigator.serial) {
      setStatus("无 Web Serial：用 Chrome/Edge，或起 http.server", "#f5a524");
      return;
    }
    try {
      port = await navigator.serial.requestPort();
      await port.open({ baudRate: BAUD });
    } catch (e) {
      setStatus("打开失败：" + (e && e.message ? e.message : e), "#f07070");
      port = null;
      return;
    }
    setStatus("已连接 " + BAUD + " · 等待行…", "#22d3ee");
    btn.textContent = "断开";
    readLoop();
  }

  async function disconnect() {
    try {
      if (reader) { await reader.cancel(); }
    } catch (e) { /* 已断 */ }
    try {
      if (port) { await port.close(); }
    } catch (e) { /* 已断 */ }
    reader = null;
    port = null;
    setStatus("已断开", "#7d93a8");
    btn.textContent = "连接";
  }

  async function readLoop() {
    while (port && port.readable) {
      reader = port.readable.getReader();
      try {
        for (;;) {
          var r = await reader.read();
          if (r.done) { break; }
          LINK.feed(r.value);
          drain();
        }
      } catch (e) {
        setStatus("读取出错：" + (e && e.message ? e.message : e), "#f07070");
        break;
      } finally {
        try { reader.releaseLock(); } catch (e) { /* ignore */ }
      }
    }
  }

  /* ---------------- 帧 → 页面 ---------------- */

  function names(pressedList) { return pressedList.length ? pressedList.join(",") : "—"; }

  function drain() {
    var batch = LINK.take();
    if (!batch.length) { return; }
    var f = batch[batch.length - 1];         // 只用最后一帧，不够快就丢中间的
    frames += batch.length;
    lastFrameMs = Date.now();

    var now = lastFrameMs;
    lastRate.n += batch.length;
    if (now - lastRate.t >= 1000) {
      lastRate.hz = lastRate.n * 1000 / (now - lastRate.t);
      lastRate.t = now;
      lastRate.n = 0;
    }

    raw.textContent = "lx " + pad(f.lx) + "  ly " + pad(f.ly) + "  rx " + pad(f.rx) + "  ry " + pad(f.ry);
    var down = [];
    Object.keys(LINK.BIT).forEach(function (k) {
      if (LINK.pressed(f, k)) { down.push(k); }
    });
    keys.textContent = "keys " + names(down) + (f.connected ? "" : "  (断线)");
    var st = LINK.stats();
    setStatus("帧 " + frames + " · 坏行 " + st.bad + " · " + lastRate.hz.toFixed(1) + " Hz",
      f.connected ? "#22d3ee" : "#f5a524");

    if (!f.connected) { return; }

    // 右摇杆 → 末端速度（与固件 arm_axis_percent 的 invert 相反：rx 不取反、ry 取反）
    var api = pageApi();
    if (!api) {
      setStatus("页面没有 __sim 钩子：换新版 sim/index.html", "#f07070");
      return;
    }
    api.cfg().stick.deadzone = 0; // 死区已按原始计数切过，别在页面再切一次
    api.stick.set(LINK.axisPercent(f.rx, false, DEADZONE), LINK.axisPercent(f.ry, true, DEADZONE));
    api.stick.run(true);          // 打开页面自己的摇杆闭环（限位 / 贴边滑 / 速度上限走页面那套）

    // Start 上升沿 → 回中立位
    var startNow = LINK.pressed(f, "Start");
    if (startNow && !prevStart) {
      api.applyTarget(NEUTRAL.x, NEUTRAL.y, 0, 0);
    }
    prevStart = startNow;
  }

  function pad(n) { return (n < 10 ? "  " : n < 100 ? " " : "") + n; }

  /* ---------------- 事件 ---------------- */

  btn.addEventListener("click", function () {
    if (running) { running = false; disconnect(); } else { running = true; connect(); }
  });

  // 超过 300 ms 没有新帧：把摇杆归零，别让臂自己一直跑（只归零一次，恢复后重新武装）
  var silent = false;
  setInterval(function () {
    if (!frames) { return; }
    var stale = Date.now() - lastFrameMs > 300;
    if (stale && !silent) {
      silent = true;
      var api = pageApi();
      if (api) { api.stick.set(0, 0); }
      setStatus("静默 " + Math.round((Date.now() - lastFrameMs) / 100) / 10 + " s · 已归零", "#f5a524");
    } else if (!stale) {
      silent = false;
    }
  }, 120);

  window.Esp32Panel = {
    link: LINK,
    release: function () { return disconnect(); }
  };
})();
