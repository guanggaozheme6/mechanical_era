/**
 ******************************************************************************
 * @file           : esp32_link.js
 * @brief          : ESP32 串口行解码（sim 层，零 DOM 依赖）
 ******************************************************************************
 * 目的：把 ESP32 打印到 USB 串口的一行文本，解成和固件 Ps2Frame 同构的对象，
 *       让仿真页可以用**同一套控制逻辑**（右摇杆 → 末端速度 → 限位 → 贴边滑）。
 *
 * 支持两种行格式（两种都在本工程里出现过）：
 *   ① ps2_bridge.ino 的心跳
 *      [beat] conn=1 tx0=0xFF dpad=0 btn=FF3F lx=128 ly=000 rx=200 ry=020
 *      —— btn 是写进 PS2 报文第 3/4 字节的**原始位图，低有效**（0 = 按下）
 *   ② 固件 report_status 的格式（现在固件已删串口，留着兼容别的工具）
 *      PS2 online=1 mode=73 keys=00C0 LX=128 LY=000 RX=200 RY=020 ...
 *      —— keys 已经取反过一次，**1 = 按下**
 *
 * 用法（浏览器）：
 *   const link = Esp32Link.create();
 *   link.feed(bytesOrString);          // 随便喂，内部按行切
 *   link.take();                       // 取走这一批解出来的帧
 *   link.stats();                      // {lines, frames, bad, bytes}
 ******************************************************************************
 */
(function (root) {
  "use strict";

  /** @brief 按键位序（与 Device/inc/ps2_protocol.hpp 的 Ps2Button 一致） */
  var BIT = {
    Select: 0, L3: 1, R3: 2, Start: 3, Up: 4, Right: 5, Down: 6, Left: 7,
    L2: 8, R2: 9, L1: 10, R1: 11, Triangle: 12, Circle: 13, Cross: 14, Square: 15
  };

  function pick(re, line, hex) {
    var m = re.exec(line);
    return m ? parseInt(m[1], hex ? 16 : 10) : null;
  }

  /**
   * @brief 组装一帧
   * @param {boolean} connected 在线
   * @param {number} buttons 已归一化成「1 = 按下」的位图
   * @param {number} lx 左摇杆 X，0..255（0x00 = 左）
   * @param {number} ly 左摇杆 Y，0..255（0x00 = 上）
   * @param {number} rx 右摇杆 X，0..255（0x00 = 左）
   * @param {number} ry 右摇杆 Y，0..255（0x00 = 上）
   * @param {string} src 来源行种：beat / ps2
   */
  function makeFrame(connected, buttons, lx, ly, rx, ry, src) {
    return { connected: connected, buttons: buttons, lx: lx, ly: ly, rx: rx, ry: ry, src: src };
  }

  /** @brief 0..255 摇杆 → -100..100，半轴归一化（与固件 axis() 同一套，含整数截断） */
  function axisPercent(value, invert, deadzone) {
    var dz = typeof deadzone === "number" ? Math.abs(deadzone) : 0;
    var delta = value - 128;
    var dist = Math.abs(delta);
    if (dist <= dz) { return 0; }
    var full = delta < 0 ? 128 : 127;
    // 固件是整数除法（向零截断），这里对齐，别让仿真比固件“更精细”
    var scaled = Math.floor((dist - dz) * 100 / (full - dz));
    var v = delta < 0 ? -scaled : scaled;
    return invert ? -v : v;
  }

  /** @brief 查询按键（frame.buttons 已经是「1 = 按下」） */
  function pressed(frame, name) {
    var bit = BIT[name];
    if (typeof bit !== "number" || !frame) { return false; }
    return (frame.buttons & (1 << bit)) !== 0;
  }

  function parseBeat(line) {
    if (line.indexOf("[beat]") < 0) { return null; }
    var conn = pick(/conn=(\d+)/, line, false);
    var btn = pick(/btn=([0-9A-Fa-f]+)/, line, true);
    var lx = pick(/\blx=(\d{1,3})/, line, false);
    var ly = pick(/\bly=(\d{1,3})/, line, false);
    var rx = pick(/\brx=(\d{1,3})/, line, false);
    var ry = pick(/\bry=(\d{1,3})/, line, false);
    if (conn === null || btn === null || lx === null || ly === null || rx === null || ry === null) {
      return null;
    }
    // btn 是报文原始值（低有效）→ 取低 16 位后按位取反，再遮回 16 位
    var buttons = (~btn) & 0xFFFF;
    return makeFrame(conn === 1, buttons, lx, ly, rx, ry, "beat");
  }

  function parsePs2(line) {
    if (line.indexOf("PS2 online=") < 0) { return null; }
    var online = pick(/online=(\d+)/, line, false);
    var keys = pick(/keys=([0-9A-Fa-f]+)/, line, true);
    var lx = pick(/\bLX=(\d{1,3})/, line, false);
    var ly = pick(/\bLY=(\d{1,3})/, line, false);
    var rx = pick(/\bRX=(\d{1,3})/, line, false);
    var ry = pick(/\bRY=(\d{1,3})/, line, false);
    if (online === null || keys === null || lx === null || ly === null || rx === null || ry === null) {
      return null;
    }
    return makeFrame(online === 1, keys & 0xFFFF, lx, ly, rx, ry, "ps2");
  }

  /**
   * @brief 一帧文本 → 帧对象；不是这两种行时返回 null
   * @param {string} line 去掉行尾的单行
   */
  function parseLine(line) {
    if (typeof line !== "string" || line.length < 8) { return null; }
    return parseBeat(line) || parsePs2(line);
  }

  /**
   * @brief 建一个带行缓冲的解码器
   */
  function create() {
    var buf = "";
    var frames = [];
    var stats = { bytes: 0, lines: 0, frames: 0, bad: 0 };

    /**
     * @brief 喂字节或字符串，内部按 \n 切行
     * @param {Uint8Array|string} data
     */
    function feed(data) {
      var text;
      if (typeof data === "string") {
        text = data;
        stats.bytes += data.length;
      } else if (data && data.length !== undefined) {
        text = "";
        for (var i = 0; i < data.length; ++i) { text += String.fromCharCode(data[i]); }
        stats.bytes += data.length;
      } else {
        return;
      }
      buf += text;
      // 半行保护：串口粘包/断行时不让缓冲无限长
      if (buf.length > 4096) { buf = buf.slice(-1024); }
      var idx;
      while ((idx = buf.indexOf("\n")) >= 0) {
        var line = buf.slice(0, idx).replace(/\r$/, "").trim();
        buf = buf.slice(idx + 1);
        if (!line) { continue; }
        stats.lines++;
        var f = parseLine(line);
        if (f) { frames.push(f); stats.frames++; } else { stats.bad++; }
      }
    }

    /** @brief 取走并清空本批解出的帧 */
    function take() { var out = frames; frames = []; return out; }

    /** @brief 只读统计 */
    function snapshot() {
      return { bytes: stats.bytes, lines: stats.lines, frames: stats.frames, bad: stats.bad };
    }

    /** @brief 最近一帧（不消费） */
    function latest() { return frames.length ? frames[frames.length - 1] : null; }

    return { feed: feed, take: take, latest: latest, stats: snapshot, parseLine: parseLine,
             axisPercent: axisPercent, pressed: pressed, BIT: BIT };
  }

  var api = {
    create: create, parseLine: parseLine, axisPercent: axisPercent, pressed: pressed, BIT: BIT
  };

  if (typeof module === "object" && module.exports) { module.exports = api; }
  root.Esp32Link = api;
})(typeof window !== "undefined" ? window : globalThis);
