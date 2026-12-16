#pragma once
// Ai-Thinker-RD-03 library, https://github.com/Gjorgjevikj/Ai-Thinker-RD-03
// Copyright (C) 2024-2026 Dejan Gjorgjevikj. Released under the GNU General Public License v3.0 (GPL-3.0), see the LICENSE file.
#include <Arduino.h>

// The web page of radar_web: HTML, style and script in one piece, nothing is loaded from anywhere else.
// It talks to the sketch over a WebSocket:
//   page -> sketch   text "name number number ...", see execute() in radar_web.ino
//   sketch -> page   JSON texts with t = state, data, esp, busy, auto or result;
//                    binary messages: the raw bytes (radar_tap.h) and the RDMaps (kind 3, see sendLiveData())

const char PAGE[] PROGMEM = R"=====(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Rd-03 radar</title>
<link rel="icon" href="data:,">
<style>
:root {
  color-scheme: light;
  --page: #eef0ec; --card: #ffffff; --line: #d5d9d1; --ink: #191b18; --soft: #5d635a;
  --energy: #257de0; --energy-track: #d9e8fa; --trigger: #d4561a; --hold: #191b18; --present: #e3efe4;
  --map0: #f4f7fb; --map1: #6fa6e6; --map2: #0b3a73;
  --good: #00752f; --bad: #b3261e; --warn: #fff1c9; --warn-ink: #5b4300;
  --button: #22261f; --button-ink: #ffffff; --term: #f8f9f6; --term-out: #8a4b00;
}
:root[data-theme="dark"] {
  color-scheme: dark;
  --page: #111310; --card: #191b18; --line: #343830; --ink: #eceee9; --soft: #a0a69b;
  --energy: #338ced; --energy-track: #172b42; --trigger: #f08a4b; --hold: #eceee9; --present: #1d2a1f;
  --map0: #141a22; --map1: #2f6fbf; --map2: #d3e6ff;
  --good: #62c882; --bad: #ff8a80; --warn: #3d3211; --warn-ink: #f5dc97;
  --button: #e4e7e0; --button-ink: #191b18; --term: #0b0c0a; --term-out: #e8b15a;
}
* { box-sizing: border-box; }
body { margin: 0; background: var(--page); color: var(--ink); font: 15px/1.45 system-ui, "Segoe UI", Roboto, sans-serif; }
h1 { font-size: 18px; margin: 0; }
h2 { font-size: 15px; margin: 0; }
button, input, select { font: inherit; color: inherit; }
button { border: 1px solid var(--line); background: transparent; border-radius: 6px; padding: 6px 12px; cursor: pointer; }
button:hover:not(:disabled) { border-color: var(--soft); }
button.main { background: var(--button); color: var(--button-ink); border-color: var(--button); }
button:disabled, input:disabled, select:disabled { opacity: .45; cursor: default; }
input, select { background: var(--page); border: 1px solid var(--line); border-radius: 6px; padding: 6px 8px; min-width: 0; }
:focus-visible { outline: 2px solid var(--energy); outline-offset: 2px; }
[hidden] { display: none !important; }

header { display: flex; flex-wrap: wrap; align-items: center; gap: 8px 16px; padding: 12px 20px; background: var(--card); border-bottom: 1px solid var(--line); }
header .space { flex: 1; }
header .small { color: var(--soft); font-size: 12px; font-variant-numeric: tabular-nums; }
#status { color: var(--soft); }
#status::before { content: ""; display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 7px; background: var(--soft); }
#status.good::before { background: var(--good); }
#status.bad::before { background: var(--bad); }

main { display: grid; grid-template-columns: minmax(0, 1fr) 340px; gap: 16px; padding: 16px 20px; max-width: 1500px; margin: 0 auto; align-items: start; }
.column { display: grid; gap: 16px; min-width: 0; }
.card { background: var(--card); border: 1px solid var(--line); border-radius: 8px; padding: 14px 16px; min-width: 0; }
.head { display: flex; flex-wrap: wrap; align-items: center; gap: 6px 14px; margin-bottom: 12px; }
.head h2 { margin-right: auto; }
.key { color: var(--soft); font-size: 13px; white-space: nowrap; }
.key::before { content: ""; display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 6px; background: var(--soft); vertical-align: -1px; }
.key.energy::before { background: var(--energy); }
.key.trigger::before { height: 3px; width: 14px; vertical-align: 3px; background: var(--trigger); }
.key.hold::before { height: 0; width: 14px; vertical-align: 3px; background: none; border-top: 3px dashed var(--hold); border-radius: 0; }
.key.present::before { background: var(--present); border: 1px solid var(--line); }
.note { color: var(--soft); font-size: 13px; margin: 0 0 12px; }

#now { display: grid; grid-template-columns: 1.6fr 1fr 1.4fr; gap: 14px 20px; }
#now .label { color: var(--soft); font-size: 13px; }
#now .value { font-size: 24px; font-weight: 600; line-height: 1.25; }
#now .more { color: var(--soft); font-size: 13px; }

#gatesBox { overflow-x: auto; }
#gates { display: grid; grid-template-columns: 34px repeat(16, minmax(46px, 1fr)); gap: 0 6px; min-width: 820px; }
.scale { position: relative; height: 220px; color: var(--soft); font-size: 12px; text-align: right; }
.scale span { position: absolute; right: 2px; transform: translateY(50%); }
.scale span:last-child { transform: none; top: 0; bottom: auto !important; } /* the top one stays inside */
.gate { min-width: 0; text-align: center; }
.track { position: relative; height: 220px; max-width: 30px; margin: 0 auto; background: var(--energy-track); border-radius: 4px 4px 0 0; cursor: ns-resize; }
.gate.unused .track { opacity: .35; }
.fill { position: absolute; left: 0; right: 0; bottom: 0; height: 0; border-radius: 4px 4px 0 0; background: var(--energy); opacity: .45; }
.fill.over { opacity: 1; }
.limit { position: absolute; left: -5px; right: -5px; height: 0; touch-action: none; outline-offset: 6px; }
.limit::before { content: ""; position: absolute; left: 0; right: 0; top: -14px; bottom: -14px; } /* easier to touch */
.limit.trigger { border-top: 3px solid var(--trigger); margin-bottom: -1px; }
.limit.hold { border-top: 3px dashed var(--hold); margin-bottom: -1px; }
.limit::after { content: ""; position: absolute; left: 50%; top: -8px; width: 9px; height: 9px; margin-left: -6px; background: var(--card); border: 2px solid; }
.limit.trigger::after { border-color: var(--trigger); border-radius: 50%; }
.limit.hold::after { border-color: var(--hold); }
.limit.active::after { background: currentColor; }
.limit.trigger.active::after { background: var(--trigger); }
.limit.hold.active::after { background: var(--hold); }
.saved { position: absolute; left: 0; right: 0; border-top: 2px dotted var(--soft); }
.gate .name { font-weight: 600; margin-top: 6px; }
.gate .far { color: var(--soft); font-size: 12px; white-space: nowrap; }
.gate input { width: 100%; padding: 3px 1px; margin-top: 4px; text-align: center; font-size: 13px; appearance: textfield; -moz-appearance: textfield; }
.gate input::-webkit-inner-spin-button { display: none; }
.gate input.trigger { border-bottom: 2px solid var(--trigger); }
.gate input.hold { border-bottom: 2px dashed var(--hold); }
.gate .db { color: var(--soft); font-size: 11px; font-variant-numeric: tabular-nums; }
.changed { font-weight: 700; }

#mapBox { display: grid; grid-template-columns: minmax(0, 1fr); gap: 8px; position: relative; }
#map { display: block; width: 100%; height: 360px; }
#mapScale { display: flex; align-items: center; gap: 8px; color: var(--soft); font-size: 12px; font-variant-numeric: tabular-nums; }
#mapScale i { flex: 0 1 200px; height: 10px; border-radius: 2px; background: linear-gradient(90deg, var(--map0), var(--map1), var(--map2)); border: 1px solid var(--line); }
#mapTip, #tip { position: absolute; pointer-events: none; background: var(--card); border: 1px solid var(--line); border-radius: 6px; padding: 6px 10px; font-size: 13px; white-space: nowrap; }

.actions { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; margin-top: 14px; }
.message { font-size: 13px; color: var(--good); }
.message.bad { color: var(--bad); }
.row { display: grid; grid-template-columns: 1fr 130px; gap: 8px; align-items: center; margin-top: 8px; }
.row > span { color: var(--soft); }
.row > b { font-weight: 500; overflow-wrap: anywhere; text-align: right; }
.row input, .row select { width: 100%; }
.check { display: flex; gap: 8px; align-items: flex-start; margin-top: 4px; }
.check input { margin-top: 4px; }
progress { width: 100%; height: 10px; accent-color: var(--energy); }

#graph { position: relative; }
#graph canvas { display: block; width: 100%; height: 300px; }
.choice { display: inline-flex; flex-wrap: wrap; }
.choice button { border-radius: 0; margin-left: -1px; padding: 3px 10px; }
.choice button:first-child { border-radius: 6px 0 0 6px; }
.choice button:last-child { border-radius: 0 6px 6px 0; }
.choice button[aria-pressed="true"] { background: var(--button); color: var(--button-ink); }
#modes { display: grid; gap: 8px; }
#modes button { text-align: left; padding: 8px 12px; }
#modes button small { display: block; color: var(--soft); }
#modes button[aria-pressed="true"] { border: 2px solid var(--energy); padding: 7px 11px; }

#terminal { position: fixed; left: 0; right: 0; bottom: 0; z-index: 5; display: flex; flex-direction: column; background: var(--term); border-top: 1px solid var(--soft); }
#terminal .bar { display: flex; flex-wrap: wrap; align-items: center; gap: 4px 10px; padding: 5px 20px; border-bottom: 1px solid var(--line); background: var(--card); }
#terminal .bar button { padding: 3px 10px; }
#terminal .bar .space { flex: 1; }
#grip { height: 9px; margin-top: -5px; cursor: ns-resize; touch-action: none; }
#lines { flex: 1; min-height: 0; overflow: auto; margin: 0; padding: 6px 20px; font: 12.5px/1.5 ui-monospace, Consolas, "Cascadia Mono", Menlo, monospace; }
#lines div { white-space: pre-wrap; overflow-wrap: anywhere; padding-left: 21ch; text-indent: -21ch; }
#lines i { font-style: normal; color: var(--soft); }
#lines .sent { color: var(--term-out); }
#lines .other { color: var(--bad); }
#lines.hideSent .sent { display: none; }
#terminal.min #lines, #terminal.min .full { display: none; }

dialog { background: var(--card); color: var(--ink); border: 1px solid var(--line); border-radius: 8px; padding: 18px 20px; max-width: 440px; }
dialog::backdrop { background: rgba(0, 0, 0, .45); }
dialog p { margin: 0 0 16px; }
dialog div { display: flex; justify-content: flex-end; gap: 8px; }

@media (max-width: 1080px) { main { grid-template-columns: minmax(0, 1fr); } }
@media (max-width: 620px) {
  header, main, #terminal .bar, #lines { padding-left: 12px; padding-right: 12px; }
  #now { grid-template-columns: repeat(2, 1fr); }
  .card { padding: 12px; }
  #map { height: 300px; }
}
</style>
</head>
<body>
<header>
  <h1>Rd-03 radar</h1>
  <span class="small" id="version"></span>
  <span id="status" role="status">Connecting...</span>
  <span class="space"></span>
  <span class="small" id="health"></span>
  <button id="showTerminal" hidden>Show raw data</button>
  <button id="theme"></button>
</header>

<main>
<div class="column">
  <section class="card" id="now" aria-label="Detected now">
    <div><div class="label">Detected</div><div class="value" id="who">-</div><div class="more" id="distance"></div></div>
    <div><div class="label">Mode</div><div class="value" id="modeName">-</div><div class="more" id="rateNow"></div></div>
    <div><div class="label" id="strongLabel">Strongest gate</div><div class="value" id="strong">-</div><div class="more" id="strongMore"></div></div>
  </section>

  <section class="card" data-card="thr" data-needs="trigger">
    <div class="head"><h2>Distance gates</h2><span class="key energy">Energy now</span><span class="key trigger">Trigger threshold</span><span class="key hold">Hold threshold</span></div>
    <p class="note" id="gatesNote"></p>
    <div id="gatesBox"><div id="gates"></div></div>
    <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" id="mapCard" hidden>
    <div class="head"><h2>Range-Doppler map</h2><button id="pauseMap" aria-pressed="false" style="padding:3px 10px">Pause</button></div>
    <p class="note">Debug mode: the strength of the reflections at each distance gate (across) and Doppler bin (up), the bins stand for the speed. The ring marks the strongest point.</p>
    <div id="mapBox"><canvas id="map" aria-label="Range-Doppler map"></canvas><div id="mapScale"><span id="mapLow"></span><i></i><span id="mapHigh"></span></div><div id="mapTip" hidden></div></div>
  </section>

  <section class="card">
    <div class="head">
      <h2>Last minutes</h2>
      <span class="key present">Someone there</span><span class="key energy" id="keyDistance">Distance / strongest energy</span>
      <span class="choice" id="span" role="group" aria-label="Time range"><button data-minutes="1">1 min</button><button data-minutes="2">2 min</button><button data-minutes="5">5 min</button></span>
      <button id="pauseGraph" aria-pressed="false" style="padding:3px 10px">Pause</button>
    </div>
    <div id="graph"><canvas id="canvas" aria-label="Presence, distance and energy over time"></canvas><div id="tip" hidden></div></div>
  </section>
</div>

<div class="column">
  <section class="card" data-card="mode">
    <div class="head"><h2>System mode</h2></div>
    <div id="modes">
      <button data-mode="0">Normal<small>presence and distance, about 10 per second</small></button>
      <button data-mode="1">Report<small>also the energy of each gate, about 10 per second</small></button>
      <button data-mode="2">Debug<small>range-Doppler maps, about 5 per second (6 KB/s)</small></button>
    </div>
    <div class="actions" style="margin-top:8px"><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="range" data-needs="range">
    <div class="head"><h2>Detection range</h2></div>
    <label class="row"><span>From</span><select id="minGate"></select></label>
    <label class="row"><span>Up to</span><select id="maxGate"></select></label>
    <label class="row"><span>Report "no one" after (s)</span><input id="delay" type="number" min="0" max="65535"></label>
    <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="frames" data-needs="frames">
    <div class="head"><h2>Frames</h2></div>
    <p class="note">How many frames in a row decide. Not in the protocol document.</p>
    <label class="row"><span>To detect someone</span><input id="framesDetect" type="number" min="1" max="100"></label>
    <label class="row"><span>To decide no one is there</span><input id="framesGone" type="number" min="1" max="100"></label>
    <div class="actions"><button class="main apply">Apply</button><button class="undo">Undo</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="auto" data-needs="auto">
    <div class="head"><h2>Automatic threshold</h2></div>
    <p class="note">The radar measures the empty area and sets every threshold to a factor times what it measured. Takes about 30 seconds, nobody may move in front of the radar.</p>
    <label class="row"><span>Trigger factor (1 to 20)</span><input id="triggerFactor" type="number" min="1" max="20" step="0.1" value="4"></label>
    <label class="row"><span>Hold factor (1 to 20)</span><input id="holdFactor" type="number" min="1" max="20" step="0.1" value="1.5"></label>
    <div id="autoProgress" hidden style="margin-top:12px"><progress id="autoBar" max="100" value="0"></progress><div class="note" id="autoText" style="margin:4px 0 0"></div></div>
    <div class="actions">
      <button class="main" id="autoStart">Start</button><button id="autoStop" hidden>Stop</button>
      <button id="autoRestore" data-send="restore" data-ask="Write back the thresholds from before the automatic threshold?" data-yes="Restore">Restore previous</button>
      <span class="message" role="status"></span>
    </div>
  </section>

  <section class="card" data-needs="range">
    <div class="head"><h2>Saving</h2></div>
    <p class="note">The radar forgets the changes when it is powered off, unless they are saved. A save keeps all the parameters, and until the next power-off every later change too. It sets the hold threshold of gate 15 to 100.</p>
    <div data-card="persist"><label class="check"><input type="checkbox" id="persist"><span>Save every change<br><small class="note">setPersistent() of the library</small></span></label><span class="message" role="status"></span></div>
    <div class="actions" data-card="save"><button data-send="save" data-ask="Save all the current parameters in the radar? The hold threshold of gate 15 becomes 100." data-yes="Save">Save all parameters now</button><span class="message" role="status"></span></div>
  </section>

  <section class="card" data-card="find">
    <div class="head"><h2>Module</h2></div>
    <div class="row"><span>Firmware</span><b id="firmware">-</b></div>
    <div class="row"><span>Serial number</span><b id="serial">-</b></div>
    <div class="row"><span>Protocol version</span><b id="protocol">-</b></div>
    <div class="row"><span>Command buffer</span><b id="buffer">-</b></div>
    <div class="actions"><button data-send="find" data-always>Search again</button><span class="message" role="status"></span></div>
  </section>
</div>
</main>

<section id="terminal" aria-label="Raw data">
  <div id="grip" class="full" title="Drag to change the height"></div>
  <div class="bar">
    <h2>Raw data</h2><span id="rate" class="note" style="margin:0"></span>
    <span class="space"></span>
    <label class="full"><input type="checkbox" id="showSent" checked> commands sent</label>
    <button id="pauseLines" class="full" aria-pressed="false">Pause</button>
    <button id="clearLines" class="full">Clear</button>
    <button id="copyLines" class="full">Copy</button>
    <button id="minTerminal">Minimize</button>
    <button id="offTerminal">Turn off</button>
  </div>
  <div id="lines" tabindex="0"></div>
</section>

<dialog id="ask"><p id="askText"></p><div><button id="askNo">Cancel</button><button id="askYes" class="main"></button></div></dialog>

<script>
"use strict";
const $ = id => document.getElementById(id);
const all = (selector, from = document) => [...from.querySelectorAll(selector)];
const make = (tag, className, parent) => { const e = document.createElement(tag); e.className = className || ""; if (parent) parent.append(e); return e; };
const GATES = 16, BINS = 20, GATE_M = 0.7, TOP_DB = 50, MOST = 65535;
const MAX_LINES = 2000, MAX_CHARS = 1500000;
const MODES = ["Normal", "Report", "Debug"];

// what the page remembers
function remember(name, value) { try { localStorage.setItem("rd03." + name, value); } catch (e) { } }
function recall(name, otherwise) { try { return localStorage.getItem("rd03." + name) ?? otherwise; } catch (e) { return otherwise; } }

const dB = v => v > 0 ? 10 * Math.log10(v) : 0;
const linear = d => Math.max(1, Math.min(MOST, Math.round(Math.pow(10, d / 10))));
const metres = cm => (cm / 100).toFixed(2) + " m";

let socket = null;   // open WebSocket
let state = null;    // the settings, as last read from the radar
let busy = "";       // what the ESP32 is doing
let autoRunning = false;
let problem = "Connecting...";
let heardAt = 0;     // when the last message of any kind arrived
let last = null;     // last live data
let lastAt = 0;      // when they arrived
let arrivals = [];
let mode = -1;       // 0 Normal, 1 Report, 2 Debug, from the data, -1 unknown

// ------------------------------------------------------------ light / dark

const systemDark = matchMedia("(prefers-color-scheme: dark)");
let theme = recall("theme", "system");
function showTheme() {
  document.documentElement.dataset.theme = theme === "system" ? (systemDark.matches ? "dark" : "light") : theme;
  $("theme").textContent = "Look: " + theme;
  drawGraph();
  drawMap();
}
$("theme").onclick = () => {
  theme = { system: "light", light: "dark", dark: "system" }[theme];
  remember("theme", theme);
  showTheme();
};
systemDark.addEventListener("change", showTheme);
const color = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

// ------------------------------------------------------------ connection

async function connect() {
  const giveUp = new AbortController(), timer = setTimeout(() => giveUp.abort(), 6000);
  try {
    const answer = await fetch("token", { cache: "no-store", signal: giveUp.signal });
    if (!answer.ok) throw 0;
    const token = await answer.text();
    clearTimeout(timer);
    const ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws?token=" + token);
    const opening = setTimeout(() => ws.close(), 8000); // also ends in onclose
    ws.binaryType = "arraybuffer";
    ws.onopen = () => { clearTimeout(opening); socket = ws; heardAt = performance.now(); problem = ""; sendRawWish(); showStatus(); };
    ws.onmessage = m => {
      heardAt = performance.now();
      if (typeof m.data === "string") receive(JSON.parse(m.data));
      else if (new Uint8Array(m.data)[0] === 3) receiveMap(m.data);
      else receiveRaw(m.data);
    };
    ws.onclose = e => {
      clearTimeout(opening);
      lost(e.code === 1013 ? "Too many pages are open, close one" : NO_CONNECTION, 2000);
    };
  } catch (e) {
    clearTimeout(timer);
    lost(NO_CONNECTION, 2000);
  }
}
const NO_CONNECTION = "No connection to the ESP32, trying again...";
function lost(why, wait) {
  socket = null;
  busy = "";
  autoRunning = false;
  problem = why;
  cutFrames(true); // the rest of an interrupted frame
  showAuto();
  showStatus();
  setTimeout(connect, wait);
}
// The ESP32 sends something at least every second. When nothing arrives any more the connection is dead, but the browser
// may notice it only after minutes, so start a new one. During a longer action the ESP32 is silent.
setInterval(() => {
  if (!socket || performance.now() - heardAt < (busy || !state ? 15000 : 5000)) return;
  socket.onclose = socket.onmessage = null;
  socket.close();
  lost(NO_CONNECTION, 0);
}, 500);
function send(text) { if (socket) socket.send(text); }

function receive(m) {
  if (m.t === "data") showData(m);
  else if (m.t === "state") showState(m);
  else if (m.t === "esp") showHealth(m);
  else if (m.t === "busy") { busy = m.text; autoRunning = busy.startsWith("Automatic"); showAuto(); showStatus(); }
  else if (m.t === "auto") showAuto(m);
  else if (m.t === "result") {
    const card = document.querySelector('[data-card="' + m.card + '"]');
    if (!card) return;
    say(card, m.text, !m.ok);
    if (m.ok && forms[m.card]) forms[m.card].touched = false; // the new state follows, show it
  }
}
function showHealth(m) { // the signal only when joined to a network
  const s = m.up, two = n => String(n).padStart(2, "0");
  $("health").textContent = (m.rssi === undefined ? "" : "Wi-Fi " + m.rssi + " dBm (" + (m.rssi >= -67 ? "good" : m.rssi >= -75 ? "fair" : "weak") + "), ")
    + "running for " + Math.floor(s / 3600) + ":" + two(Math.floor(s / 60) % 60) + ":" + two(s % 60);
}
function say(card, text, bad) {
  const e = card.querySelector(".message");
  e.textContent = text;
  e.classList.toggle("bad", !!bad);
  clearTimeout(e.timer);
  e.timer = setTimeout(() => e.textContent = "", bad ? 12000 : 5000);
}

function rate() { return arrivals.length > 1 ? (arrivals.length - 1) * 1000 / (arrivals[arrivals.length - 1] - arrivals[0]) : 0; }
function showStatus() {
  const quiet = performance.now() - lastAt > 2000;
  let text, kind = "";
  if (problem) { text = problem; kind = "bad"; }
  else if (busy) text = busy;
  else if (!state) text = "Waiting for the ESP32...";
  else if (performance.now() - heardAt > 2000) { text = "Waiting for the ESP32, the connection is slow or lost"; kind = "bad"; }
  else if (!state.found) { text = "The radar was not found. Check the wiring and the power, then search again"; kind = "bad"; }
  else if (quiet) { text = "No data from the radar"; kind = "bad"; }
  else { text = "Reporting" + (rate() ? ", " + rate().toFixed(1) + " per second" : ""); kind = "good"; }
  if ($("status").textContent !== text) $("status").textContent = text;
  $("status").className = kind;
  $("health").hidden = !!problem;
  const ready = !problem && !busy && !!state;
  all("main button, main input, main select").forEach(e => {
    if (e.closest("#span") || e.id === "pauseGraph" || e.id === "pauseMap" || e.id === "autoStop") return;
    e.disabled = !ready || (!state.found && !e.hasAttribute("data-always"));
  });
  all(".apply, .undo").forEach(b => { const f = forms[b.closest("[data-card]").dataset.card]; if (!f.touched) b.disabled = true; });
  if (state && !state.restore) $("autoRestore").disabled = true;
  $("autoStop").disabled = !(autoRunning || countdown) || !!problem;
}
setInterval(() => { if (performance.now() - lastAt > 2000) { arrivals = []; showStatus(); showNow(); } }, 500);

// ------------------------------------------------------------ live data

function showData(m) {
  const wasQuiet = performance.now() - lastAt > 2000;
  lastAt = performance.now();
  arrivals.push(lastAt);
  if (arrivals.length > 30) arrivals.shift();
  const before = mode;
  mode = m.type - 1;
  if (m.type === 3 && last && last.map) m.map = last.map; // the map follows as a binary message
  last = m;
  if (m.e) m.strongest = m.e.reduce((best, v, g) => v > m.e[best] ? g : best, 0);
  if (mode !== before) showMode();
  showNow();
  showEnergies();
  addToGraph(m);
  if (wasQuiet || arrivals.length % 10 === 0) showStatus();
}
function showNow() {
  const m = last, fresh = m && performance.now() - lastAt < 2000;
  const target = fresh && m.p !== undefined;
  $("who").textContent = !fresh ? "-" : target ? (m.p ? "Someone" : "No one") : "Not reported";
  $("distance").textContent = target && m.p ? "at " + metres(m.d) : !fresh || target ? "" : "in Debug mode";
  $("modeName").textContent = fresh ? MODES[mode] : "-";
  $("rateNow").textContent = fresh && rate() ? rate().toFixed(1) + " per second" : "";
  $("strongLabel").textContent = mode === 2 ? "Strongest point" : "Strongest gate";
  if (fresh && m.e) {
    const g = m.strongest;
    $("strong").textContent = "Gate " + g;
    $("strongMore").textContent = (g * GATE_M).toFixed(1) + " - " + ((g + 1) * GATE_M).toFixed(1) + " m, " + m.e[g] + " (" + dB(m.e[g]).toFixed(1) + " dB)";
  } else if (fresh && m.map) {
    const s = m.map.strongest;
    $("strong").textContent = "Gate " + s.g + ", bin " + s.d;
    $("strongMore").textContent = (s.g * GATE_M).toFixed(1) + " - " + ((s.g + 1) * GATE_M).toFixed(1) + " m, " + dB(s.v).toFixed(1) + " dB";
  } else {
    $("strong").textContent = "-";
    $("strongMore").textContent = fresh ? "only in Report and Debug mode" : "";
  }
}
function showMode() {
  all("#modes button").forEach(b => b.setAttribute("aria-pressed", +b.dataset.mode === mode));
  $("mapCard").hidden = mode !== 2;
  showLimits();
  drawMap();
}
all("#modes button").forEach(b => b.onclick = () => {
  if (+b.dataset.mode === mode) say(document.querySelector('[data-card="mode"]'), "The radar is in this mode already");
  else send("mode " + b.dataset.mode);
});

// ------------------------------------------------------------ distance gates

const gates = [];
const limits = { trigger: Array(GATES).fill(1), hold: Array(GATES).fill(1) }; // the thresholds as edited in the page
const percent = v => Math.min(100, dB(v) * 100 / TOP_DB);
(function buildGates() {
  const scale = make("div", "scale", $("gates"));
  for (let v = 0; v <= TOP_DB; v += 10) { const s = make("span", "", scale); s.style.bottom = v * 100 / TOP_DB + "%"; s.textContent = v + (v === TOP_DB ? " dB" : ""); }
  for (let g = 0; g < GATES; g++) {
    const box = make("div", "gate", $("gates"));
    const track = make("div", "track", box);
    const t = { box, track, fill: make("div", "fill", track), handles: {}, saved: {}, inputs: {}, dbs: {} };
    for (const kind of ["hold", "trigger"]) { t.saved[kind] = make("div", "saved", track); t.handles[kind] = make("div", "limit " + kind, track); }
    make("div", "name", box).textContent = g;
    t.far = make("div", "far", box);
    t.far.textContent = (g * GATE_M).toFixed(1) + " m";
    for (const kind of ["trigger", "hold"]) {
      const input = t.inputs[kind] = make("input", kind, box);
      const label = (kind === "trigger" ? "Trigger" : "Hold") + " threshold of gate " + g;
      Object.assign(input, { type: "number", min: 1, max: MOST, title: label + " (1 to 65535)" });
      input.setAttribute("aria-label", label);
      t.dbs[kind] = make("div", "db", box);
      const h = t.handles[kind];
      h.tabIndex = 0;
      h.setAttribute("role", "slider");
      h.setAttribute("aria-label", label + " in dB");
      h.setAttribute("aria-valuemin", 0);
      h.setAttribute("aria-valuemax", TOP_DB);
      h.title = label;
      h.onkeydown = e => {
        const step = { ArrowUp: .5, ArrowRight: .5, ArrowDown: -.5, ArrowLeft: -.5, PageUp: 3, PageDown: -3 }[e.key];
        if (!step || !editable()) return;
        e.preventDefault();
        drag(kind, g, linear(dB(limits[kind][g]) + step));
      };
      h.onfocus = () => { t.active = kind; showLimits(); };
      input.oninput = () => { if (input.value !== "" && input.checkValidity()) set(kind, g, +input.value); };
      input.onblur = () => { input.value = limits[kind][g]; };
    }
    // the mouse moves the nearer handle, a finger has to touch a handle (beside it the page scrolls)
    track.onpointerdown = e => {
      if (!editable()) return;
      const handle = Object.keys(t.handles).find(k => e.target === t.handles[k]);
      if (e.pointerType !== "mouse" && !handle) return;
      const r = track.getBoundingClientRect(), at = TOP_DB * (r.bottom - e.clientY) / r.height;
      const nearer = Math.abs(dB(limits.trigger[g]) - at) <= Math.abs(dB(limits.hold[g]) - at) ? "trigger" : "hold";
      t.active = e.pointerType === "mouse" ? nearer : handle; // the touch areas of the two handles overlap
      track.setPointerCapture(e.pointerId);
      track.onpointermove(e);
      t.handles[t.active].focus({ preventScroll: true });
      e.preventDefault();
    };
    track.onpointermove = e => {
      if (!track.hasPointerCapture(e.pointerId) || !editable()) return;
      const r = track.getBoundingClientRect();
      drag(t.active, g, linear(TOP_DB * (r.bottom - e.clientY) / r.height));
    };
    gates.push(t);
  }
})();
function editable() { return state && state.trigger && !busy && !problem; }
function set(kind, g, v) { limits[kind][g] = Math.max(1, Math.min(MOST, Math.round(v))); forms.thr.edited(); }
// a handle cannot pass the other one: the hold threshold stays at or below the trigger threshold
function drag(kind, g, v) { set(kind, g, kind === "hold" ? Math.min(v, limits.trigger[g]) : Math.max(v, limits.hold[g])); }

function showEnergies() {
  const e = last && last.e && performance.now() - lastAt < 2000 ? last.e : null;
  gates.forEach((t, g) => {
    const energy = e ? e[g] : 0;
    t.fill.style.height = percent(energy) + "%";
    t.fill.classList.toggle("over", energy > limits.trigger[g]);
    t.track.title = "Gate " + g + ": " + (e ? "energy " + energy + " (" + dB(energy).toFixed(1) + " dB), " : "")
      + "trigger " + limits.trigger[g] + ", hold " + limits.hold[g];
  });
}
function showLimits() {
  const known = !!(state && state.trigger);
  gates.forEach((t, g) => {
    for (const kind of ["trigger", "hold"]) {
      const v = limits[kind][g], changed = known && v !== state[kind][g], h = t.handles[kind], input = t.inputs[kind];
      h.style.bottom = percent(v) + "%";
      h.hidden = !known;
      h.classList.toggle("active", t.active === kind);
      h.setAttribute("aria-valuenow", dB(v).toFixed(1));
      t.saved[kind].hidden = !changed;
      if (known) t.saved[kind].style.bottom = percent(state[kind][g]) + "%";
      if (document.activeElement !== input || input.value === "" || +input.value !== v) input.value = known ? v : "";
      input.classList.toggle("changed", changed);
      input.hidden = !known;
      t.dbs[kind].textContent = known ? dB(v).toFixed(1) + " dB" : "";
    }
    t.box.classList.toggle("unused", !!(state && state.range) && (g < state.range[0] || g > state.range[1]));
  });
  $("gatesNote").textContent = (mode === 1 ? "Energy now (bars) and thresholds (handles), on a dB scale. Someone is detected when the energy of a gate rises above its trigger threshold, and stays detected while it is above the hold threshold. Lower is more sensitive. Drag a handle or type the value."
    : "Switch to Report mode to see the energy of each gate. Drag a handle or type the value to change a threshold.")
    + " The gates outside the detection range are dimmed. Saving sets the hold threshold of gate 15 to 100.";
  showEnergies();
}

// ------------------------------------------------------------ settings

// A form keeps the edited values until they are applied or undone, new values from the radar do not overwrite them
const forms = {};
function form(name, fields, text) { // fields: id -> value in the state
  const card = document.querySelector('[data-card="' + name + '"]');
  const f = forms[name] = {
    touched: false,
    fill() { for (const id in fields) { const v = fields[id](state); if (v !== undefined) $(id).value = v; } },
    edited() { f.touched = Object.keys(fields).some(id => $(id).value !== String(fields[id](state))); showStatus(); },
    text: text || (() => Object.keys(fields).map(id => $(id).value).join(" ")),
    valid() { return Object.keys(fields).every(id => $(id).value !== "" && $(id).checkValidity() && !/[.e]/i.test($(id).value)); }
  };
  for (const id in fields) $(id).addEventListener("input", () => f.edited());
  card.querySelector(".apply").onclick = () => {
    if (f.valid()) send(name + " " + f.text());
    else say(card, f.problem || "Please check the values", true);
  };
  card.querySelector(".undo").onclick = () => { f.touched = false; f.fill(); showStatus(); };
  return f;
}
form("range", { minGate: s => s.range && s.range[0], maxGate: s => s.range && s.range[1], delay: s => s.range && s.range[2] });
form("frames", { framesDetect: s => s.frames && s.frames[0], framesGone: s => s.frames && s.frames[1] });
Object.assign(form("thr", {}, () => limits.trigger.concat(limits.hold).join(" ")), {
  fill() { if (state.trigger) { limits.trigger = state.trigger.slice(); limits.hold = state.hold.slice(); } showLimits(); },
  edited() { forms.thr.touched = ["trigger", "hold"].some(k => limits[k].some((v, g) => v !== state[k][g])); showLimits(); showStatus(); },
  valid() { return limits.hold.every((v, g) => v <= limits.trigger[g]); },
  problem: "A hold threshold is above its trigger threshold"
});
$("minGate").addEventListener("change", () => { // the range must not be empty
  if (+$("maxGate").value < +$("minGate").value) { $("maxGate").value = $("minGate").value; forms.range.edited(); }
});
$("maxGate").addEventListener("change", () => {
  if (+$("maxGate").value < +$("minGate").value) { $("minGate").value = $("maxGate").value; forms.range.edited(); }
});
for (const id of ["minGate", "maxGate"])
  for (let g = 0; g < GATES; g++) {
    const o = make("option", "", $(id));
    o.value = g;
    o.textContent = "gate " + g + ", " + ((id === "minGate" ? g : g + 1) * GATE_M).toFixed(1) + " m";
  }

function showState(s) {
  state = s;
  all("[data-needs]").forEach(e => e.hidden = s[e.dataset.needs] === undefined);
  for (const name in forms) if (!forms[name].touched) forms[name].fill();
  showLimits();
  $("version").textContent = [s.firmware && "Firmware " + s.firmware, s.protocol && "Protocol " + s.protocol].filter(Boolean).join(", ");
  $("firmware").textContent = s.firmware || "-";
  $("serial").textContent = s.serial || "-";
  $("protocol").textContent = s.protocol || "-";
  $("buffer").textContent = s.buffer ? s.buffer + " bytes" : "-";
  $("persist").checked = !!s.persist;
  showStatus();
}

function ask(text, yes, then) {
  $("askText").textContent = text;
  $("askYes").textContent = yes;
  $("askYes").onclick = () => { $("ask").close(); then(); };
  $("askNo").onclick = () => $("ask").close();
  $("ask").showModal();
}
all("[data-send]").forEach(b => b.onclick = () =>
  b.dataset.ask ? ask(b.dataset.ask, b.dataset.yes, () => send(b.dataset.send)) : send(b.dataset.send));
$("persist").onchange = () => {
  const on = $("persist").checked;
  $("persist").checked = !on; // the state shows it when the ESP32 has done it
  if (on) ask("Save every change from now on? Each save sets the hold threshold of gate 15 to 100.", "Turn on", () => send("persist 1"));
  else send("persist 0");
};

// ------------------------------------------------------------ automatic threshold

let countdown = null;
function showAuto(m) {
  if (m) { $("autoBar").value = m.percent; $("autoText").textContent = m.percent + " %, " + m.s + " s"; }
  $("autoProgress").hidden = !autoRunning && !countdown && !m;
  $("autoStart").hidden = autoRunning || !!countdown;
  $("autoStop").hidden = !autoRunning && !countdown;
  if (!autoRunning && !countdown && !m) $("autoBar").value = 0;
  $("autoStop").disabled = !!problem;
}
$("autoStart").onclick = () => {
  const t = +$("triggerFactor").value, h = +$("holdFactor").value;
  const card = document.querySelector('[data-card="auto"]');
  if (!$("triggerFactor").checkValidity() || !$("holdFactor").checkValidity() || !t || !h) return say(card, "Factors from 1 to 20, one decimal", true);
  ask("Replace all 32 thresholds? Leave the area in front of the radar now, it starts in 10 seconds and takes about 30 seconds. The current thresholds are kept in the ESP32, they can be restored.", "Start", () => {
    let left = 10;
    const tick = () => {
      if (left === 0) { countdown = null; send("auto " + Math.round(t * 10) + " " + Math.round(h * 10)); showAuto(); return; }
      $("autoText").textContent = "Starting in " + left-- + " s, leave the area";
      countdown = setTimeout(tick, 1000);
    };
    countdown = -1;
    showAuto();
    tick();
  });
};
$("autoStop").onclick = () => {
  if (countdown) { clearTimeout(countdown); countdown = null; say(document.querySelector('[data-card="auto"]'), "Not started"); showAuto(); }
  else send("stop");
};

// ------------------------------------------------------------ range-Doppler map

const mapCanvas = $("map"), mapPen = mapCanvas.getContext("2d");
let mapPaused = false, mapLow = 0, mapHigh = 0, mapPointer = null;
function receiveMap(buffer) {
  if (mapPaused) return;
  const view = new DataView(buffer), values = new Uint32Array(BINS * GATES);
  let best = 0, low = Infinity, high = 0;
  for (let i = 0; i < values.length; i++) {
    const v = values[i] = view.getUint32(6 + 4 * i, true);
    if (v > values[best]) best = i;
    low = Math.min(low, dB(v));
    high = Math.max(high, dB(v));
  }
  // a calm color scale: it follows the values slowly
  mapLow = mapHigh ? mapLow + (low - mapLow) * .2 : low;
  mapHigh = mapHigh ? mapHigh + (high - mapHigh) * .2 : high;
  const map = { values, strongest: { d: Math.floor(best / GATES), g: best % GATES, v: values[best] } };
  if (last && last.type === 3) last.map = map;
  else last = { type: 3, map };
  showNow();
  drawMap();
}
function mix(a, b, f) { // colors "#rrggbb"
  const p = s => [1, 3, 5].map(i => parseInt(s.substr(i, 2), 16));
  const x = p(a), y = p(b);
  return "rgb(" + x.map((v, i) => Math.round(v + (y[i] - v) * f)).join(",") + ")";
}
function drawMap() {
  const w = mapCanvas.clientWidth, h = mapCanvas.clientHeight, scale = devicePixelRatio || 1;
  if (!w || mode !== 2) return;
  if (mapCanvas.width !== Math.round(w * scale) || mapCanvas.height !== Math.round(h * scale)) { mapCanvas.width = Math.round(w * scale); mapCanvas.height = Math.round(h * scale); }
  const pen = mapPen;
  pen.setTransform(scale, 0, 0, scale, 0, 0);
  pen.clearRect(0, 0, w, h);
  const left = 34, bottom = h - 34, top = 4, right = w - 4;
  const cw = (right - left) / GATES, ch = (bottom - top) / BINS;
  const c0 = color("--map0"), c1 = color("--map1"), c2 = color("--map2"), soft = color("--soft"), card = color("--card");
  const map = last && last.map;
  pen.font = "12px system-ui, sans-serif";
  pen.fillStyle = soft;
  pen.textAlign = "center";
  for (let g = 0; g < GATES; g++) pen.fillText(g, left + (g + .5) * cw, bottom + 14);
  pen.fillText("distance gate (70 cm each)", (left + right) / 2, bottom + 29);
  pen.textAlign = "right";
  for (let d = 0; d < BINS; d += 2) pen.fillText(d, left - 6, bottom - (d + .5) * ch + 4);
  $("mapLow").textContent = map ? mapLow.toFixed(0) + " dB" : "";
  $("mapHigh").textContent = map ? mapHigh.toFixed(0) + " dB" : "";
  if (!map) return;
  const span = Math.max(1, mapHigh - mapLow);
  for (let d = 0; d < BINS; d++)
    for (let g = 0; g < GATES; g++) {
      const f = Math.max(0, Math.min(1, (dB(map.values[d * GATES + g]) - mapLow) / span));
      pen.fillStyle = f < .5 ? mix(c0, c1, f * 2) : mix(c1, c2, f * 2 - 1);
      pen.fillRect(left + g * cw, bottom - (d + 1) * ch, cw - 1, ch - 1); // 1 px gap between the cells
    }
  const s = map.strongest, cx = left + (s.g + .5) * cw, cy = bottom - (s.d + .5) * ch;
  pen.lineWidth = 2;
  pen.strokeStyle = card;
  pen.beginPath(); pen.arc(cx, cy, Math.min(cw, ch) * .5 + 3, 0, 7); pen.stroke();
  pen.strokeStyle = color("--trigger");
  pen.beginPath(); pen.arc(cx, cy, Math.min(cw, ch) * .5 + 1, 0, 7); pen.stroke();

  const tip = $("mapTip");
  tip.hidden = true;
  if (!mapPointer) return;
  const g = Math.floor((mapPointer.x - left) / cw), d = Math.floor((bottom - mapPointer.y) / ch);
  if (g < 0 || g >= GATES || d < 0 || d >= BINS) return;
  pen.strokeStyle = color("--ink");
  pen.lineWidth = 2;
  pen.strokeRect(left + g * cw - 1, bottom - (d + 1) * ch - 1, cw + 1, ch + 1);
  const v = map.values[d * GATES + g];
  tip.textContent = "Gate " + g + " (" + (g * GATE_M).toFixed(1) + " - " + ((g + 1) * GATE_M).toFixed(1) + " m), Doppler bin " + d + ": " + v + " (" + dB(v).toFixed(1) + " dB)";
  tip.hidden = false;
  const tw = tip.offsetWidth;
  tip.style.left = Math.max(0, Math.min(w - tw, mapPointer.x - tw / 2)) + "px";
  tip.style.top = Math.max(0, mapPointer.y - 42) + "px";
}
mapCanvas.onpointermove = mapCanvas.onpointerdown = e => { mapPointer = { x: e.offsetX, y: e.offsetY }; drawMap(); };
mapCanvas.onpointerleave = () => { mapPointer = null; drawMap(); };
$("pauseMap").onclick = () => {
  mapPaused = !mapPaused;
  $("pauseMap").textContent = mapPaused ? "Continue" : "Pause";
  $("pauseMap").setAttribute("aria-pressed", mapPaused);
};
addEventListener("resize", drawMap);

// ------------------------------------------------------------ time graph

const canvas = $("canvas"), pen = canvas.getContext("2d");
let points = [], minutes = +recall("minutes", 1), frozenAt = 0, pointer = null;
function addToGraph(m) {
  if (points.length && m.ms < points[points.length - 1].ms) points = []; // the ESP32 has been restarted
  const best = m.e ? m.e[m.strongest] : m.type === 3 ? null : undefined;
  points.push({ ms: m.ms, p: m.p, d: m.d, e: best ? dB(best) : null });
  while (points[0].ms < m.ms - 5 * 60000 - 1000 && (!frozenAt || points[0].ms < frozenAt - 5 * 60000)) points.shift();
  if (!frozenAt) drawGraph();
}
function drawGraph() {
  const w = canvas.clientWidth, h = canvas.clientHeight, scale = devicePixelRatio || 1;
  if (!w) return;
  if (canvas.width !== Math.round(w * scale) || canvas.height !== Math.round(h * scale)) { canvas.width = Math.round(w * scale); canvas.height = Math.round(h * scale); }
  pen.setTransform(scale, 0, 0, scale, 0, 0);
  pen.clearRect(0, 0, w, h);
  const soft = color("--soft"), line = color("--line");
  const end = frozenAt || (points.length ? points[points.length - 1].ms : 0), range = minutes * 60000;
  const left = 46, right = w - 8;
  const x = ms => right - (end - ms) * (right - left) / range;
  const panels = [
    { title: "Distance (m)", top: 22, bottom: h * 0.52, most: 12, step: 3, value: p => p.p ? p.d / 100 : null, presence: true },
    { title: "Energy of the strongest gate (dB, Report mode)", top: h * 0.52 + 34, bottom: h - 22, most: TOP_DB, step: 25, value: p => p.e } ];
  pen.font = "12px system-ui, sans-serif";
  pen.lineJoin = "round";
  const shown = points.filter(p => p.ms >= end - range && p.ms <= end);
  for (const panel of panels) {
    const y = v => panel.bottom - Math.min(v, panel.most) * (panel.bottom - panel.top) / panel.most;
    if (panel.presence) { // a band where someone is there
      pen.fillStyle = color("--present");
      for (let i = 0; i < shown.length; i++) {
        const p = shown[i], next = shown[i + 1];
        if (!p.p) continue;
        const to = next && next.ms - p.ms < 1500 ? next.ms : p.ms + 100;
        pen.fillRect(x(p.ms), panel.top, Math.max(1, x(to) - x(p.ms)), panel.bottom - panel.top);
      }
    }
    pen.fillStyle = soft;
    pen.textAlign = "left";
    pen.fillText(panel.title, left, panel.top - 8);
    pen.textAlign = "right";
    pen.strokeStyle = line;
    pen.lineWidth = 1;
    for (let v = 0; v <= panel.most; v += panel.step) {
      const at = Math.round(y(v)) + .5;
      pen.beginPath(); pen.moveTo(left, at); pen.lineTo(right, at); pen.stroke();
      pen.fillText(v, left - 8, at + 4);
    }
    pen.lineWidth = 2;
    pen.strokeStyle = color("--energy");
    pen.beginPath();
    let previous = null;
    for (const p of shown) {
      const v = panel.value(p);
      if (v === null || v === undefined) { previous = null; continue; }
      if (previous === null || p.ms - previous > 1500) { pen.moveTo(x(p.ms), y(v)); pen.lineTo(x(p.ms) + .1, y(v)); } // a gap in the data
      else pen.lineTo(x(p.ms), y(v));
      previous = p.ms;
    }
    pen.stroke();
  }
  pen.fillStyle = soft;
  for (let i = 0; i <= 4; i++) {
    const ago = range * (4 - i) / 4;
    pen.textAlign = i === 4 ? "right" : i === 0 ? "left" : "center";
    pen.fillText(ago ? "-" + ago / 1000 + " s" : frozenAt ? "paused" : "now", x(end - ago), h - 5);
  }

  let near = null;
  if (pointer !== null && pointer >= left && shown.length) {
    const ms = end - (right - pointer) * range / (right - left);
    near = shown.reduce((a, b) => Math.abs(b.ms - ms) < Math.abs(a.ms - ms) ? b : a);
    if (Math.abs(near.ms - ms) > range / 40) near = null;
  }
  $("tip").hidden = !near;
  if (!near) return;
  const at = Math.round(x(near.ms)) + .5;
  pen.strokeStyle = soft;
  pen.lineWidth = 1;
  pen.beginPath(); pen.moveTo(at, panels[0].top); pen.lineTo(at, panels[1].bottom); pen.stroke();
  $("tip").textContent = "";
  for (const text of [((near.ms - end) / 1000).toFixed(1) + " s",
    near.p === undefined ? "Presence not reported (Debug mode)" : near.p ? "Someone at " + metres(near.d) : "No one",
    "Strongest gate: " + (near.e === null || near.e === undefined ? "-" : near.e.toFixed(1) + " dB")])
    make("div", "", $("tip")).textContent = text;
  const width = $("tip").offsetWidth;
  $("tip").style.left = (at + width + 12 > w ? at - width - 10 : at + 10) + "px";
  $("tip").style.top = "28px";
}
canvas.onpointermove = canvas.onpointerdown = e => { pointer = e.offsetX; drawGraph(); };
canvas.onpointerleave = () => { pointer = null; drawGraph(); };
addEventListener("resize", drawGraph);
function showSpan() { all("#span button").forEach(b => b.setAttribute("aria-pressed", +b.dataset.minutes === minutes)); drawGraph(); }
all("#span button").forEach(b => b.onclick = () => { minutes = +b.dataset.minutes; remember("minutes", minutes); showSpan(); });
$("pauseGraph").onclick = () => {
  frozenAt = frozenAt || !points.length ? 0 : points[points.length - 1].ms;
  $("pauseGraph").textContent = frozenAt ? "Continue" : "Pause";
  $("pauseGraph").setAttribute("aria-pressed", !!frozenAt);
  drawGraph();
};

// ------------------------------------------------------------ raw data window

let terminal = recall("terminal", innerWidth > 620 ? "open" : "min"); // open, min, off
let terminalHeight = +recall("terminalHeight", 220);
let waiting = [];         // lines not shown yet
let linesPaused = false;
let bytes = [];           // received bytes that are not a complete frame yet
let byteTimes = [];       // when they arrived, ms of the ESP32
let others = [];          // received bytes that do not belong to any frame
let othersAt = 0, rawAt = 0, rateBytes = 0, shownChars = 0;

// the frames of the Rd-03: [header, footer, kind, fixed size (0: from the length field), longest]
const FRAMES = [
  [[0xAA, 0xBF, 0x10, 0x14], [0xFD, 0xFC, 0xFB, 0xFA], "map", 1288, 1288],
  [[0xF4, 0xF3, 0xF2, 0xF1], [0xF8, 0xF7, 0xF6, 0xF5], "data", 0, 74],
  [[0xFD, 0xFC, 0xFB, 0xFA], [0x04, 0x03, 0x02, 0x01], "answer", 0, 74]];
const hex = list => Array.from(list, b => b.toString(16).toUpperCase().padStart(2, "0")).join(" ");
const printable = b => b >= 0x20 && b < 0x7F;

function sendRawWish() { send("raw " + (terminal === "off" ? 0 : 1)); }
function addLine(ms, text, kind) { waiting.push([ms, text, kind]); if (waiting.length > MAX_LINES) waiting.shift(); }
function flushOthers() { if (others.length) addLine(othersAt, hex(others) + "  not a frame", "other"); others = []; }
function take(size, text, kind) {
  flushOthers();
  addLine(byteTimes[0], text, kind);
  bytes.splice(0, size);
  byteTimes.splice(0, size);
}

// cuts the received bytes into frames and text lines, one line each; every byte is shown
function cutFrames(all) {
  while (bytes.length) {
    const f = FRAMES.find(f => f[0].every((b, i) => i >= bytes.length || bytes[i] === b));
    if (f) {
      const size = f[3] || (bytes.length >= 6 ? bytes[4] + 256 * bytes[5] + 10 : 0);
      if (!all && (!size || (size <= f[4] && bytes.length < size))) return; // wait for the rest
      if (size && size <= f[4] && bytes.length >= size && f[1].every((b, i) => bytes[size - 4 + i] === b)) {
        take(size, hex(bytes.slice(0, size)) + (f[2] === "map" ? "  RDMap" : ""), f[2]);
        continue;
      }
    } else if (printable(bytes[0])) { // a text line of Normal mode: "ON", "OFF", "Range 123", ending with CR LF
      const end = bytes.findIndex(b => b === 0x0A);
      if (end < 0 && bytes.length < 24 && !all && bytes.every(b => printable(b) || b === 0x0D)) return;
      if (end > 0 && end < 24 && bytes.slice(0, end).every(b => printable(b) || b === 0x0D)) {
        const text = String.fromCharCode(...bytes.slice(0, end)).replace("\r", "");
        take(end + 1, hex(bytes.slice(0, end + 1)) + '  "' + text + '"', "data");
        continue;
      }
    }
    if (!others.length) othersAt = byteTimes[0];
    others.push(bytes.shift());
    byteTimes.shift();
    if (others.length >= 64) flushOthers();
  }
  if (all) flushOthers();
}
function receiveRaw(buffer) {
  const data = new Uint8Array(buffer), view = new DataView(buffer);
  for (let i = 0; i + 6 <= data.length;) {
    const kind = data[i], size = data[i + 1], ms = view.getUint32(i + 2, true), part = data.subarray(i + 6, i + 6 + size);
    if (kind === 0) { for (const b of part) { bytes.push(b); byteTimes.push(ms); } cutFrames(false); rateBytes += size; }
    else if (kind === 1) addLine(ms, hex(part), "sent"); // the radar may still finish its frame, so it is not cut here
    else { cutFrames(true); addLine(ms, view.getUint32(i + 6, true) + " bytes are missing, the connection is too slow", "other"); }
    i += 6 + size;
  }
  rawAt = performance.now();
  showLines();
}
function showLines() {
  if (terminal !== "open" || linesPaused || !waiting.length) return;
  const box = $("lines"), atEnd = box.scrollHeight - box.scrollTop - box.clientHeight < 30;
  const fresh = document.createDocumentFragment();
  for (const [ms, text, kind] of waiting) {
    const line = make("div", kind, fresh);
    make("i", "", line).textContent = (ms / 1000).toFixed(3).padStart(10) + ({ sent: "  send     ", answer: "  answer   ", other: "  ?        " }[kind] || "  data     ");
    line.append(text);
    shownChars += text.length + 21;
  }
  waiting = [];
  box.append(fresh);
  while (box.childElementCount > MAX_LINES || (shownChars > MAX_CHARS && box.childElementCount > 1)) { // the RDMaps are long
    shownChars -= box.firstChild.textContent.length;
    box.firstChild.remove();
  }
  if (atEnd) box.scrollTop = box.scrollHeight;
}
setInterval(() => {
  if (performance.now() - rawAt > 400 && bytes.length + others.length) { cutFrames(true); showLines(); } // nothing more is coming
}, 200);
setInterval(() => { $("rate").textContent = terminal === "off" ? "" : rateBytes + " bytes/s"; rateBytes = 0; }, 1000);

function showTerminal() {
  remember("terminal", terminal);
  remember("terminalHeight", terminalHeight);
  $("terminal").hidden = terminal === "off";
  $("showTerminal").hidden = terminal !== "off";
  $("terminal").classList.toggle("min", terminal === "min");
  terminalHeight = Math.max(110, Math.min(innerHeight * 0.8, terminalHeight));
  $("terminal").style.height = terminal === "open" ? terminalHeight + "px" : "auto";
  $("minTerminal").textContent = terminal === "min" ? "Open" : "Minimize";
  document.body.style.paddingBottom = terminal === "off" ? 0 : $("terminal").offsetHeight + "px";
  showLines();
  if (terminal === "open") $("lines").scrollTop = $("lines").scrollHeight;
}
function setTerminal(to) {
  const off = terminal === "off" || to === "off";
  terminal = to;
  if (off) { bytes = []; byteTimes = []; others = []; sendRawWish(); }
  showTerminal();
}
$("showTerminal").onclick = () => setTerminal("open");
$("minTerminal").onclick = () => setTerminal(terminal === "min" ? "open" : "min");
$("offTerminal").onclick = () => setTerminal("off");
$("clearLines").onclick = () => { waiting = []; $("lines").textContent = ""; shownChars = 0; };
$("pauseLines").onclick = () => {
  linesPaused = !linesPaused;
  $("pauseLines").textContent = linesPaused ? "Continue" : "Pause";
  $("pauseLines").setAttribute("aria-pressed", linesPaused);
  showLines();
};
$("showSent").onchange = () => $("lines").classList.toggle("hideSent", !$("showSent").checked);
$("copyLines").onclick = () => { // the modern clipboard function works only with https
  const text = make("textarea", "", document.body);
  text.value = all("#lines > div").filter(e => e.offsetParent).map(e => e.textContent).join("\n");
  text.select();
  const ok = document.execCommand("copy");
  text.remove();
  $("copyLines").textContent = ok ? "Copied" : "Not possible";
  setTimeout(() => $("copyLines").textContent = "Copy", 1500);
};
$("grip").onpointerdown = e => { $("grip").setPointerCapture(e.pointerId); e.preventDefault(); };
$("grip").onpointermove = e => { if ($("grip").hasPointerCapture(e.pointerId)) { terminalHeight = innerHeight - e.clientY; showTerminal(); } };
addEventListener("resize", showTerminal);

// ------------------------------------------------------------

showTheme();
showSpan();
showTerminal();
showMode();
showAuto();
showStatus();
connect();
</script>
</body>
</html>
)=====";
