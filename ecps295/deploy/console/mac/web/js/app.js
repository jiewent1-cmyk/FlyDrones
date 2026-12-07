// ECPS Console UI: wires the data link to the panels and the operator's controls.
import { Link } from "./link.js";
import { BrainView, behaviour } from "./brain.js";
import { EyesView } from "./eyes.js";
import { MapView } from "./map3d.js";
import { FlightView } from "./flight.js";
import { GpsView } from "./gps.js";
import { SysView, sysChecks } from "./sysmon.js";
import { L, lang, setLang, onLang, baseTitle } from "./i18n.js";

const $ = (id) => document.getElementById(id);
const link = new Link();
const brain = new BrainView($("brain"), $("raster"), $("motor"), $("tip"));
const eyes = new EyesView($("eyes"), $("camInfo"));
const flight = new FlightView($("adi"), $("tiles"), $("health"), $("chAlt"), $("chTick"));
const map = new MapView($("map3d"), $("mapwrap"), $("mapLegend"), onPick);
const gps = new GpsView($("gpsMap"), link, {
  base: $("gpsBase"), follow: $("gpsFollow"), home: $("gpsHome"), clear: $("gpsClear"), mission: $("gpsMission"),
  tracks: $("gpsTracks"), missionOn: $("gpsMissionOn"), values: $("gpsValues"), fix: $("gpsFix"),
  tiles: $("gpsTiles"), chip: $("gpsChip"), missionInfo: $("gpsMissionInfo"), missionList: $("gpsMissionList")
});
const sysView = new SysView($("pageSys"));
let tab = "main";

const MODES = { PATROL: ["大脑巡逻", "Brain patrol"], HOLD: ["悬停", "Hold"], GOTO: ["前往目标", "Go to goal"], MANUAL: ["手动", "Manual"], TRACK: ["跟踪目标", "Track target"], RTL: ["返航降落", "Return & land"], LAND: ["降落", "Land"] };
// target tracking (2026-10-18): the pilot's target layer states, and how the TICK reports them (trk, mk)
const TRK = { SEARCH: ["搜索中", "Searching"], APPROACH: ["接近中", "Approaching"], ARRIVED: ["已到达", "Arrived"], LOST: ["丢失", "Lost"], FAILED: ["没找到", "Not found"], FOLLOW: ["跟随", "Following"] };  // FOLLOW: the person layer (2026-12-06), the others are the marker's
const escapeHTML = (v) => String(v).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;", "'": "&#39;" })[c]);
const modeName = (m, raw = m) => (MODES[m] ? L(...MODES[m]) : String(raw));
const EKF_ORIGIN = [33.643, -117.842, 20.0];  // companion.yaml mavlink.ekf_origin (= the SITL home)
let S = null;          // native state (10 Hz)
let T = null;          // last companion TICK
let ST = null;         // last companion STATUS
let topo = null;       // companion TOPO (once per connection)
let mapHdr = null;     // header of the last MAP
let tickAt = 0;
let stAt = 0;          // arrival of the last STATUS (performance.now())
let stateAt = 0;
let uiDown = false;    // the page lost its WebSocket to the app
let armedAt = null, lastArmed = false, lastFlight = 0;
let wantHandover = localStorage.getItem("ecps.handover") || "hold";
let handoverSent = false;
const seenEv = new Set();
let maxEv = 0;

// ---------------------------------------------------------------- link events
link.addEventListener("state", (e) => {
  S = e.detail; stateAt = performance.now();
  followLang(S.settings);
  const fc = S.fc || {};
  if (fc.texts) for (const t of fc.texts) addLog(t[2] <= 3 ? "critical" : t[2] <= 4 ? "warn" : "info", t[1], t[3]);
  flight.push(fc, freshTick());
  gps.setState(fc);
  mapText();
  onState();
});
link.addEventListener("tick", (e) => { T = e.detail; tickAt = performance.now(); onTick(); });
link.addEventListener("status", (e) => { ST = e.detail; stAt = performance.now(); sysView.onSys(ST.sys); onStatus(); });
link.addEventListener("topo", (e) => { topo = e.detail; brain.setTopo(topo); topoText(); });
link.addEventListener("brain", (e) => { brain.onBrain(e.detail); eyes.onBrain(e.detail); });
link.addEventListener("cam", (e) => eyes.onCam(e.detail));
link.addEventListener("map", (e) => { map.onMap(e.detail); mapHdr = e.detail.hdr; mapText(); });
link.addEventListener("tof", (e) => map.onTof(e.detail));
link.addEventListener("ack", (e) => {
  const a = e.detail;
  if (!a.c || a.c === "stick" || a.c === "lang" || a.c === "tab") return;
  const what = a.op || a.c;
  if (a.op === "handover" && !a.ok && hoAsked === "track") sendHandover("hold");  // TRACK refused here: the safe choice
  $("ackTxt").textContent = L(`${what}：${a.ok ? "✓ 已确认" : "✕ " + (a.msg || "失败")}`, `${what}: ${a.ok ? "✓ acknowledged" : "✕ " + (a.msg || "failed")}`);
  if (!a.ok || a.msg) addLog(a.ok ? "info" : "warn", L("控制台", "Console"), L(`${what}：${a.ok ? "已确认" : "失败"} ${a.msg || ""}`, `${what}: ${a.ok ? "acknowledged" : "failed"} ${a.msg || ""}`));
});
link.addEventListener("event", (e) => addLog(e.detail.level === "critical" ? "critical" : e.detail.level, e.detail.src || L("控制台", "Console"), e.detail.text));
link.addEventListener("open", () => { uiDown = false; natLang = null; addLog("info", L("控制台", "Console"), L("界面已连接到应用", "UI connected to the app")); });
link.addEventListener("close", () => { uiDown = true; $("live").classList.remove("on"); $("live").textContent = L("界面断开", "UI LINK LOST"); });

function topoText() {
  if (!topo) return;
  const name = topo.name.replace("minifly-ecps-", "MiniFly "), nnz = topo.nnz.toLocaleString();
  $("brainName").textContent = L(`${name} · ${topo.n} 神经元`, `${name} · ${topo.n} neurons`);
  $("brainName").title = L(`${topo.n} 个神经元，${nnz} 条连接（${topo.pops.length} 个细胞群）`, `${topo.n} neurons, ${nnz} connections (${topo.pops.length} cell populations)`);
}

function mapText() {
  if (!mapHdr) return;
  const h = mapHdr, nv = h.nvox.toLocaleString(), cm = (h.res * 100).toFixed(0);
  const poseAge = map.poseAt ? (performance.now() - map.poseAt) / 1000 : null;
  $("mapInfo").textContent = L(`· ${nv} 个占据体素（${cm} cm）· 第 ${h.frames} 帧 ToF${poseAge == null ? "" : ` · 位姿 ${poseAge.toFixed(1)} s 前`}`,
    `· ${nv} voxels (${cm} cm) · ${h.frames} ToF frames${poseAge == null ? "" : ` · pose ${poseAge.toFixed(1)} s ago`}`);
}

// ---------------------------------------------------------------- state from the native side
function onState() {
  const fc = S.fc || {}, ecl = S.ecl || {}, sf = S.safety || {};
  const ok = ecl.connected || (fc.hb_age != null && fc.hb_age < 2);
  $("live").classList.toggle("on", !!ok);
  $("live").textContent = ok ? L("在线", "ONLINE") : L("离线", "OFFLINE");
  chips(fc, ecl);
  brain.level = ecl.connected ? ecl.level : null;
  eyes.level = ecl.connected ? ecl.level : null;
  authority(fc, ecl);
  battery(fc);
  armTimer(fc);
  estopBar(fc, sf);
  if (fc.sim && fc.sim[0] != null) {
    const n = (fc.sim[0] - EKF_ORIGIN[0]) * 111319.49, e = (fc.sim[1] - EKF_ORIGIN[1]) * 111319.49 * Math.cos((EKF_ORIGIN[0] * Math.PI) / 180);
    map.setTruth([n, e, fc.sim[2] - EKF_ORIGIN[2], fc.sim[3]]);
  } else map.setTruth(null);
  $("bRec").classList.toggle("on", !!(S.rec && S.rec.active));
  $("bRec").textContent = S.rec && S.rec.active ? L(`● 记录中 ${S.rec.MB} MB`, `● REC ${S.rec.MB} MB`) : L("● 记录", "● Record");
  $("fcLinkTxt").textContent = fc.link ? `MAVLink ${fc.link.host}:${fc.link.port} · ${fc.link.fps} ${L("帧/s", "msg/s")}` : "MAVLink —";
  if (!$("settings").classList.contains("on") && S.settings) fillSettings(S.settings);
  if (S.settings && S.settings.cam && S.settings.cam !== eyes.mode) setCam(S.settings.cam, false);  // the app's saved choice
  flight.render(fc, freshTick(), ST, ecl, S.app, sysNow());
  sysView.tick();
  dockState();
}

function chip(level, label, value, attrs = "") {
  const icon = { good: "●", warn: "▲", serious: "■", critical: "✕", off: "○" }[level];
  return `<div class="chip"${attrs}><span class="st ${level}">${icon}</span>${label} <b>${value}</b></div>`;
}

// values with a fixed width: the chips wrap in the header, so a value growing by one character could add a row and
// shift the whole page down (2026-10-19: RTT 6 <-> 19 ms and loss 2 <-> 1.9 % made the page jump up and down)
function fixw(text, width, left) {
  return `<span class="fixw${left ? " left" : ""}" style="min-width:${width}">${text}</span>`;
}

function chips(fc, ecl) {
  const out = [];
  const LV = L("极低,低,中,高", "very low,low,mid,high").split(",");
  const lv = ecl.level != null ? fixw(LV[ecl.level], L("2em", "8ch"), true) : "";
  const lvTxt = ecl.level != null ? L(` · 带宽${ecl.auto ? "自动" : ""}${lv}${ecl.forced ? "（急停）" : ""}`,
    ` · BW ${ecl.auto ? "auto " : ""}${lv}${ecl.forced ? " (E-stop)" : ""}`) : "";
  const slow = ecl.rtt_max != null && ecl.rtt_max > 400;
  out.push(chip(ecl.connected ? (slow ? "warn" : "good") : ecl.age != null ? "critical" : "off", L("机载遥测", "Telemetry"),
    ecl.connected ? `${fixw(ecl.rtt != null ? ecl.rtt.toFixed(0) : "?", "3ch")} ms${lvTxt}` : ecl.age != null ? L(`${ecl.age.toFixed(0)} s 无数据`, `no data for ${ecl.age.toFixed(0)} s`) : L("未连接", "not connected")));
  const hb = fc.hb_age;
  out.push(chip(hb == null ? "off" : hb < 1.5 ? "good" : hb < 3 ? "warn" : "critical", L("飞控", "FC"), hb == null ? L("无心跳", "no heartbeat")
    : hb > 2 ? L(`心跳过期 ${hb.toFixed(1)} s`, `stale heartbeat ${hb.toFixed(1)} s`)
    : `${fixw(fc.mode, "9ch", true)} · ${fixw(fc.armed ? L("解锁", "armed") : L("上锁", "disarmed"), L("2em", "8ch"), true)}`));
  const ch = fc.comp_hb_age;
  out.push(chip(ch == null ? "off" : ch < 1.5 ? "good" : "critical", L("机载心跳", "Companion HB"), ch == null ? "—" : `${fixw(ch.toFixed(1), "4ch")} s`));
  if (fc.link && fc.link.loss_pct != null) out.push(chip(fc.link.loss_pct < 2 ? "good" : fc.link.loss_pct < 10 ? "warn" : "serious", L("丢包", "Loss"), `${fixw(Number(fc.link.loss_pct).toFixed(1), "4ch")}%`));
  const k = sysNow();
  if (k) {
    const v = k.stale ? L("过期", "stale") : `${fixw(k.temp.tmax != null ? k.temp.tmax.toFixed(0) : "—", "2ch")}°C · CPU ${fixw(k.cpu.total != null ? k.cpu.total.toFixed(0) : "—", "3ch")}% · ${L("负载", "load")} ${fixw(k.load.l1 != null ? k.load.l1.toFixed(1) : "—", "4ch")}`;
    out.push(chip(k.level, L("机载电脑", "Companion PC"), v,
      ` data-goto="sys" title="${L("机载电脑（Orange Pi）的温度、CPU 占用和负载；点开看详情", "Companion computer (Orange Pi) temperature, CPU use and load; click for details")}"`));
  }
  $("chips").innerHTML = out.join("");
}

// Orange Pi load / temperature checks from the last STATUS (null before the first one)
function sysNow() { return ST && ST.sys ? sysChecks(ST.sys, sysView.trips, (performance.now() - stAt) / 1000) : null; }
$("chips").addEventListener("click", (e) => { const g = e.target.closest("[data-goto]"); if (g) { applyTab(g.dataset.goto); link.send({ c: "tab", name: g.dataset.goto }); } });

function freshTick() { return T && performance.now() - tickAt < 1500 ? T : null; }

function authority(fc, ecl) {
  const t = freshTick();
  let main = "—", sub = "";
  if (fc.hb_age == null || fc.hb_age > 3) {
    main = L("无飞控数据", "No FC data");
    sub = ecl.connected ? L("机载程序在线，飞控心跳缺失", "Companion online, no FC heartbeat") : L("检查 Pi 地址和端口", "Check the Pi address and ports");
  } else if (!fc.armed) {
    main = L("已上锁", "Disarmed");
    const ho = t ? modeName((t.ho || "").toUpperCase(), t.ho) : "";
    sub = t ? L(`交接后：${ho}`, `After hand-over: ${ho}`) : L("等待飞手解锁起飞", "Waiting for the pilot to arm and take off");
  } else if (fc.mode === "LAND") { main = L("降落中", "Landing"); sub = L("飞控 LAND", "FC in LAND"); }
  else if (t && t.ctl) {
    main = t.op === "PATROL" ? L("大脑驾驶", "Brain flying") : L(`控制台指引 · ${modeName(t.op)}`, `Console guidance · ${modeName(t.op)}`);
    sub = L("机载程序控制中（GUIDED）", "Companion in control (GUIDED)") + (t.guard ? " · " + t.guard : "");
  } else if (fc.mode === "GUIDED") {
    main = L("GUIDED · 未接管", "GUIDED · not in control");
    sub = t && t.es ? L("急停锁定中", "E-stop latched") : t && t.guard ? t.guard : L("机载程序未接管（高度 / 传感器 / 急停）", "Companion not in control (height / sensors / E-stop)");
  } else { main = L(`飞手 · ${fc.mode}`, `Pilot · ${fc.mode}`); sub = L("遥控器控制；拨到 GUIDED 交给机载程序", "RC in control; switch to GUIDED to hand over"); }
  $("authMain").textContent = main; $("authSub").textContent = sub;
}

function battery(fc) {
  const b = fc.bat, el = $("bat");
  if (!b || b[0] == null) { el.querySelector(".v").textContent = "— V"; el.className = "bat"; return; }
  const v = b[0], pct = b[2];
  // 2026-12-02: the companion's FC battery profile check ([state, FC profile, pack cells, V, reason]) when present
  const t = freshTick(), bp = t && t.bp;
  const cells = bp && bp[2] > 0 ? bp[2] : v < 9 ? 2 : v < 13 ? 3 : 4, per = v / cells;
  const blocked = !!bp && (bp[0] === "blocked" || bp[0] === "changed");
  const low = (pct != null && pct >= 0 && pct < 35) || per < 3.7, crit = blocked || (pct != null && pct >= 0 && pct < 25) || per < 3.55;
  el.className = "bat" + (crit ? " crit" : low ? " low" : "");
  const prof = bp ? (blocked ? L(" · 参数不符，禁止解锁", " · FC profile mismatch, arming blocked") : bp[1] ? ` · ${L("参数", "FC")} ${bp[1]}` : "") : "";
  el.querySelector(".v").textContent = `${v.toFixed(2)} V ${cells}S${pct != null && pct >= 0 ? ` ${pct}%` : ""}${crit ? " ✕" : low ? " ▲" : ""}${prof}`;
  el.title = bp ? `${bp[0]}: ${bp[4]}` : "";
}

function armTimer(fc) {
  const now = performance.now() / 1000;
  if (fc.armed && !lastArmed) armedAt = now;
  if (!fc.armed && lastArmed && armedAt) lastFlight = now - armedAt;
  lastArmed = !!fc.armed;
  const s = fc.armed && armedAt ? now - armedAt : lastFlight;
  $("ftime").textContent = `${String(Math.floor(s / 60)).padStart(2, "0")}:${String(Math.floor(s % 60)).padStart(2, "0")}`;
}

function estopBar(fc, sf) {
  const bar = $("estopBar"), t = freshTick();
  const parts = [];
  let ok = true;
  if (sf.kill) {
    parts.push(sf.kill.abandoned ? L(`✕ 停止重发：飞控未确认停桨`, `✕ Resending stopped: motor kill unconfirmed by FC`)
      : sf.kill.confirmed ? L(`✓ 已停桨（飞控确认上锁，用时 ${sf.kill.after} s）`, `✓ Motors stopped (the FC confirmed the disarm after ${sf.kill.after} s)`)
      : L(`✕ 停桨中：强制上锁已发送 ${sf.kill.t} s，等待飞控确认…`, `✕ Kill: sending force disarm for ${sf.kill.t} s, waiting for the FC…`));
    ok = ok && sf.kill.confirmed;
  }
  if (sf.land) {
    let s = sf.land.abandoned ? L(`✕ 停止重发：飞控未确认降落`, `✕ Resending stopped: landing unconfirmed by FC`)
      : sf.land.confirmed ? L(`✓ 紧急降落：飞控已确认（${sf.land.after} s）`, `✓ Emergency land: confirmed by the FC (${sf.land.after} s)`)
      : L(`✕ 紧急降落：LAND 已发送 ${sf.land.t} s，等待飞控确认…`, `✕ Emergency land: sending LAND for ${sf.land.t} s, waiting for the FC…`);
    if (sf.land.confirmed && fc.hb_age != null && fc.hb_age <= 2 && fc.armed && fc.mode !== "LAND") s += L(` · 飞手已改为 ${fc.mode}`, ` · the pilot switched to ${fc.mode}`);
    parts.push(s); ok = ok && sf.land.confirmed;
  }
  if (t && t.es) parts.push(L(`机载程序急停锁：${t.es === 2 ? "停桨" : "降落"}（解除前不会再接管）`, `Companion E-stop latch: ${t.es === 2 ? "kill" : "land"} (no take-over until reset)`));
  if (!parts.length) { bar.className = "estopBar"; $("estopText").textContent = ""; return; }
  bar.className = "estopBar on" + (ok && !sf.kill?.abandoned && !sf.land?.abandoned ? " ok" : "");
  $("estopText").textContent = parts.join(" · ");
  const st = $("bStopSend");
  const landDone = !sf.land || sf.land.confirmed || sf.land.abandoned;
  const killDone = !sf.kill || sf.kill.confirmed || sf.kill.abandoned;
  st.hidden = ok || (landDone && killDone);
  st.textContent = L("停止重发", "Stop resending");
  const r = $("bReset"); r.textContent = L("解除急停", "Reset E-stop");
}
$("bReset").onclick = () => {
  const armed = !!(S && S.fc && S.fc.armed), fresh = !!(S && S.fc && S.fc.hb_age != null && S.fc.hb_age < 2);
  if (!fresh) return addLog("critical", L("控制台", "Console"), L("飞控状态过期，无法解除急停", "FC state is stale; E-stop reset refused"));
  const q = armed ? L("飞控仍处于解锁状态。强制解除急停锁？", "The FC is still armed. Force-reset the E-stop latch?") : L("解除急停锁？", "Reset the E-stop latch?");
  if (confirm(q)) link.send({ c: "estop_reset", force: !!armed });
};
$("bStopSend").onclick = () => link.send({ c: "estop_stop" });

// ---------------------------------------------------------------- companion TICK / STATUS
function onTick() {
  map.onTick(T);
  mapText();
  tickText();
  trkChip(T);
  if (T.ho) handoverSent = true;
}

function tickText() {
  const b = behaviour(T);
  const op = T.op;
  const controlled = T.ctl && op !== "PATROL" && op !== "GOTO" && op !== "TRACK" && op !== "RTL";
  const title = controlled ? modeName(op) : b.name;
  const detail = controlled ? L("控制台指令替换了大脑的输出（大脑仍在运行）", "the console overrides the brain (still running)")
    : T.ctl ? (op === "GOTO" ? (T.route ? L(`航线：航点 ${(T.ri || 0) + 1} / ${T.route.length}${T.plan ? "（绕障规划 + 大脑避障）" : "（航点层：大脑 + 目标偏置）"}`, `route: waypoint ${(T.ri || 0) + 1} of ${T.route.length}${T.plan ? " (planned around obstacles)" : " (brain + waypoint bias)"}`)
      : T.plan ? L("前往目标（绕障规划 + 大脑避障）", "to the goal: planned around obstacles")
      : L("前往目标（航点层：大脑 + 目标偏置）", "to the goal: brain + waypoint bias"))
    : op === "TRACK" ? (isPerson(T) ? L("跟随行人（搜索、面向、保持距离；大脑的逃逸仍优先）", "following a person: search, face them, keep the distance (the brain's escapes still win)")
      : L("跟踪目标（目标层：搜索、接近、面向标记，大脑的逃逸仍优先）", "tracking: search, approach, face the marker (the brain's escapes still win)"))
    : op === "RTL" ? L("返航（航点层飞回起飞点，到达后悬停再降落）", "returning: waypoint layer to the take-off point, hover, then land")
    : L("大脑驾驶", "brain flying")) : L("未接管：仅显示大脑会怎么做", "not in control: what the brain would do");
  const name = document.createElement("span"); name.textContent = title;
  const small = document.createElement("small"); small.textContent = detail;
  $("gname").replaceChildren(name, small);
  $("chain").textContent = b.chain + (T.illm ? L(` · 错觉：${T.illm}`, ` · illusion: ${T.illm}`) : "");
  $("tclock").textContent = `t ${T.t != null ? T.t.toFixed(1) : "—"} s`;
}

const SRC = { target: ["跟踪", "Tracking"], rtl: ["返航", "Return"], watchdog: ["看门狗", "Watchdog"], guard: ["传感器守护", "Sensor guard"], governor: ["安全调速", "Governor"], brain: ["大脑", "Brain"], operator: ["指引", "Guidance"], console: ["链路", "Link"] };
function onStatus() {
  if (ST.limits) map.setLimits(ST.limits);
  map.setTrack(!!ST.marker);
  for (const e of ST.events || []) {
    const [id, , src, text] = e;
    if (id < maxEv - 50) { seenEv.clear(); maxEv = 0; }  // a new companion run: ids restart
    if (seenEv.has(id)) continue;
    seenEv.add(id); maxEv = Math.max(maxEv, id);
    const lvl = /stop|LAND|lost|stale|refused|KILL|land/i.test(text) ? "warn" : "info";
    addLog(lvl, SRC[src] ? L(...SRC[src]) : src, zh(text));
  }
}

// ---------------------------------------------------------------- commands
function cmd(op, args = {}) { return link.send({ c: "cmd", op, ...args }); }
let hoAsked = "";  // the last hand-over mode asked for (a refused TRACK falls back to HOLD)
function sendHandover(mode) { hoAsked = mode; cmd("handover", { mode }); }

document.querySelectorAll("[data-op]").forEach((b) => (b.onclick = () => cmd(b.dataset.op)));
$("bLand").onclick = () => link.send({ c: "land" });
$("bEland").onclick = () => link.send({ c: "estop", level: 1 });
$("bHome").onclick = () => cmd("goto", { x: 0, y: 0 });
$("bManual").onclick = () => cmd("manual", { on: !(T && T.opm === "MANUAL") });
$("bTrack").onclick = () => cmd("track");
$("bRtl").onclick = () => cmd("rtl");
let picking = false, pickPts = [];
const ROUTE_MAX = 20;
$("bPick").onclick = () => setPicking(!picking);
function setPicking(on) {
  picking = on; map.setPicking(on);
  $("bPick").classList.toggle("on", on); $("pickHint").classList.toggle("on", on);
  pickPts = [];
  if (!on) $("goalChip").classList.remove("on");
}
// 2026-10-21 multi-waypoint route: every click adds a waypoint; one point = goto, several = route (flown in order)
function routeChip(warn) {
  const chipEl = $("goalChip");
  chipEl.classList.add("on");
  let len = 0, prev = map.pose ? [map.pose.n, map.pose.e] : [0, 0];
  for (const p of pickPts) { len += Math.hypot(p[0] - prev[0], p[1] - prev[1]); prev = p; }
  const w = warn ? `<span style="color:#ec835a">${warn}</span> ` : "";
  if (!pickPts.length) { chipEl.innerHTML = w || L("点击地面添加航点", "Click the ground to add waypoints"); return; }
  const last = pickPts[pickPts.length - 1];
  const what = pickPts.length === 1 ? `${L("目标", "Goal")} N ${last[0].toFixed(2)} · E ${last[1].toFixed(2)}`
    : `${L("航线", "Route")} ${pickPts.length} ${L("个航点", "waypoints")} · ${len.toFixed(1)} m`;
  chipEl.innerHTML = `${w}${what} <button class="g" id="bGo">${L("✓ 出发", "✓ Go")}</button><button class="icon" id="bUndo" title="${L("撤销上一个航点", "Remove the last waypoint")}">↶</button><button class="icon" id="bNo">✕</button>`;
  $("bGo").onclick = () => {
    if (pickPts.length === 1) cmd("goto", { x: pickPts[0][0], y: pickPts[0][1] });
    else cmd("route", { pts: pickPts.map((p) => [p[0], p[1]]) });
    setPicking(false);
  };
  $("bUndo").onclick = () => { pickPts.pop(); map.setPickPoints(pickPts); routeChip(); };
  $("bNo").onclick = () => setPicking(false);
}
function onPick(n, e) {
  const lim = (ST && ST.limits && ST.limits.goto_limit_m) || 1.6;
  const r = Math.hypot(n, e);
  if (r > lim) { routeChip(L(`■ 超出目标点范围（${r.toFixed(2)} m > ${lim} m）`, `■ Outside the goal range (${r.toFixed(2)} m > ${lim} m)`)); return; }
  if (pickPts.length >= ROUTE_MAX) { routeChip(L(`■ 最多 ${ROUTE_MAX} 个航点`, `■ At most ${ROUTE_MAX} waypoints`)); return; }
  pickPts.push([+n.toFixed(2), +e.toFixed(2)]);
  map.setPickPoints(pickPts);
  routeChip();
}
document.querySelectorAll("[data-ho]").forEach((b) => (b.onclick = () => {
  wantHandover = b.dataset.ho; localStorage.setItem("ecps.handover", wantHandover); sendHandover(wantHandover);
}));
document.querySelectorAll("[data-view]").forEach((b) => (b.onclick = () => {
  document.querySelectorAll("[data-view]").forEach((x) => x.classList.toggle("on", x === b)); map.setView(b.dataset.view);
}));
$("trailClear").onclick = () => map.clearTrail();
const CAMS = { brain: ["大脑视角", "Brain view"], color: ["彩色", "Color"], off: ["关", "Off"] };
function setCam(mode, send = true) {
  document.querySelectorAll("[data-cam]").forEach((x) => x.classList.toggle("on", x.dataset.cam === mode));
  eyes.mode = mode;
  $("camLabel").textContent = CAMS[mode] ? L(...CAMS[mode]) : mode;
  if (send) link.send({ c: "cam", mode });
}
document.querySelectorAll("[data-cam]").forEach((b) => (b.onclick = () => setCam(b.dataset.cam)));

// ---------------------------------------------------------------- pages: 主界面 / GPS 地图
function applyTab(name) {
  tab = name === "gps" || name === "sys" ? name : "main";
  $("pageMain").classList.toggle("on", tab === "main");
  $("pageGps").classList.toggle("on", tab === "gps");
  $("pageSys").classList.toggle("on", tab === "sys");
  if (tab === "sys") sysView.show(); else sysView.hide();
  document.querySelectorAll("[data-tab]").forEach((b) => b.classList.toggle("on", b.dataset.tab === tab));
  if (tab === "gps") gps.show(); else gps.hide();
}
document.querySelectorAll("[data-tab]").forEach((b) => (b.onclick = () => { applyTab(b.dataset.tab); link.send({ c: "tab", name: b.dataset.tab }); }));
// the native side (menu 显示 → GPS 地图) tells the page which page is up
link.addEventListener("tab", (e) => applyTab(e.detail && e.detail.name));
applyTab("main");

// kill: hold 1.5 s
(() => {
  const btn = $("bKill"), ring = $("killRing");
  let t0 = null, raf = 0;
  const stop = () => { t0 = null; cancelAnimationFrame(raf); ring.style.width = "0"; };
  const step = () => {
    if (t0 == null) return;
    const f = (performance.now() - t0) / 1500;
    ring.style.width = `${Math.min(100, f * 100)}%`;
    if (f >= 1) { stop(); link.send({ c: "estop", level: 2 }); addLog("critical", L("控制台", "Console"), L("停桨：已按住 1.5 s", "Kill: held for 1.5 s")); return; }
    raf = requestAnimationFrame(step);
  };
  btn.addEventListener("pointerdown", (e) => { e.preventDefault(); t0 = performance.now(); step(); });
  for (const ev of ["pointerup", "pointerleave", "pointercancel"]) btn.addEventListener(ev, stop);
})();

// illusions (FlyDrones gestures): held buttons, re-sent at 5 Hz
(() => {
  let held = null, timer = 0;
  const send = () => { if (held) cmd("gesture", { name: held }); };
  document.querySelectorAll("[data-g]").forEach((b) => {
    b.addEventListener("pointerdown", () => {
      held = b.dataset.g; b.classList.add("on"); send();
      clearInterval(timer); timer = setInterval(send, 200);
      if (held === "rush") { clearInterval(timer); setTimeout(() => { b.classList.remove("on"); held = null; }, 300); }
    });
    for (const ev of ["pointerup", "pointerleave"]) b.addEventListener(ev, () => {
      if (held && held !== "rush") { clearInterval(timer); cmd("gesture", { name: "none" }); }
      held = null; b.classList.remove("on");
    });
  });
})();

// keyboard: shortcuts + manual sticks (Esc is handled natively: emergency LAND)
const keys = new Set();
window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT" || e.target.isContentEditable || $("settings").classList.contains("on") || e.metaKey || e.ctrlKey) return;
  const k = e.key.toLowerCase();
  const manual = T && T.opm === "MANUAL";
  if (manual && "wasdqerf".includes(k) && k.length === 1) { keys.add(k); e.preventDefault(); return; }
  if (e.repeat) return;
  if (k === "h") cmd("hold");
  else if (k === "p") cmd("patrol");
  else if (k === "g") setPicking(!picking);
  else if (k === "b") cmd("goto", { x: 0, y: 0 });
  else if (k === "m") $("bManual").onclick();
  else if (k === "t") cmd("track");
  else if (k === "u") cmd("rtl");
  else if (k === "l") link.send({ c: "land" });
});
window.addEventListener("keyup", (e) => keys.delete(e.key.toLowerCase()));
window.addEventListener("blur", () => keys.clear());
setInterval(() => {
  if (!(T && T.opm === "MANUAL")) return;
  const a = (p, n) => (keys.has(p) ? 1 : 0) - (keys.has(n) ? 1 : 0);
  link.send({ c: "stick", f: a("w", "s"), l: a("e", "q"), y: a("d", "a"), z: a("r", "f") });
}, 100);

function dockState() {
  const t = freshTick(), ecl = (S && S.ecl) || {};
  const on = !!ecl.connected;
  const pose = t && t.tel && t.tel[0] != null;
  const ctl = !!(t && t.ctl);
  document.querySelectorAll("#dock button.g").forEach((b) => {
    b.disabled = !on || !ctl;
    b.title = baseTitle(b) + (on && !ctl ? L("（机载程序接管后可用：飞手起飞并拨到 GUIDED）", " (once the companion is in control: the pilot takes off and switches to GUIDED)") : "");
  });
  $("bPick").disabled = !on || !ctl || !pose; $("bHome").disabled = !on || !ctl || !pose;
  const mk = ST && ST.marker, det = !!(mk && mk.detector);  // marker: null = no target layer in this runtime
  const mkPerson = !!(mk && mk.kind === "person");  // the layer follows a person, not an ArUco marker
  $("bTrack").hidden = !mk;
  $("bTrack").disabled = !on || !ctl || !pose || !det;
  if (mk) {
    const base = mkPerson ? L("跟随行人：原地转动搜索，找到后飞过去并保持距离（仍经过安全盾和围栏）", "Follow a person: search by turning on the spot, then fly to them and keep the distance (still through the shield and the geofence)") : baseTitle($("bTrack"));
    const noDet = mkPerson ? L("（机载程序没有行人检测：hw 配置 person.enabled、模型文件、相机）", " (no person detector on the companion: hw config person.enabled, model file, camera)") : L("（机载程序没有标记检测：hw 配置 marker.enabled、相机）", " (no marker detector on the companion: hw config marker.enabled, camera)");
    $("bTrack").title = base + (det ? "" : noDet);
  }
  const hoT = document.querySelector('[data-ho="track"]');
  hoT.hidden = !mk; hoT.disabled = !det;
  $("bLand").disabled = false;
  const opm = t ? t.opm : null;
  document.querySelectorAll("[data-op]").forEach((b) => b.classList.toggle("on", ctl && opm === b.dataset.op.toUpperCase()));
  $("bManual").classList.toggle("on", ctl && opm === "MANUAL");
  $("bTrack").classList.toggle("on", ctl && opm === "TRACK");
  $("bRtl").classList.toggle("on", ctl && opm === "RTL");
  $("bRtl").disabled = !on || !ctl || !pose;
  $("bPick").classList.toggle("on", picking || (ctl && opm === "GOTO"));
  document.querySelectorAll("[data-ho]").forEach((b) => b.classList.toggle("on", t && (t.ho || "").toLowerCase() === b.dataset.ho));
  const ho = t ? modeName((t.ho || "").toUpperCase(), t.ho) : "";
  $("modeNow").textContent = !t ? (on ? L("等待数据", "Waiting for data") : L("未连接", "Not connected")) : t.ctl ? modeName(t.opm) : L(`待交接 → ${ho}`, `Standby → ${ho}`);
  $("modeNote").textContent = t ? (t.ctl ? (t.opm === "TRACK" && t.trk ? trkText(t) : t.gnote || zh(t.note || "")) : t.hw ? hwHint(t) : L("飞手起飞后拨到 GUIDED 即交接", "Hand-over: switch to GUIDED")) : "";
  $("manualHint").textContent = opm === "MANUAL" ? L("手动：W/S 前后 · A/D 偏航 · Q/E 平移 · R/F 升降（松开 = 悬停）", "Manual: W/S fwd/back · A/D yaw · Q/E sideways · R/F up/down (release = hover)") : "";
  document.querySelectorAll("[data-g]").forEach((b) => (b.disabled = !(on && t && t.op === "PATROL")));
}

// ---------------------------------------------------------------- target tracking: state text and the map chip
function side(b) { return b >= 0 ? L(`右 ${b.toFixed(0)}°`, `${b.toFixed(0)}° right`) : L(`左 ${(-b).toFixed(0)}°`, `${(-b).toFixed(0)}° left`); }
// the target is a person, not an ArUco marker (2026-12-06): the layer says so (t.trk.k / ST.marker.kind)
function isPerson(t) { return !!(t && t.trk && t.trk.k === "person") || !!(ST && ST.marker && ST.marker.kind === "person"); }
// the person the layer follows: t.pp = [x0, y0, x1, y1, range m or null, bearing deg, score, followed]
function followedPerson(t) { for (const p of (t && t.pp) || []) if (p && p[7]) return p; return null; }
function personSeen(p) {
  const rng = p[4] != null && Number.isFinite(p[4]) ? ` · ${p[4].toFixed(2)} m` : "";
  const brg = p[5] != null && Number.isFinite(p[5]) ? ` · ${side(p[5])}` : "";
  return L(`行人${rng}${brg}`, `person${rng}${brg}`);
}
function trkText(t) {
  const k = t.trk, m = t.mk;
  const person = isPerson(t);
  let seen = "";
  if (person) { const p = followedPerson(t); if (p) seen = personSeen(p); }
  else if (m) seen = L(`标记 ${m[0]} · ${m[1].toFixed(2)} m · ${side(m[2])}`, `marker ${m[0]} · ${m[1].toFixed(2)} m · ${side(m[2])}`);
  if (!k) return seen ? L(`看到${seen}`, `In view: ${seen}`) : "";
  const ss = ST && ST.marker && ST.marker.search_s;
  const clock = k.st === "SEARCH" && k.ts != null ? ` ${Math.round(k.ts)}${ss ? "/" + Math.round(ss) : ""} s` : "";
  const gone = person ? L(" · 行人不在视野内", " · person not in view") : L(" · 标记不在视野内", " · marker not in view");
  return `${TRK[k.st] ? L(...TRK[k.st]) : k.st}${clock}${seen ? " · " + seen : k.st === "SEARCH" ? "" : gone}`;
}
function trkChip(t) {
  const el = $("trkChip"), s = t ? trkText(t) : "";
  el.classList.toggle("on", !!s);
  if (!s) return;
  const fx = t.trk && t.trk.fx ? L(` · 定位 ${t.trk.fx} 次`, ` · ${t.trk.fx} fixes`) : "";
  el.innerHTML = `<span class="dot">◆</span><span></span>`;
  el.lastChild.textContent = (t.trk && !isPerson(t) ? L("跟踪 · ", "Track · ") : "") + s + fx;
}

// ---------------------------------------------------------------- settings
function fillSettings(s) {
  $("sHost").value = s.host; $("sEcl").value = s.ecl; $("sMav").value = s.mav;
  $("sStreams").checked = !!s.streams; $("sRecAuto").checked = !!s.rec_auto; $("sRecStreams").checked = s.rec_streams !== false;
  $("sCamHz").value = String(Math.round(s.cam_hz || 5));
  $("sEclKey").placeholder = s.eclKeySet ? L("已保存到钥匙串（留空保持不变）", "Saved in Keychain (blank keeps it)") : L("必填：从 Pi 安全复制 console.key 并 base64 编码", "Required: securely copy Pi console.key and base64 encode it");
  $("sBw").value = String(s.bw == null ? -1 : s.bw);
}
$("bSettings").onclick = () => { keys.clear(); if (S) fillSettings(S.settings); $("settings").classList.add("on"); };
$("bSetClose").onclick = () => $("settings").classList.remove("on");
$("bConnect").onclick = () => {
  link.send({ c: "connect", host: $("sHost").value.trim(), ecl: +$("sEcl").value, mav: +$("sMav").value, eclKey: $("sEclKey").value.trim() });
  $("sEclKey").value = "";
  link.send({ c: "streams", on: $("sStreams").checked });
  link.send({ c: "rec", auto: $("sRecAuto").checked, streams: $("sRecStreams").checked });
  link.send({ c: "cam", hz: +$("sCamHz").value, color_w: +$("sColorW").value });
  link.send({ c: "bw", lvl: +$("sBw").value });
  $("settings").classList.remove("on");
  seenEv.clear(); maxEv = 0; handoverSent = false;
  addLog("info", L("控制台", "Console"), L(`连接 ${$("sHost").value.trim()}`, `Connecting to ${$("sHost").value.trim()}`));
};
$("bRec").onclick = () => link.send({ c: "rec", on: !(S && S.rec && S.rec.active) });

// ---------------------------------------------------------------- language (the app keeps it: menu 显示 → 语言, or the header switch)
let natLang = null;  // the app's language as its last state reported it
function followLang(s) {
  if (!s || !s.lang || s.lang === natLang) return;
  natLang = s.lang;
  if (s.lang !== lang) setLang(s.lang);
}
document.querySelectorAll("[data-lang]").forEach((b) => (b.onclick = () => {
  if (b.dataset.lang === lang) return;
  setLang(b.dataset.lang);
  link.send({ c: "lang", lang: b.dataset.lang });
}));
// what the static switch in i18n.js does not reach: texts the scripts wrote, charts, the map legend
function relabel() {
  document.querySelectorAll("[data-lang]").forEach((b) => b.classList.toggle("on", b.dataset.lang === lang));
  topoText(); mapText(); setCam(eyes.mode, false); map.drawLegend(); flight.relabel(); gps.relabel(); sysView.relabel();
  $("ackTxt").textContent = "";
  if (T) tickText();
  if (S && !uiDown) onState();
  if (uiDown) $("live").textContent = L("界面断开", "UI LINK LOST");
}
onLang(relabel);
relabel();

// ---------------------------------------------------------------- companion texts -> Chinese (in English they stay as sent)
const ZH = [
  [/^escape: ([\w ]+?)(, saccade (left|right))?$/, (m) => `逃逸触发：${{ brake: "刹车", retreat: "MDN 后退", blank: "无纹理", loom: "逼近" }[m[1]] || m[1]}${m[3] ? `，向${m[3] === "left" ? "左" : "右"}扫视` : ""}`],
  [/^mode (\w+)(?: \((.*)\))?$/, (m) => `模式 → ${modeName(m[1])}${m[2] ? `（${zh(m[2])}）` : ""}`],
  [/^hand-over mode (\w+)$/, (m) => `交接后模式 → ${modeName(m[1])}`],
  [/^hand-over$/, () => "交接"],
  [/^(.*) connected from (.*)$/, (m) => `${m[1]} 已连接（${m[2]}）`],
  [/^link lost$/, () => "控制台链路中断"], [/^link restored$/, () => "控制台链路恢复"],
  [/^console link lost$/, () => "控制台链路中断"],
  [/^EMERGENCY STOP: (LAND|KILL MOTORS) \((.*)\)$/, (m) => `急停：${m[1] === "LAND" ? "降落" : "停桨"}（${m[2]}）`],
  [/^emergency stop$/, () => "急停"],
  [/^emergency stop reset \((.*)\)$/, (m) => `急停锁已解除（${m[1]}）`],
  [/^camera stale -> (hover|land)$/, (m) => `相机数据中断 → ${m[1] === "hover" ? "悬停" : "降落"}`],
  [/^height source stale -> (hover|land)$/, (m) => `路线B 高度源中断 → ${m[1] === "hover" ? "悬停" : "降落"}`],
  [/^ToF (\w+) stale \((.*)\) -> (hover|land)$/, (m) => `ToF ${m[1] === "front" ? "前" : m[1] === "rear" ? "后" : m[1]} 中断 → ${m[3] === "hover" ? "悬停" : "降落"}`],
  [/^hand-over refused: (.*)$/, (m) => `拒绝交接：${zh(m[1])}`],
  [/^hand-over waiting: (.*)$/, (m) => `等待交接：${hwZh(m[1])}`],
  [/^ToF (\w+) invalid \((\d+) zones\)$/, (m) => `ToF ${m[1] === "front" ? "前" : m[1] === "rear" ? "后" : m[1]} 有效区太少（${m[2]} 区）`],
  [/^flight time (\d+) s -> hover, pilot takes over$/, (m) => `飞行 ${m[1]} s 到时 → 悬停，请飞手接管`],
  [/^waypoint (\d+) (reached|skipped)$/, (m) => `航点 ${m[1]} ${m[2] === "reached" ? "已到达" : "已跳过（无进展）"}`],
  [/^waypoints: done -> hover$/, () => "航点完成 → 悬停"],
  [/^goal (reached|skipped|done) \(EKF distance (.*) m\)$/, (m) => `目标${{ reached: "已到达", skipped: "未能到达（已跳过）", done: "完成" }[m[1]]}（EKF 距离 ${m[2]} m）`],
  [/^goal ([-+\d.]+), ([-+\d.]+)( via the waypoint layer)?$/, (m) => `目标 N ${m[1]} · E ${m[2]}${m[3] ? "（航点层）" : ""}`],
  [/^route (\d+) waypoints to ([-+\d.]+), ([-+\d.]+)( via the waypoint layer| around obstacles)?$/, (m) => `航线 ${m[1]} 个航点，终点 N ${m[2]} · E ${m[3]}${m[4] ? (m[4].includes("around") ? "（绕障规划）" : "（航点层）") : ""}`],
  [/^goal ([-+\d.]+), ([-+\d.]+) around obstacles$/, (m) => `目标 N ${m[1]} · E ${m[2]}（绕障规划）`],
  [/^waypoint (\d+) of (\d+) reached(?: \(([\d.]+) m\))?$/, (m) => `到达航点 ${m[1]} / ${m[2]}${m[3] ? `（${m[3]} m）` : ""}`],
  [/^waypoint (\d+) of (\d+) skipped \(no progress, ([\d.]+) m\)$/, (m) => `航点 ${m[1]} / ${m[2]} 已跳过（长时间没有进展，还差 ${m[3]} m）`],
  [/^waypoint (\d+) moved ([\d.]+) m clear of an obstacle$/, (m) => `航点 ${m[1]} 离障碍太近，已挪开 ${m[2]} m`],
  [/^waypoint (\d+): no path yet \((.*)\), flying straight$/, (m) => `航点 ${m[1]}：暂时规划不出路径（${m[2]}），先直飞`],
  [/^waypoint (\d+): path crosses low boxes \(no other way\)$/, (m) => `航点 ${m[1]}：没有别的路，路径要从低矮箱子上方经过`],
  [/^waypoint (\d+): new path, (\d+) detour point\(s\), ([\d.]+) m$/, (m) => `航点 ${m[1]}：发现障碍，重新规划（${m[2]} 个绕行点，${m[3]} m）`],
  [/^route done$/, () => "航线完成"], [/^goal reached$/, () => "已到达目标点"], [/^console: planning$/, () => "控制台：规划路径中"],
  [/^goto timeout$/, () => "前往超时"], [/^arrived \((.*)\)$/, (m) => `到达（${m[1]}）`],
  [/^illusion (\w+)$/, (m) => `错觉刺激：${{ palm: "手掌（爬升）", drop: "放下（下降）", left: "左转", right: "右转", rush: "逼近", fist: "静止" }[m[1]] || m[1]}`],
  [/^fence: turning back$/, () => "围栏：掉头"],
  [/^net ahead(?: ([\d.]+) m)?( \(observe only\))?$/, (m) => `前方阻拦网${m[1] ? ` ${m[1]} m` : ""}${m[2] ? "（只记录，不动作）" : ""}`],
  [/^net: turning back$/, () => "阻拦网：掉头"], [/^net turn-back$/, () => "阻拦网：掉头"],
  [/^net ahead: forward blocked$/, () => "前方阻拦网：禁止前进"],
  [/^target search$/, () => "搜索目标（原地转动）"], [/^target not found$/, () => "没找到目标 → 悬停"], [/^target: facing$/, () => "面向目标悬停"],
  [/^target: holding$/, () => "面向目标并保持距离"], [/^target: escape ignored$/, () => "忽略逃逸：前方逼近的是目标标记"],
  [/^target: person close \(([\d.]+) m\)$/, (m) => `有人靠近（${m[1]} m）`],
  [/^target: (\w+)(?: \((.*)\))?$/, (m) => `目标跟踪：${{ search: "搜索", approach: "接近", arrived: "已到达", lost: "丢失", failed: "没找到", off: "停止", follow: "跟随" }[m[1]] || m[1]}${m[2] ? `（${trkWhy(m[2])}）` : ""}`],
  // the person layer's notes (2026-12-06)
  [/^person: following$/, () => "跟随行人"], [/^person: holding$/, () => "保持距离"], [/^person: backing off$/, () => "有人靠近，后退"],
  [/^person: someone ahead$/, () => "前方有人，不前进"], [/^person: lost$/, () => "行人丢失，原地面向"],
  [/^person: detector slow$/, () => "检测太慢，只面向不靠近"],
  [/^target: search: somebody ahead -> staying here$/, () => "搜索：前方有人，留在原地"],
  [/^target: search: detector slow -> staying here$/, () => "搜索：检测太慢，留在原地"],
  [/^tracking did not start$/, () => "跟踪没能启动"],
  [/^rtl: returning home(?: \((.*)\))?$/, (m) => `返航：飞回起飞点${m[1] ? `（${rtlWhy(m[1])}）` : ""}`],
  [/^rtl: home \(([\d.]+) m\), settling$/, (m) => `返航：已到起飞点（${m[1]} m），悬停稳定`],
  [/^rtl: landing \(([\d.]+) m from home\)$/, (m) => `返航：降落（离起飞点 ${m[1]} m）`],
  [/^rtl: home not reached \(([\d.]+) m\) -> landing here$/, (m) => `返航：回不到起飞点（还差 ${m[1]} m）→ 就地降落`],
  [/^rtl: timeout (\d+) s \(([\d.]+) m from home\) -> landing here$/, (m) => `返航超时 ${m[1]} s（离起飞点 ${m[2]} m）→ 就地降落`],
  [/^console lost (\d+) s$/, (m) => `控制台断联 ${m[1]} s`], [/^pilot: (.+)$/, (m) => `机载触发：${rtlWhy(m[1])}`],
  [/^rtl: cancelled$/, () => "返航已取消"], [/^rtl: (settle|land)$/, (m) => m[1] === "settle" ? "返航：悬停稳定" : "返航：降落中"],
  [/^return home is off \(rtl\.enabled\)$/, () => "机载程序未启用返航（rtl.enabled）"],
  [/^no return-home layer in this runtime/, () => "机载程序没有返航层"],
  [/^companion not in control \(the pilot hands over in GUIDED first\)$/, () => "机载程序未接管：飞手先拨到 GUIDED"],
  [/^brain stalled (.*) -> hover$/, (m) => `大脑停顿 ${m[1]} → 悬停`],
  [/^console: (\w+)/, (m) => `控制台：${{ hold: "悬停", land: "降落", manual: "手动", goto: "前往", arrived: "到达" }[m[1]] || m[1]}`],
  [/^ceiling$/, () => "高度上限"], [/^floor$/, () => "高度下限"], [/^geofence$/, () => "围栏"],
  [/^battery low -> land$/, () => "电量低 → 降落"], [/^max flight time -> land$/, () => "最长飞行时间 → 降落"], [/^brain timeout$/, () => "大脑超时"],
  [/^camera stale/, () => "相机数据中断"], [/^no EKF position$/, () => "没有 EKF 位置"],
];
function trkWhy(w) {
  let m;
  if ((m = w.match(/^marker (\d+) at ([-+\d.]+), ([-+\d.]+), ([\d.]+) m$/))) return `标记 ${m[1]} 在 N ${m[2]} · E ${m[3]}，距离 ${m[4]} m`;
  if ((m = w.match(/^person at ([-+\d.]+), ([-+\d.]+), ([\d.]+) m$/))) return `行人在 N ${m[1]} · E ${m[2]}，距离 ${m[3]} m`;
  if ((m = w.match(/^range ([\d.]+) m$/))) return `距离 ${m[1]} m`;
  if ((m = w.match(/^nothing in (\d+) s -> hover$/))) return `${m[1]} s 内都没看到 → 悬停`;
  if ((m = w.match(/^not seen for ([\d.]+) s$/))) return `${m[1]} 秒没看到`;
  if ((m = w.match(/^nobody in (\d+) s -> hover$/))) return `${m[1]} 秒内没找到人，悬停`;
  return { "marker moved": "标记移动了", "flying on to the last goal": "飞向最后的目标点", "last goal reached": "已到最后的目标点",
    "not seen at the last fix": "最后位置没看到标记", "out of view": "标记离开视野",
    "seen again": "重新看到", "person lost": "行人丢失" }[w] || w;
}
function rtlWhy(w) {
  let m;
  if ((m = w.match(/^battery (\d+) %$/))) return `电量 ${m[1]} %`;
  if ((m = w.match(/^console lost (\d+) s$/))) return `控制台断联 ${m[1]} s`;
  if ((m = w.match(/^pilot: (.*)$/))) return `机载触发：${rtlWhy(m[1])}`;
  return w;
}
// 2026-12-02: why GUIDED + armed is not in control (companion handover_wait), shown in place of the hand-over hint
function hwZh(w) {
  let m;
  if ((m = w.match(/^below the hand-over height ([\d.]+) m$/))) return `低于接管高度 ${m[1]} m`;
  if ((m = w.match(/^refused: (.*)$/))) return `拒绝接管：${zh(m[1])}`;
  return { "shadow mode": "机载程序是 shadow 模式，不会接管", "no FC height": "飞控没有高度，不接管" }[w] || w;
}
function hwHint(t) {
  const alt = t.tel && t.tel[2] != null ? t.tel[2].toFixed(2) : "?";
  if (/^below the hand-over height/.test(t.hw))
    return L(`未接管：高度 ${alt} m，${hwZh(t.hw)}。拨回 LOITER 升到约 1 m 再拨 GUIDED`,
      `Not in control: height ${alt} m, ${t.hw}. Climb in LOITER to about 1 m, then GUIDED`);
  return L(`未接管：${hwZh(t.hw)}`, `Not in control: ${t.hw}`);
}
function zh(text) {
  if (lang === "en") return text;
  for (const [re, f] of ZH) { const m = String(text).match(re); if (m) return f(m); }
  return text;
}

// ---------------------------------------------------------------- event log
const logEl = $("log");
function addLog(level, src, text) {
  const d = new Date();
  const icon = { critical: "✕", warn: "▲", warning: "▲", info: "●", serious: "■" }[level] || "●";
  const cls = { critical: "critical", warn: "warn", warning: "warn", serious: "serious" }[level] || "good";
  const row = document.createElement("div");
  const tm = document.createElement("span"); tm.className = "tm"; tm.textContent = d.toTimeString().slice(0, 8);
  const status = document.createElement("span"); status.className = `st ${cls}`; status.textContent = icon;
  const source = document.createElement("span"); source.className = "src"; source.textContent = String(src);
  const message = document.createElement("span"); message.className = "tx"; message.textContent = String(text);
  row.append(tm, status, source, message);
  logEl.prepend(row);
  while (logEl.childElementCount > 300) logEl.lastChild.remove();
}
$("bLogClear").onclick = () => (logEl.innerHTML = "");

// ---------------------------------------------------------------- render loop
let prev = performance.now();
function frame(now) {
  const dt = Math.min(0.1, (now - prev) / 1000); prev = now;
  const t = freshTick();
  for (const [name, draw] of [["brain", () => brain.draw(dt, t ? t.rates : null)], ["motor", () => brain.drawMotor(t)],
    ["camera", () => eyes.draw(t)], ["map", () => map.render()]]) {
    try { draw(); } catch (e) { addDrawError(name, e); }
  }
  try { $("brainStat").textContent = t ? `${(brain.spikeRate / 1000).toFixed(1)}k ${L("脉冲/s", "spikes/s")} · ${t.rtf != null ? t.rtf.toFixed(0) : "?"}×` : "—"; }
  catch (e) { addDrawError("status", e); }
  const frozen = !stateAt || now - stateAt > 500;
  $("freezeBar").classList.toggle("on", frozen);
  $("freezeBar").textContent = frozen ? L("数据已冻结：原生状态流超过 0.5 秒未更新", "DATA FROZEN: native state has not updated for 0.5 seconds") : "";
  requestAnimationFrame(frame);
}
const drawErrors = new Set();
function addDrawError(name, error) {
  const msg = `${name}: ${String(error && error.message || error)}`;
  if (drawErrors.has(msg)) return;
  drawErrors.add(msg); addLog("critical", L("渲染异常", "Render error"), msg);
}
requestAnimationFrame(frame);
addLog("info", L("控制台", "Console"), L("Esc = 紧急降落（任何时候）；停桨需按住 1.5 秒", "Esc = emergency land (any time); kill needs a 1.5 s hold"));
