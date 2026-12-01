// Companion system page (2026-12-01): load and temperatures of the Orange Pi, from STATUS "sys" (companion/sysmon.py,
// 2 Hz). Status checks with icon + text (never colour alone), per-zone temperatures judged against the kernel's own trip
// points (skin_zone shuts the Pi down at 50 °C, the CPU zones throttle at 90 °C), CPU use per core grouped by cpufreq
// cluster, and 10-minute history charts. The history is kept while another page is up; the charts draw only when shown.

import { TimeChart } from "./charts.js";
import { L } from "./i18n.js";

const ICON = { good: "●", warn: "▲", serious: "■", critical: "✕", off: "○" };
const RANK = { off: 0, good: 1, warn: 2, serious: 3, critical: 4 };
const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const esc = (v) => String(v).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;", "'": "&#39;" })[c]);
const worst = (...lv) => lv.reduce((a, b) => (RANK[b] > RANK[a] ? b : a), "off");
const ZONES = {
  cpub: ["大核 CPU", "Big-core CPU"], cpul: ["小核 CPU", "Little-core CPU"], cpub_idle: ["大核（空闲测点）", "Big-core (idle sensor)"],
  cpul_idle: ["小核（空闲测点）", "Little-core (idle sensor)"], ddr: ["内存 DDR", "DDR memory"], gpu: ["GPU", "GPU"], npu: ["NPU", "NPU"],
  skin: ["外壳", "Skin (case)"],
};
const zoneName = (z) => (ZONES[z] ? L(...ZONES[z]) : z);
export const WINDOW_S = 600;

/** Status level of one zone temperature against its trip points ([[°C, "p"|"a"|"h"|"c"], ...]): critical within 5 °C of
 *  the critical trip (the kernel powers off there), serious at or above the highest passive trip (hard throttling),
 *  warn 10 °C below the first of the two; without trip points the old fixed 70 / 80 °C. */
export function zoneLevel(t, pts) {
  if (t == null) return "off";
  if (!pts || !pts.length) return t < 70 ? "good" : t < 80 ? "warn" : "critical";
  const crit = pts.filter((p) => p[1] === "c" || p[1] === "h").map((p) => p[0]);
  const pas = pts.filter((p) => p[1] === "p" || p[1] === "a").map((p) => p[0]);
  const c = crit.length ? Math.min(...crit) : null, p = pas.length ? Math.max(...pas) : null;
  if (c != null && t >= c - 5) return "critical";
  if (p != null && t >= p) return "serious";
  return t >= Math.min(p ?? Infinity, c ?? Infinity) - 10 ? "warn" : "good";
}

const critTrip = (pts) => { const c = (pts || []).filter((p) => p[1] === "c" || p[1] === "h").map((p) => p[0]); return c.length ? Math.min(...c) : null; };

/** Clusters from "freq" ([[first, last, cur MHz, cap MHz, hw MHz], ...]); the one with the highest hardware clock is "big". */
function clusters(sys) {
  const f = sys.freq || [];
  const top = f.length > 1 ? Math.max(...f.map((c) => c[4])) : null;
  return f.map(([lo, hi, cur, cap, hw]) => ({ lo, hi, cur, cap, hw, big: top != null && hw === top, capped: cap < hw - 1 }));
}

function clusterAvg(sys, c) {
  const cpu = sys.cpu;
  if (!cpu) return null;
  let s = 0, n = 0;
  for (let i = c.lo; i <= c.hi; i++) if (cpu[i + 1] != null) { s += cpu[i + 1]; n++; }
  return n ? s / n : null;
}

/** The checks shown on the page, in the header chip and in the main page's health row. trips = zone trip points. */
export function sysChecks(sys, trips, age) {
  const out = {};
  if (!sys) return null;
  const stale = age != null && age > 3;
  const temps = Object.entries(sys).filter(([k]) => k.startsWith("T_")).map(([k, v]) => [k.slice(2), v]);
  let tl = "off", tmax = null, tz = "", margin = null, mz = "";
  for (const [z, t] of temps) {
    tl = worst(tl, zoneLevel(t, trips[z]));
    if (tmax == null || t > tmax) { tmax = t; tz = z; }
    const c = critTrip(trips[z]);
    if (c != null && (margin == null || c - t < margin)) { margin = c - t; mz = z; }
  }
  out.temp = { level: stale ? "off" : tl, tmax, tz, margin, mz };
  const cl = clusters(sys);
  const capped = cl.filter((c) => c.capped);
  out.throttle = { level: stale || !cl.length ? "off" : capped.length ? "warn" : "good", capped };
  const total = sys.cpu ? sys.cpu[0] : null;
  out.cpu = { level: stale || total == null ? "off" : total < 70 ? "good" : total < 90 ? "warn" : "serious", total };
  const big = cl.find((c) => c.big);
  const bigAvg = big ? clusterAvg(sys, big) : null;
  out.big = { level: stale || bigAvg == null ? "off" : bigAvg < 80 ? "good" : bigAvg < 95 ? "warn" : "serious", avg: bigAvg, c: big };
  const n = sys.ncpu || 1, l1 = sys.load ? sys.load[0] : sys.load1;
  out.load = { level: stale || l1 == null ? "off" : l1 / n < 0.7 ? "good" : l1 / n < 1 ? "warn" : "serious", l1, n };
  const m = sys.mem, mp = m ? (100 * m[0]) / m[1] : null;
  out.mem = { level: stale || mp == null ? "off" : mp < 70 ? "good" : mp < 85 ? "warn" : "critical", pct: mp };
  out.level = stale ? "off" : worst(out.temp.level, out.throttle.level, out.cpu.level, out.big.level, out.load.level, out.mem.level);
  out.stale = stale;
  return out;
}

export class SysView {
  constructor(el) {
    this.el = el;
    this.trips = {};
    this.last = null; this.lastAt = 0; this.shown = false;
    el.innerHTML = `
      <section class="sysCol">
        <div class="panel"><div class="ph"><span><b class="sysT1"></b></span><span class="sysAge"></span></div>
          <div class="health sysChecks"></div><div class="tiles sysTiles"></div></div>
        <div class="panel"><div class="ph"><span><b class="sysT2"></b></span><span class="sysFreq"></span></div><div class="sysCores"></div></div>
        <div class="panel"><div class="ph"><span><b class="sysT3"></b></span><span class="sysTripNote"></span></div><div class="sysTemps"></div></div>
      </section>
      <section class="sysCharts panel">
        <div class="chart sysChart"></div><div class="chart sysChart"></div><div class="chart sysChart"></div><div class="chart sysChart"></div>
      </section>`;
    const q = (s) => el.querySelector(s);
    this.q = { checks: q(".sysChecks"), tiles: q(".sysTiles"), cores: q(".sysCores"), temps: q(".sysTemps"), age: q(".sysAge"),
      freq: q(".sysFreq"), tripNote: q(".sysTripNote"), t1: q(".sysT1"), t2: q(".sysT2"), t3: q(".sysT3") };
    const ch = el.querySelectorAll(".sysChart");
    this.chTemp = null; this.chTempEl = ch[0]; this.tempZones = null;
    this.chCpu = new TimeChart(ch[1], { title: "", unit: "%", window_s: WINDOW_S, min: 0, max: 100, digits: 0, series: [
      { name: "", color: css("--s1") }, { name: "", color: css("--s2") }, { name: "", color: css("--s3") }] });
    this.chLoad = new TimeChart(ch[2], { title: "", unit: "", window_s: WINDOW_S, digits: 2, series: [{ name: "", color: css("--s1") }],
      refs: [{ v: 8, label: "", color: "rgba(250,178,25,.55)" }] });
    this.chProc = new TimeChart(ch[3], { title: "", unit: "%", window_s: WINDOW_S, digits: 0, series: [{ name: "", color: css("--s1") }] });
    this.relabel();
  }

  relabel() {
    this.q.t1.textContent = L("机载电脑 Orange Pi", "Companion computer (Orange Pi)");
    this.q.t2.textContent = L("CPU 核心", "CPU cores");
    this.q.t3.textContent = L("温度（按内核温控点判断）", "Temperatures (against the kernel's trip points)");
    this.chCpu.setLabels(L("CPU 占用 %", "CPU use %"), [L("总", "total"), L("大核", "big"), L("小核", "little")]);
    this.chLoad.setLabels(L("负载（1 分钟平均）", "Load (1-minute average)"), [L("负载", "load")], [L(`${this.chLoad.refs[0].v} 核`, `${this.chLoad.refs[0].v} cores`)]);
    this.chProc.setLabels(L("机载程序 CPU（单核 %，可超过 100）", "Companion process CPU (% of one core, can exceed 100)"), [L("机载程序", "companion")]);
    if (this.chTemp) this.chTemp.setLabels(L("温度 °C", "Temperature °C"), this.tempZones.map(zoneName), this.chTemp.refs.map((r) => r.label0()));
    if (this.last) this.render(this.last, this.lastAt);
  }

  _makeTempChart(sys) {
    const have = Object.keys(sys).filter((k) => k.startsWith("T_")).map((k) => k.slice(2));
    if (!have.length) return;
    const pref = ["cpub", "cpul", "skin"].filter((z) => have.includes(z));
    this.tempZones = (pref.length ? pref : have).slice(0, 3);
    const refs = [];
    const cpuPas = (this.trips.cpub || []).filter((p) => p[1] === "p").map((p) => p[0]);
    const thr = cpuPas.length ? Math.max(...cpuPas) : 90;
    refs.push({ v: thr, color: "rgba(236,131,90,.6)", label: "", label0: () => L(`${thr} °C 强降频`, `${thr} °C hard throttle`) });
    const skin = critTrip(this.trips.skin);
    if (skin != null && this.tempZones.includes("skin")) refs.push({ v: skin, color: "rgba(208,59,59,.7)", label: "", label0: () => L(`外壳 ${skin} °C 关机`, `skin ${skin} °C power-off`) });
    this.chTemp = new TimeChart(this.chTempEl, { title: "", unit: "°C", window_s: WINDOW_S, digits: 1, refs,
      series: this.tempZones.map((_, i) => ({ name: "", color: css(`--s${i + 1}`) })) });
    this.chTemp.setLabels(L("温度 °C", "Temperature °C"), this.tempZones.map(zoneName), refs.map((r) => r.label0()));
  }

  /** A new STATUS "sys" (2 Hz): history first, then the page if it is up. */
  onSys(sys) {
    if (!sys) return;
    if (sys.trip) {
      const had = Object.keys(this.trips).length;
      this.trips = sys.trip;
      if (!had && this.chTemp) { this.chTemp = null; this.chTempEl.innerHTML = ""; }  // the trip lines came after the first chart
    }
    if (!this.chTemp && (Object.keys(this.trips).length || performance.now() - (this.firstAt ??= performance.now()) > 12000)) this._makeTempChart(sys);
    const now = performance.now() / 1000;
    if (this.chTemp) this.chTemp.push(now, this.tempZones.map((z) => sys[`T_${z}`]));
    const cl = clusters(sys), big = cl.find((c) => c.big), lit = cl.find((c) => !c.big);
    this.chCpu.push(now, [sys.cpu ? sys.cpu[0] : null, big ? clusterAvg(sys, big) : null, lit && big ? clusterAvg(sys, lit) : null]);
    if (sys.ncpu && this.chLoad.refs[0].v !== sys.ncpu) { this.chLoad.refs[0].v = sys.ncpu; this.relabel(); }
    this.chLoad.push(now, [sys.load ? sys.load[0] : sys.load1]);
    this.chProc.push(now, [sys.proc ? sys.proc[0] : null]);
    this.last = sys; this.lastAt = performance.now();
    if (this.shown) this.render(sys, this.lastAt);
  }

  show() { this.shown = true; if (this.last) this.render(this.last, this.lastAt); }
  hide() { this.shown = false; }

  /** Ages the data shown (called with the 10 Hz app state so a dead link shows as stale). */
  tick() {
    if (!this.shown) return;
    if (!this.last) { this.q.age.textContent = L("等待机载程序 STATUS", "waiting for the companion's STATUS"); return; }
    const age = (performance.now() - this.lastAt) / 1000;
    this.q.age.textContent = L(`${age.toFixed(1)} s 前`, `${age.toFixed(1)} s ago`);
    this.q.age.classList.toggle("stale", age > 3);
    if (age > 3 && !this.staleShown) this.render(this.last, this.lastAt);
    for (const c of [this.chTemp, this.chCpu, this.chLoad, this.chProc]) if (c) { c.now = performance.now() / 1000; c.draw(); }
  }

  render(sys, at) {
    const age = (performance.now() - at) / 1000;
    const k = sysChecks(sys, this.trips, age);
    this.staleShown = k.stale;
    const f = (v, d = 0) => (v == null || !Number.isFinite(v) ? "—" : v.toFixed(d));
    const S = (level, label, text) => `<div title="${esc(label)}"><span class="st ${level}">${ICON[level]}</span><span class="t">${esc(label)}${text ? " · " + esc(text) : ""}</span></div>`;
    const H = [];
    if (k.stale) H.push(S("critical", L("数据过期", "Stale data"), L(`${f(age, 0)} s 没有 STATUS`, `no STATUS for ${f(age, 0)} s`)));
    H.push(S(k.temp.level, L("温度", "Temperature"), k.temp.tmax != null ? `${L("最高", "max")} ${f(k.temp.tmax, 1)} °C (${zoneName(k.temp.tz)})` : "—"));
    H.push(S(k.throttle.level, L("降频", "Throttling"), k.throttle.level === "off" ? "—" : k.throttle.capped.length
      ? k.throttle.capped.map((c) => `cpu${c.lo}-${c.hi} ≤ ${c.cap} MHz`).join(", ") : L("无", "none")));
    H.push(S(k.cpu.level, L("CPU 总占用", "CPU total"), `${f(k.cpu.total)} %`));
    if (k.big.c) H.push(S(k.big.level, L("大核（大脑）", "Big cores (brain)"), `${f(k.big.avg)} %`));
    H.push(S(k.load.level, L("负载", "Load"), k.load.l1 != null ? `${f(k.load.l1, 2)} / ${k.load.n} ${L("核", "cores")}` : "—"));
    H.push(S(k.mem.level, L("内存", "Memory"), k.mem.pct != null ? `${f(k.mem.pct)} %` : "—"));
    this.q.checks.innerHTML = H.join("");

    const up = sys.up != null ? (sys.up >= 3600 ? `${Math.floor(sys.up / 3600)} h ${Math.floor((sys.up % 3600) / 60)} min` : `${Math.floor(sys.up / 60)} min`) : "—";
    const pr = sys.proc || [];
    const tiles = [
      [L("CPU 总占用", "CPU total"), f(k.cpu.total), "%"],
      [L("负载 1 / 5 / 15 分钟", "Load 1 / 5 / 15 min"), sys.load ? sys.load.map((x) => f(x, 2)).join(" ") : f(sys.load1, 2), ""],
      [L(`最高温度 · ${zoneName(k.temp.tz)}`, `Max temperature · ${zoneName(k.temp.tz)}`), f(k.temp.tmax, 1), "°C"],
      [k.temp.margin != null ? L(`离临界温度最近 · ${zoneName(k.temp.mz)}`, `Closest to critical · ${zoneName(k.temp.mz)}`) : L("离临界温度", "Margin to critical"), f(k.temp.margin, 1), "°C"],
      [L("内存 已用 / 总量", "Memory used / total"), sys.mem ? `${sys.mem[0]} / ${sys.mem[1]}` : "—", "MB"],
      [L("机载程序 CPU（单核 %）", "Companion CPU (% of one core)"), f(pr[0]), "%"],
      [L(`机载程序内存 · ${pr[2] ?? "—"} 线程`, `Companion memory · ${pr[2] ?? "—"} threads`), f(pr[1], 0), "MB"],
      [L("开机时间", "Uptime"), up, ""],
    ];
    this.q.tiles.innerHTML = tiles.map(([kk, v, u]) => `<div class="tile"><div class="v">${esc(v)}<small>${u}</small></div><div class="k" title="${esc(kk)}">${esc(kk)}</div></div>`).join("");

    // cores, grouped by cluster
    const cl = clusters(sys);
    const groups = cl.length ? cl : [{ lo: 0, hi: (sys.ncpu || 1) - 1, big: false }];
    const aff = sys.aff && sys.ncpu && sys.aff.length < sys.ncpu ? new Set(sys.aff) : null;
    let ch = "";
    for (const c of [...groups].sort((a, b) => (b.big ? 1 : 0) - (a.big ? 1 : 0))) {
      const name = cl.length > 1 ? (c.big ? L("大核", "Big cores") : L("小核", "Little cores")) : L("CPU", "CPU");
      const fq = c.cur != null ? `${c.cur} / ${c.hw} MHz${c.capped ? L(`（限频 ${c.cap}）`, ` (capped ${c.cap})`) : ""}` : "";
      ch += `<div class="sysGrp"><span>${esc(name)} · cpu${c.lo}–${c.hi}</span><span class="${c.capped ? "capped" : ""}">${c.capped ? "▲ " : ""}${esc(fq)}</span></div>`;
      for (let i = c.lo; i <= c.hi; i++) {
        const v = sys.cpu ? sys.cpu[i + 1] : null;
        const lv = v == null ? "off" : v < 80 ? "good" : v < 95 ? "warn" : "serious";
        const mine = aff && aff.has(i) ? `<em title="${esc(L("机载程序绑定在这个核上", "the companion is pinned to this core"))}">${esc(L("机载", "comp."))}</em>` : "";
        ch += `<div class="sysBar"><span class="n">cpu${i}${mine}</span><span class="bar"><i class="${lv}" style="width:${v == null ? 0 : Math.min(100, v)}%"></i></span><span class="val">${f(v)}%</span></div>`;
      }
    }
    this.q.cores.innerHTML = ch;
    this.q.freq.textContent = aff ? L(`机载程序绑定 cpu${[...aff].join(",")}`, `companion on cpu${[...aff].join(",")}`) : "";

    // temperatures: bar scale 20 °C .. the zone's critical trip (or 100 °C)
    const temps = Object.entries(sys).filter(([kk]) => kk.startsWith("T_")).map(([kk, v]) => [kk.slice(2), v]);
    let th = "";
    for (const [z, t] of temps) {
      const pts = this.trips[z], c = critTrip(pts), top = c ?? 100, lv = zoneLevel(t, pts);
      const w = Math.max(0, Math.min(100, ((t - 20) / (top - 20)) * 100));
      const marks = (pts || []).filter((p) => p[0] < top).map((p) => `<b style="left:${((p[0] - 20) / (top - 20)) * 100}%"></b>`).join("");
      const tip = pts ? pts.map((p) => `${p[0]} °C ${{ p: L("降频", "passive"), a: L("风扇", "active"), h: L("过热", "hot"), c: L("临界关机", "critical") }[p[1]] || p[1]}`).join(" · ") : L("没有温控点", "no trip points");
      th += `<div class="sysBar" title="${esc(tip)}"><span class="n">${esc(zoneName(z))}</span><span class="bar">${marks}<i class="${lv}" style="width:${w}%"></i></span>` +
        `<span class="val"><span class="st ${lv}">${ICON[lv]}</span>${f(t, 1)} °C${c != null ? `<small> / ${c}</small>` : ""}</span></div>`;
    }
    this.q.temps.innerHTML = th || `<div class="muted">${esc(L("没有温度数据", "no temperature data"))}</div>`;
    this.q.tripNote.textContent = Object.keys(this.trips).length ? L("刻线 = 降频点，右端 = 临界关机", "ticks = throttle points, right end = power-off") : "";
  }
}
