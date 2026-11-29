#!/usr/bin/env python3
"""Generate a self-contained HTML chart from hzb_levels_data.json."""
import json
import pathlib

HERE = pathlib.Path(__file__).parent
data = json.loads((HERE / "hzb_levels_data.json").read_text())

html = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>HZB 层数代价模型</title>
<style>
  .viz-root {
    color-scheme: light;
    --surface-1: #fcfcfb;
    --page: #f9f9f7;
    --text-primary: #0b0b0b;
    --text-secondary: #52514e;
    --muted: #898781;
    --grid: #e1e0d9;
    --axis: #c3c3b7;
    --border: rgba(11,11,11,0.10);
    --series-sparse: #2a78d6;
    --series-medium: #eb6834;
    --series-dense: #1baf7a;
    --build: #898781;
    --ring: #fcfcfb;
  }
  @media (prefers-color-scheme: dark) {
    :root:where(:not([data-theme="light"])) .viz-root {
      color-scheme: dark;
      --surface-1: #1a1a19;
      --page: #0d0d0d;
      --text-primary: #f0efec;
      --text-secondary: #c3c2b7;
      --muted: #898781;
      --grid: #2c2c2a;
      --axis: #383835;
      --border: rgba(255,255,255,0.10);
      --series-sparse: #3987e5;
      --series-medium: #d95926;
      --series-dense: #199e70;
      --build: #898781;
      --ring: #1a1a19;
    }
  }
  :root[data-theme="dark"] .viz-root {
    color-scheme: dark;
    --surface-1: #1a1a19; --page: #0d0d0d;
    --text-primary: #f0efec; --text-secondary: #c3c2b7; --muted: #898781;
    --grid: #2c2c2a; --axis: #383835; --border: rgba(255,255,255,0.10);
    --series-sparse: #3987e5; --series-medium: #d95926;
    --series-dense: #199e70; --build: #898781; --ring: #1a1a19;
  }
  html, body { margin: 0; padding: 0; }
  body { background: var(--page); }
  .viz-root {
    max-width: 1000px; margin: 0 auto; padding: 28px 24px 40px;
    font-family: system-ui, -apple-system, "Segoe UI", sans-serif;
    color: var(--text-primary);
  }
  h1 { font-size: 20px; font-weight: 650; margin: 0 0 6px; }
  .sub { color: var(--text-secondary); font-size: 13px; line-height: 1.6;
         margin: 0 0 18px; max-width: 860px; }
  .sub code { font-size: 12px; }
  .toolbar { display: flex; justify-content: flex-end; margin-bottom: 8px; }
  button.theme {
    border: 1px solid var(--border); background: var(--surface-1);
    color: var(--text-secondary); border-radius: 6px; padding: 5px 12px;
    font: inherit; font-size: 12px; cursor: pointer;
  }
  button.theme:hover { color: var(--text-primary); }
  .card {
    background: var(--surface-1); border: 1px solid var(--border);
    border-radius: 10px; padding: 18px 18px 10px; margin-bottom: 18px;
  }
  .card h2 { font-size: 14px; font-weight: 600; margin: 0 0 2px; }
  .card .note { font-size: 12px; color: var(--muted); margin: 0 0 10px; }
  .chart-wrap { position: relative; }
  svg { display: block; width: 100%; height: auto; }
  .gridline { stroke: var(--grid); stroke-width: 1; }
  .axisline { stroke: var(--axis); stroke-width: 1; }
  .tick { font-size: 11px; fill: var(--muted); font-variant-numeric: tabular-nums; }
  .axis-title { font-size: 12px; fill: var(--text-secondary); }
  .series-line { fill: none; stroke-width: 2; }
  .build-line { fill: none; stroke-width: 1.5; stroke-dasharray: 5 4; }
  .marker-opt { stroke: var(--ring); stroke-width: 2; }
  .marker-fixed { fill: var(--ring); stroke-width: 2; }
  .end-label { font-size: 12px; font-weight: 600; dominant-baseline: middle; }
  .anno { font-size: 10.5px; fill: var(--text-secondary);
          font-variant-numeric: tabular-nums; }
  .refline { stroke: var(--axis); stroke-width: 1; stroke-dasharray: 3 4; }
  .crosshair { stroke: var(--muted); stroke-width: 1; stroke-dasharray: 2 3;
               visibility: hidden; }
  .legend { display: flex; flex-wrap: wrap; gap: 16px; margin: 6px 4px 2px;
            font-size: 12px; color: var(--text-secondary); }
  .legend .item { display: inline-flex; align-items: center; gap: 7px; }
  .swatch { width: 16px; height: 3px; border-radius: 2px; display: inline-block; }
  .swatch.dash { height: 0; border-top: 2px dashed var(--build); background: none; }
  .tiles { display: grid; grid-template-columns: repeat(3, 1fr); gap: 12px;
           margin-bottom: 18px; }
  .tile { background: var(--surface-1); border: 1px solid var(--border);
          border-radius: 10px; padding: 14px 16px; }
  .tile .t-head { display: flex; align-items: center; gap: 8px;
                  font-size: 13px; font-weight: 600; margin-bottom: 10px; }
  .dot { width: 9px; height: 9px; border-radius: 50%; }
  .tile .row { display: flex; justify-content: space-between; font-size: 12px;
               color: var(--text-secondary); padding: 3px 0;
               font-variant-numeric: tabular-nums; }
  .tile .row b { color: var(--text-primary); font-weight: 600; }
  .tile .big { font-size: 26px; font-weight: 650; margin: 2px 0 8px;
               font-variant-numeric: tabular-nums; }
  .oh-pos { color: var(--text-secondary); }
  table { width: 100%; border-collapse: collapse; font-size: 12px;
          font-variant-numeric: tabular-nums; }
  th, td { text-align: right; padding: 7px 10px; border-bottom: 1px solid var(--grid); }
  th:first-child, td:first-child { text-align: left; }
  th { color: var(--muted); font-weight: 500; }
  td { color: var(--text-secondary); }
  td.k { color: var(--text-primary); font-weight: 600; }
  details { margin-top: 14px; }
  summary { cursor: pointer; font-size: 12px; color: var(--text-secondary); }
  .tooltip {
    position: absolute; pointer-events: none; visibility: hidden; z-index: 5;
    background: var(--surface-1); border: 1px solid var(--border);
    border-radius: 8px; padding: 9px 11px; font-size: 11.5px; min-width: 158px;
    box-shadow: 0 4px 14px rgba(0,0,0,0.14);
  }
  .tooltip .tt-title { font-weight: 650; margin-bottom: 5px;
                       font-variant-numeric: tabular-nums; }
  .tooltip .tt-row { display: flex; justify-content: space-between; gap: 14px;
                     padding: 1.5px 0; color: var(--text-secondary);
                     font-variant-numeric: tabular-nums; }
  .tooltip .tt-row .nm { display: inline-flex; align-items: center; gap: 6px; }
  .tooltip .tt-row b { color: var(--text-primary); font-weight: 600; }
  @media (max-width: 720px) { .tiles { grid-template-columns: 1fr; } }
</style>
</head>
<body>
<div class="viz-root" id="root">
  <div class="toolbar">
    <button class="theme" id="themeBtn" type="button">切换深色</button>
  </div>
  <h1>层级深度缓冲：层数 L 的构建—查询总代价</h1>
  <p class="sub">
    代价以一次全屏纹素处理为单位（T0 = W·H = __T0__）。
    构建 <code>b(L) = (4/3)(1−4^(−L))</code>，随 L 增加并在 4/3 处饱和；
    查询 <code>Q = (N/T0)·(1 + p·max(0, L*−L))</code>，L 达到物体理想层级 L*
    （顶层纹素边长 ≈ 物体最小屏幕边）后降到底价。纵轴为对数刻度。
  </p>

  <div class="tiles" id="tiles"></div>

  <div class="card">
    <h2>总代价随层数变化（三档物体数）</h2>
    <p class="note">实心点 = 该档最优层数；空心点 = 固定 L=__LF__ 策略；虚线 = 纯构建代价 b(L)。</p>
    <div class="chart-wrap">
      <svg id="chart" viewBox="0 0 920 470" role="img"
           aria-label="三档物体数下 HZB 总代价随层数变化的折线图，纵轴对数刻度"></svg>
      <div class="tooltip" id="tip"></div>
    </div>
    <div class="legend" id="legend"></div>
  </div>

  <div class="card">
    <h2>结果汇总</h2>
    <table id="summaryTable">
      <thead><tr>
        <th>场景（物体数 N）</th><th>理想层级 L*</th><th>最优层数</th>
        <th>最优总代价 C*</th><th>构建 / 查询</th>
        <th>固定 L=__LF__ 代价</th><th>额外开销</th>
      </tr></thead>
      <tbody></tbody>
    </table>
    <details>
      <summary>查看每个 L 的完整扫描数据</summary>
      <table id="sweepTable" style="margin-top:10px">
        <thead><tr>
          <th>场景</th><th>L</th><th>构建 b(L)</th><th>查询 Q</th><th>总代价 C</th>
        </tr></thead>
        <tbody></tbody>
      </table>
    </details>
  </div>
</div>

<script>
const DATA = __DATA__;
const TIER_COLOR = { sparse: "var(--series-sparse)",
                     medium: "var(--series-medium)",
                     dense:  "var(--series-dense)" };
const TIER_NAME = { sparse: "稀疏 N=" + DATA.tiers[0].N,
                    medium: "中等 N=" + DATA.tiers[1].N,
                    dense:  "稠密 N=" + DATA.tiers[2].N };
const NS = "http://www.w3.org/2000/svg";
const svg = document.getElementById("chart");
const tip = document.getElementById("tip");
const M = { top: 22, right: 108, bottom: 52, left: 62 };
const VW = 920, VH = 470;
const PW = VW - M.left - M.right, PH = VH - M.top - M.bottom;
const LMIN = 1, LMAX = 9;
const YMIN = 0.8, YMAX = 120;

const x = L => M.left + (L - LMIN) / (LMAX - LMIN) * PW;
const y = v => M.top + (Math.log10(YMAX) - Math.log10(v)) /
               (Math.log10(YMAX) - Math.log10(YMIN)) * PH;

function el(tag, attrs, parent) {
  const n = document.createElementNS(NS, tag);
  for (const [k, v] of Object.entries(attrs || {})) n.setAttribute(k, v);
  if (parent) parent.appendChild(n);
  return n;
}
function txt(parent, s, attrs) {
  const n = el("text", attrs, parent);
  n.textContent = s;
  return n;
}

function draw() {
  svg.innerHTML = "";
  // horizontal grid + y ticks (log)
  const ticks = [1, 2, 3, 5, 10, 20, 50, 100];
  for (const t of ticks) {
    el("line", { x1: M.left, x2: M.left + PW, y1: y(t), y2: y(t),
                 class: "gridline" }, svg);
    txt(svg, String(t), { x: M.left - 9, y: y(t) + 4, "text-anchor": "end",
                          class: "tick" });
  }
  // x ticks
  for (let L = LMIN; L <= LMAX; L++) {
    txt(svg, String(L), { x: x(L), y: M.top + PH + 20, "text-anchor": "middle",
                          class: "tick" });
    el("line", { x1: x(L), x2: x(L), y1: M.top + PH,
                 y2: M.top + PH + 5, class: "axisline" }, svg);
  }
  el("line", { x1: M.left, x2: M.left + PW, y1: M.top + PH,
               y2: M.top + PH, class: "axisline" }, svg);
  el("line", { x1: M.left, x2: M.left, y1: M.top, y2: M.top + PH,
               class: "axisline" }, svg);
  txt(svg, "层数 L（mip 层级数）", { x: M.left + PW / 2, y: VH - 12,
      "text-anchor": "middle", class: "axis-title" });
  txt(svg, "归一化代价（全屏处理次数，对数）",
      { x: 16, y: M.top + PH / 2, "text-anchor": "middle",
        class: "axis-title",
        transform: `rotate(-90 16 ${M.top + PH / 2})` });

  // fixed-L reference line
  const lf = DATA.L_fixed;
  el("line", { x1: x(lf), x2: x(lf), y1: M.top, y2: M.top + PH,
               class: "refline" }, svg);
  txt(svg, "固定 L=" + lf, { x: x(lf) + 5, y: M.top + 12, class: "anno" });

  // build cost curve (same for every tier)
  const bpath = DATA.tiers[0].sweep
    .map((r, i) => (i ? "L" : "M") + x(r.L).toFixed(2) + "," + y(r.build).toFixed(2))
    .join("");
  el("path", { d: bpath, class: "build-line", stroke: "var(--build)" }, svg);
  // end labels: the three tier curves nearly converge at L=9, so stagger the
  // clustered ones vertically instead of stacking them on the same y
  const lastB = DATA.tiers[0].sweep[8];
  txt(svg, "构建 b(L)", { x: M.left + PW + 6,
      y: y(lastB.build) + 30, class: "end-label",
      fill: "var(--build)" });

  // tier series
  const END_NUDGE = { sparse: -12, medium: 12, dense: 0 };
  for (const t of DATA.tiers) {
    const col = TIER_COLOR[t.label];
    const d = t.sweep.map((r, i) =>
      (i ? "L" : "M") + x(r.L).toFixed(2) + "," + y(r.total).toFixed(2)).join("");
    el("path", { d, class: "series-line", stroke: col }, svg);
    // end-of-line direct label (staggered where curves converge)
    const last = t.sweep[t.sweep.length - 1];
    txt(svg, TIER_NAME[t.label].split(" ")[0],
        { x: M.left + PW + 6, y: y(last.total) + END_NUDGE[t.label],
          class: "end-label", fill: col });
    // optimum marker
    const orow = t.sweep.find(r => r.L === t.L_opt);
    el("circle", { cx: x(orow.L), cy: y(orow.total), r: 6,
                   class: "marker-opt", fill: col }, svg);
    txt(svg, "L*=" + t.L_opt, { x: orow.L === 1 ? x(orow.L) + 8 : x(orow.L),
        y: y(orow.total) - 12,
        "text-anchor": orow.L === 1 ? "start" : "middle", class: "anno" });
    // fixed-L marker
    const frow = t.sweep.find(r => r.L === lf);
    el("circle", { cx: x(frow.L), cy: y(frow.total), r: 5,
                   class: "marker-fixed", stroke: col }, svg);
  }

  // crosshair + invisible hit columns
  const cross = el("line", { x1: 0, x2: 0, y1: M.top, y2: M.top + PH,
                             class: "crosshair" }, svg);
  const colW = PW / (LMAX - LMIN);
  for (let L = LMIN; L <= LMAX; L++) {
    el("rect", { x: x(L) - colW / 2, y: M.top, width: colW, height: PH,
                 fill: "transparent" }, svg)
      .addEventListener("mousemove", e => showTip(L, cross, e));
  }
  svg.addEventListener("mouseleave", () => {
    cross.style.visibility = "hidden";
    tip.style.visibility = "hidden";
  });
}

function showTip(L, cross, e) {
  cross.setAttribute("x1", x(L)); cross.setAttribute("x2", x(L));
  cross.style.visibility = "visible";
  let rows = "";
  for (const t of DATA.tiers) {
    const r = t.sweep.find(r => r.L === L);
    rows += `<div class="tt-row"><span class="nm">
      <span class="dot" style="background:${TIER_COLOR[t.label]}"></span>
      ${TIER_NAME[t.label].split(" ")[0]}</span><b>${r.total.toFixed(3)}</b></div>`;
  }
  const b = DATA.tiers[0].sweep.find(r => r.L === L);
  rows += `<div class="tt-row"><span class="nm">构建 b(L)</span>
           <b>${b.build.toFixed(4)}</b></div>`;
  tip.innerHTML = `<div class="tt-title">L = ${L}</div>` + rows;
  tip.style.visibility = "visible";
  const wrap = svg.parentElement.getBoundingClientRect();
  let left = e.clientX - wrap.left + 14;
  if (left + 190 > wrap.width) left = e.clientX - wrap.left - 190;
  tip.style.left = left + "px";
  tip.style.top = Math.max(8, e.clientY - wrap.top - 30) + "px";
}

// legend
const legend = document.getElementById("legend");
for (const key of ["sparse", "medium", "dense"]) {
  legend.insertAdjacentHTML("beforeend",
    `<span class="item"><span class="swatch"
      style="background:${TIER_COLOR[key]}"></span>${TIER_NAME[key]}</span>`);
}
legend.insertAdjacentHTML("beforeend",
  `<span class="item"><span class="swatch dash"></span>构建代价 b(L)（三档相同）</span>`);

// stat tiles
const tiles = document.getElementById("tiles");
for (const t of DATA.tiers) {
  tiles.insertAdjacentHTML("beforeend", `
    <div class="tile">
      <div class="t-head"><span class="dot"
        style="background:${TIER_COLOR[t.label]}"></span>${TIER_NAME[t.label]}</div>
      <div class="big">L = ${t.L_opt}</div>
      <div class="row"><span>最优总代价 C*</span><b>${t.C_opt.toFixed(4)}</b></div>
      <div class="row"><span>构建 / 查询</span>
        <b>${t.build_at_opt.toFixed(3)} / ${t.query_at_opt.toFixed(3)}</b></div>
      <div class="row"><span>固定 L=${DATA.L_fixed} 代价</span>
        <b>${t.C_fixed.toFixed(4)}</b></div>
      <div class="row"><span>固定策略额外开销</span>
        <b class="oh-pos">+${t.overhead_pct.toFixed(1)}%</b></div>
    </div>`);
}

// summary table
const tb = document.querySelector("#summaryTable tbody");
for (const t of DATA.tiers) {
  tb.insertAdjacentHTML("beforeend", `<tr>
    <td class="k">${TIER_NAME[t.label]}（最小边 ${t.min_edge_px}px）</td>
    <td>${t.L_star}</td><td>${t.L_opt}</td>
    <td>${t.C_opt.toFixed(4)}</td>
    <td>${t.build_at_opt.toFixed(3)} / ${t.query_at_opt.toFixed(3)}</td>
    <td>${t.C_fixed.toFixed(4)}</td>
    <td>+${t.overhead_pct.toFixed(1)}%</td></tr>`);
}
const stb = document.querySelector("#sweepTable tbody");
for (const t of DATA.tiers) {
  for (const r of t.sweep) {
    stb.insertAdjacentHTML("beforeend", `<tr>
      <td class="k">${TIER_NAME[t.label].split(" ")[0]}</td>
      <td>${r.L}</td><td>${r.build.toFixed(5)}</td>
      <td>${r.query.toFixed(5)}</td><td>${r.total.toFixed(5)}</td></tr>`);
  }
}

document.getElementById("themeBtn").addEventListener("click", () => {
  const r = document.documentElement;
  const dark = r.getAttribute("data-theme") === "dark";
  r.setAttribute("data-theme", dark ? "light" : "dark");
  document.getElementById("themeBtn").textContent = dark ? "切换深色" : "切换浅色";
});

// honor ?theme=dark|light (used for headless verification screenshots)
const qsTheme = new URLSearchParams(location.search).get("theme");
if (qsTheme === "dark" || qsTheme === "light") {
  document.documentElement.setAttribute("data-theme", qsTheme);
  document.getElementById("themeBtn").textContent =
    qsTheme === "dark" ? "切换浅色" : "切换深色";
}

draw();
</script>
</body>
</html>
"""

html = (html
        .replace("__T0__", str(data["T0"]))
        .replace("__LF__", str(data["L_fixed"]))
        .replace("__DATA__", json.dumps(data, ensure_ascii=False)))
out = HERE / "hzb_levels.html"
out.write_text(html, encoding="utf-8")
print(f"wrote {out} ({out.stat().st_size} bytes)")
