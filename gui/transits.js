// SPDX-License-Identifier: GPL-3.0-or-later
// Transits screen: tonight's exoplanet transits from the site (gateway transits.py): TESS
// candidates (ExoFOP TOIs, with their TFOP SG1 priority), ExoClock's planets and the NASA
// Exoplanet Archive's, each with its window (ingress - baseline to egress + baseline, widened by
// the ephemeris uncertainty), coverage, and an S/N estimate for the C8 + ASI533MM. The selected
// transit's elevation and per-frame noise over the night, and Go to & track. Field: the Gaia
// stars around it, the comparison ensemble and the neighbours that could be the source
// (transitfield.py). Observe: the plan, the run (transitrun.py) and its live light curve.
import { html, useState, useEffect, useRef } from './vendor/preact-htm-standalone.module.js';
import { Select } from './lib/ui.js';
import { drawXY, cssVar } from './lib/charts.js';
import { loadPref, savePref, dms, hms } from './lib/util.js';

const hhmm = (ns) => (ns ? new Date(Number(ns) / 1e6).toISOString().slice(11, 16) : '—');
const VERDICT = {
  good: ['good', 'ok'], marginal: ['marginal', 'warn'], 'too shallow': ['too shallow', 'muted'],
  aperture: ['needs a larger telescope', 'muted'], 'no magnitude': ['no magnitude', 'muted'], 'no depth': ['no depth', 'muted'],
  'not up': ['not up', 'muted'],
};
const COVERAGE = {
  full: 'full: the transit and the baseline on both sides',
  transit: 'the whole transit, with less baseline',
  partial: 'part of the transit (a third or more), with 30 min or more outside it',
};
const SOURCES = [['all', 'all lists'], ['TOI', 'TESS candidates (TOI)'], ['ExoClock', 'ExoClock'], ['NASA', 'NASA archive']];

function Verdict({ r }) {
  const [label, cls] = VERDICT[r.verdict] || [r.verdict, 'muted'];
  return html`<span class=${'tonight ' + cls}>${label}</span>`;
}

function why(r) {
  return [r.snr != null ? `S/N ${r.snr}: depth ${r.depth_ppt?.toFixed(1)} ppt against ±${r.sigma_depth_ppt} ppt` : '',
    `coverage: ${COVERAGE[r.coverage] || r.coverage} (in ${Math.round(r.in_frac * 100)}%, ${r.out_min} min outside)`,
    ...r.flags].filter(Boolean).join(' · ');
}

// x axis: hours since 0 h UTC of the night's first sample
function hoursFrom(t0) {
  const day0 = Math.floor(Number(t0) / 1e6 / 86400e3) * 86400e3;
  return (ns) => (Number(ns) / 1e6 - day0) / 3600e3;
}
const hfmt = (v) => { const h = ((v % 24) + 24) % 24; return `${String(Math.floor(h)).padStart(2, '0')}:${String(Math.round((h % 1) * 60) % 60).padStart(2, '0')}`; };

function TransitChart({ d }) {
  const elRef = useRef(null), nzRef = useRef(null);
  useEffect(() => {
    if (!d || !elRef.current) return;
    const c = d.curves, r = d.transit;
    const X = hoursFrom(c.t_ns[0]);
    const xs = c.t_ns.map(X);
    const inWin = (t) => t >= r.ingress_ns && t <= r.egress_ns;
    // window start and end unlabelled; I and E label ingress and egress (short transits crowd the labels)
    const marks = [
      { x: X(r.start_ns), label: '' }, { x: X(r.ingress_ns), label: 'I' }, { x: X(r.egress_ns), label: 'E' }, { x: X(r.end_ns), label: '' },
    ];
    const xrange = [xs[0], xs[xs.length - 1]];
    const fg = cssVar('--accent') || '#4aa3ff', muted = cssVar('--muted') || '#888', warn = cssVar('--warn') || '#e0a030';
    drawXY(elRef.current, {
      series: [
        { points: xs.map((x, i) => [x, c.el_deg[i]]), color: fg },
        { points: xs.map((x, i) => [x, inWin(c.t_ns[i]) ? c.el_deg[i] : NaN]), color: warn, width: 4 },
        { points: xs.map((x, i) => [x, c.sun_el_deg[i] < -12 ? NaN : Math.max(c.sun_el_deg[i], -20)]), color: muted, dash: [2, 3] },
        { points: [[xrange[0], c.min_el_deg], [xrange[1], c.min_el_deg]], color: muted, dash: [6, 4], width: 1 },
      ],
      marks, xrange, yrange: [0, 90], xlabel: 'UTC', ylabel: 'elevation °', xfmt: hfmt, yfmt: (v) => String(Math.round(v)), aspect: 0.45,
    });
    if (nzRef.current && c.noise_ppt) {
      const ok = (i) => c.el_deg[i] >= c.min_el_deg && c.sun_el_deg[i] < -12;
      drawXY(nzRef.current, {
        series: [{ points: xs.map((x, i) => [x, ok(i) ? c.noise_ppt[i] : NaN]), color: fg }],
        marks, xrange, yzero: true, xlabel: 'UTC', ylabel: 'noise per frame, ppt', xfmt: hfmt, aspect: 0.32,
      });
    }
  }, [d]);
  return html`<div>
    <canvas ref=${elRef} class="transit-chart" role="img" aria-label="Elevation over the night with the transit window"></canvas>
    <span class="small">Elevation over the night: <b>thick</b> in transit · dashed: the ${d?.curves?.min_el_deg}° limit · dotted: the Sun (above −12°) · lines: window start, ingress (I), egress (E), window end</span>
    ${d?.curves?.noise_ppt && html`<canvas ref=${nzRef} class="transit-chart" role="img" aria-label="Expected noise per frame over the night"></canvas>
      <span class="small">Expected noise per frame (scintillation, photon, sky with the Moon and twilight, read noise; × the comparison stars)</span>`}
  </div>`;
}

// A canvas sized to its CSS width (square), for the field charts.
function squareCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth || 300;
  if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(w * dpr); canvas.style.height = w + 'px'; }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, w);
  return { ctx, w };
}

// North up, east left; half: the half-width shown (arcsec).
function drawField(canvas, f, half, { zoom = false, results = null } = {}) {
  const { ctx, w } = squareCanvas(canvas);
  const c = w / 2, k = (w / 2 - 6) / half;
  const X = (dx) => c - dx * k, Y = (dy) => c - dy * k;
  const fg = cssVar('--text') || '#ddd', muted = cssVar('--muted') || '#888', accent = cssVar('--accent') || '#4aa3ff';
  const warn = cssVar('--warn') || '#e0a030', ok = cssVar('--ok') || '#3c3', grid = cssVar('--grid') || '#333';
  ctx.lineWidth = 1;
  const circle = (r, color, dash = []) => { ctx.strokeStyle = color; ctx.setLineDash(dash); ctx.beginPath(); ctx.arc(c, c, r * k, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]); };
  if (!zoom) {
    const [sw, sh] = f.sensor_arcmin.map((v) => v * 30);
    ctx.strokeStyle = grid; ctx.setLineDash([2, 3]); ctx.strokeRect(X(sw), Y(sh), 2 * sw * k, 2 * sh * k); ctx.setLineDash([]);
    circle(f.keep_radius_arcmin * 60, muted, [5, 4]);
  }
  circle(f.neb_radius_arcmin * 60, warn, [3, 3]);
  const gt = f.target.g ?? 12;
  const glim = zoom ? gt + f.neb_dg_max : gt + 3.5;
  for (const [dx, dy, g] of f.stars) {
    if (Math.abs(dx) > half || Math.abs(dy) > half) continue;
    const r = Math.max(0.8, Math.min(zoom ? 7 : 5, 1 + (glim - g) * (zoom ? 0.7 : 0.55)));
    ctx.fillStyle = fg; ctx.beginPath(); ctx.arc(X(dx), Y(dy), r, 0, 2 * Math.PI); ctx.fill();
  }
  ctx.font = '11px Inter, system-ui, sans-serif'; ctx.textBaseline = 'middle';
  if (!zoom) for (const cmp of f.comparisons) {
    ctx.strokeStyle = accent; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(X(cmp.dx), Y(cmp.dy), 7, 0, 2 * Math.PI); ctx.stroke();
    ctx.fillStyle = accent; ctx.fillText(`C${cmp.n}`, X(cmp.dx) + 9, Y(cmp.dy));
  }
  const res = Object.fromEntries((results || []).map((n) => [n.name, n]));
  let nn = 0;
  for (const n of zoom ? f.neighbours : []) {
    if (n.status === 'too faint') { if (zoom) { ctx.strokeStyle = muted; ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(X(n.dx), Y(n.dy), 5, 0, 2 * Math.PI); ctx.stroke(); } continue; }
    if (n.status === 'to check') nn += 1;
    const label = n.status === 'to check' ? `N${nn}` : '';
    const done = label && res[label]?.verdict === 'cleared';
    const col = done ? ok : warn;
    ctx.strokeStyle = col; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.arc(X(n.dx), Y(n.dy), zoom ? 8 : 5, 0, 2 * Math.PI); ctx.stroke();
    if (zoom && label) { ctx.fillStyle = col; ctx.fillText(label, X(n.dx) + 10, Y(n.dy)); }
  }
  // the target
  ctx.strokeStyle = warn; ctx.lineWidth = 1.5;
  for (const [a, b, d, e] of [[-14, 0, -6, 0], [6, 0, 14, 0], [0, -14, 0, -6], [0, 6, 0, 14]]) { ctx.beginPath(); ctx.moveTo(c + a, c + b); ctx.lineTo(c + d, c + e); ctx.stroke(); }
  ctx.fillStyle = muted; ctx.textBaseline = 'top';
  ctx.fillText('N', c - 3, 2); ctx.fillText('E', 4, c - 6);
  ctx.textAlign = 'right'; ctx.fillText(zoom ? `${(2 * half / 60).toFixed(0)}′ across` : `${(2 * half / 60).toFixed(0)}′ across`, w - 4, w - 14); ctx.textAlign = 'left';
}

function FieldTab({ ask, sel, active, results }) {
  const [f, setF] = useState(null);
  const bigRef = useRef(null), zoomRef = useRef(null);
  useEffect(() => {
    if (!active || !sel) return;
    setF(null);
    ask('transit_field', { key: sel }).then((r) => setF(r.ok ? { ...r.data, message: r.message } : { error: r.message }));
  }, [active, sel]);
  useEffect(() => {
    if (!f || f.error) return;
    if (bigRef.current) drawField(bigRef.current, f, Math.max(...f.sensor_arcmin) * 30 * 1.05, { results });
    if (zoomRef.current) drawField(zoomRef.current, f, f.neb_radius_arcmin * 60 * 1.15, { zoom: true, results });
  }, [f, results]);
  if (!f) return html`<span class="small">Querying Gaia DR3 around the target (only its position is sent)…</span>`;
  if (f.error) return html`<span class="small warn">${f.error}</span>`;
  const res = Object.fromEntries((results || []).map((n) => [n.name, n]));
  let nn = 0;
  return html`<div>
    <span class="small">${f.message}</span>
    <div class="field-charts">
      <canvas ref=${bigRef} class="field-chart" role="img" aria-label="The field with the comparison stars"></canvas>
      <canvas ref=${zoomRef} class="field-chart" role="img" aria-label="The neighbours within the search radius"></canvas>
    </div>
    <span class="small">Left: the sensor (dotted, as it is at no rotation: the field turns through the night), the circle that stays on it at any rotation (dashed), comparisons C1… (blue). Right: ${f.neb_radius_arcmin}′ around the target: neighbours to check (orange; green once cleared), too faint to matter (grey rings). North up, east left. Target G ${f.target.g ?? '—'}${f.target.bp_rp != null ? `, BP−RP ${f.target.bp_rp}` : ''}${f.target.found ? '' : ' (not found in Gaia)'}.</span>
    <h3 class="sub">Comparisons</h3>
    <table class="kv mono"><tbody>
      ${f.comparisons.length ? f.comparisons.map((c) => html`<tr><th>C${c.n}</th><td>G ${c.g} (${c.dg >= 0 ? '+' : ''}${c.dg}) · colour ${c.dcolor == null ? '—' : (c.dcolor >= 0 ? '+' : '') + c.dcolor} · ${c.sep_arcmin}′ away</td></tr>`)
        : html`<tr><td>none suitable</td></tr>`}
    </tbody></table>
    <h3 class="sub">Neighbours within ${f.neb_radius_arcmin}′</h3>
    <div class="tablewrap"><table class="mono"><thead><tr><th></th><th title="separation">Sep</th><th title="position angle, north through east">PA</th><th>G</th><th>ΔG</th>
      <th title="the eclipse depth this star needs to show the transit's depth blended with the target">Needs</th><th>Status</th></tr></thead><tbody>
      ${!f.neighbours.length && html`<tr class="empty"><td colspan="7">none bright enough to matter</td></tr>`}
      ${f.neighbours.map((n) => {
        const label = n.status === 'to check' ? `N${++nn}` : '';
        const r = label && res[label];
        return html`<tr><td>${label}</td><td>${n.sep_arcsec}″</td><td>${n.pa_deg}°</td><td>${n.g}</td><td>${fmtSigned(n.dg, 2)}</td>
          <td>${n.needed_pct > 100 ? '>100%' : `${n.needed_pct}%`}</td>
          <td style="font-family:inherit">${r ? html`<span class=${r.verdict === 'cleared' ? 'ok' : 'warn'}>${r.verdict}${r.depth_ppt != null ? ` (${r.depth_ppt} ± ${r.sigma_ppt} ppt)` : ''}</span>`
            : { 'too faint': 'too faint to make the depth', blended: 'inside our defocused image', 'to check': 'to check in the light curve' }[n.status]}</td></tr>`;
      })}
    </tbody></table></div>
  </div>`;
}

const fmtSigned = (v, d = 1) => (v == null ? '—' : `${v >= 0 ? '+' : ''}${Number(v).toFixed(d)}`);

function LightCurveChart({ job }) {
  const ref = useRef(null);
  const lc = job?.lc, tr = job?.transit;
  useEffect(() => {
    if (!ref.current || !lc?.t_ns?.length || !tr) return;
    const X = hoursFrom(lc.t_ns[0]);
    const fg = cssVar('--accent') || '#4aa3ff', muted = cssVar('--muted') || '#888', warn = cssVar('--warn') || '#e0a030';
    const pts = lc.t_ns.map((t, i) => [X(t), lc.good[i] ? lc.rel[i] : NaN]);
    const bins = (lc.bins?.t_ns || []).map((t, i) => [X(t), lc.bins.rel[i]]);
    const t0 = Math.min(tr.start_ns, lc.t_ns[0]), t1 = Math.max(tr.end_ns, lc.t_ns[lc.t_ns.length - 1]);
    const n = 200, d = (tr.depth_ppt || 0) / 1000, dur = tr.egress_ns - tr.ingress_ns, tau = Math.max(0.12 * dur, 1);
    const model = Array.from({ length: n + 1 }, (_, i) => {
      const t = t0 + ((t1 - t0) * i) / n;
      return [X(t), 1 - d * Math.min(1, Math.max(0, (dur / 2 - Math.abs(t - tr.mid_ns)) / tau))];
    });
    const good = lc.rel.filter((v, i) => lc.good[i] && Number.isFinite(v)).sort((a, b) => a - b);
    const q = (p) => good[Math.min(good.length - 1, Math.max(0, Math.round(p * (good.length - 1))))];
    const lo = Math.min(1 - 1.6 * d, q(0.02) ?? 1), hi = Math.max(1 + 0.6 * d, q(0.98) ?? 1);
    drawXY(ref.current, {
      series: [
        { points: pts, color: muted, dots: true, r: 1.6 },
        { points: model, color: warn, dash: [5, 4], width: 1.2 },
        { points: bins, color: fg, dots: true, r: 3.5 },
      ],
      marks: [{ x: X(tr.ingress_ns), label: 'I' }, { x: X(tr.egress_ns), label: 'E' }],
      xrange: [X(t0), X(t1)], yrange: [lo - 0.1 * (hi - lo), hi + 0.1 * (hi - lo)],
      xlabel: 'UTC', ylabel: 'relative flux', xfmt: hfmt, yfmt: (v) => v.toFixed(3), aspect: 0.55,
    });
  }, [job]);
  if (!lc?.t_ns?.length) return html`<span class="small">The light curve appears after the first measured frames.</span>`;
  return html`<div>
    <canvas ref=${ref} class="transit-chart" role="img" aria-label="Light curve so far"></canvas>
    <span class="small">grey: frames · blue: ${lc.bins?.minutes ?? 10}-min bins · dashed: the expected transit (${tr.depth_ppt?.toFixed(1)} ppt; its timing is the ephemeris's)</span>
  </div>`;
}

function ObserveTab({ ask, send, r, job, setJob }) {
  const [pl, setPl] = useState(null);
  const [reply, setReply] = useState(null);
  const mine = job && job.transit?.key === r.key;
  const running = job && (job.state === 'waiting' || job.state === 'running');
  useEffect(() => {
    setPl(null);
    ask('transit_plan', { key: r.key }).then((x) => setPl(x.ok ? { ...x.data, message: x.message } : { error: x.message }));
  }, [r.key]);
  const start = async () => {
    const msg = `Observe ${r.name}: slew at ${hhmm(pl.slew_ns)} UTC, ${pl.frames} × ${pl.exp_s} s until ${hhmm(pl.end_ns)} UTC.\n`
      + `The camera (gain ${pl.gain}, RAW16, full sensor), ${pl.filter ? `the filter (${pl.filter}), ` : ''}the focus${pl.defocus_steps ? ` (${pl.defocus_steps} steps out)` : ''}${pl.cooler_c != null ? ` and the cooler (${pl.cooler_c} °C)` : ''} are set for it; the mount tracks the star and is guided from the frames.`;
    if (!window.confirm(msg)) return;
    const x = await send('transit_start', { key: r.key });
    setReply(x);
    if (x.ok) setJob(null);
  };
  const stop = async () => { setReply(await send('transit_abort', { id: job.id })); };
  const lc = mine ? job.lc : null;
  const last = mine ? job.last : null;
  return html`<div>
    ${!pl ? html`<span class="small">planning…</span>` : pl.error ? html`<span class="small warn">${pl.error}</span>` : html`
      <table class="kv mono"><tbody>
        <tr><th>Slew</th><td>${hhmm(pl.slew_ns)} UTC · frames ${hhmm(pl.first_ns)}–${hhmm(pl.end_ns)}</td></tr>
        <tr><th>Frames</th><td>${pl.frames} × ${pl.exp_s} s (every ${pl.cadence_s} s) · ${pl.data_gb} GB${pl.free_gb != null ? ` of ${pl.free_gb} GB free` : ''}</td></tr>
        <tr><th>Camera</th><td>gain ${pl.gain} · RAW16 · ${pl.sensor_px.join('×')}${pl.cooler_c != null ? ` · cooled to ${pl.cooler_c} °C` : ''}</td></tr>
        <tr><th>Optics</th><td>filter ${pl.filter || 'as it is'} · ${pl.autofocus_first ? 'autofocus, then ' : ''}${pl.defocus_steps ? `${pl.defocus_steps} steps out of focus` : 'in focus (transits.defocus_steps 0)'}</td></tr>
        ${pl.warnings.length ? html`<tr><th>Notes</th><td class="warn">${pl.warnings.join('; ')}</td></tr>` : ''}
      </tbody></table>
      <div class="toolbar">
        ${running && mine ? html`<button class="btn" onClick=${stop}>Stop</button>`
          : html`<button class="btn primary" disabled=${!pl.ok || running} onClick=${start}
              title=${running ? `already observing ${job.name}` : 'Wait for the window, slew, set up and take the series; the light curve builds below'}>Observe this transit</button>`}
      </div>`}
    ${reply && html`<span class=${'small' + (reply.ok ? '' : ' warn')}>${reply.message}</span>`}
    ${running && !mine && html`<span class="small warn">Observing ${job.name}: ${job.progress}</span>`}
    ${mine && html`
      <h3 class="sub">${job.state === 'waiting' || job.state === 'running' ? 'Observing' : job.state}${job.simulated ? ' (simulator: synthetic frames)' : ''}</h3>
      <div class="small">${job.progress}</div>
      <${LightCurveChart} job=${job} />
      ${lc?.n ? html`<table class="kv mono"><tbody>
        <tr><th>Frames</th><td>${lc.n} measured of ${job.frames} · ${lc.comps_used} comparisons${job.stars ? ` of ${job.stars.roles.filter((x) => x === 'comp').length}` : ''}</td></tr>
        <tr><th>Scatter</th><td>${lc.rms_ppt != null ? `${lc.rms_ppt} ppt per frame` : '—'}${lc.rms_bin_ppt != null ? `, ${lc.rms_bin_ppt} ppt per ${lc.bins.minutes} min` : ''} (out of transit)</td></tr>
        <tr><th>Depth</th><td>${lc.depth?.ppt != null ? html`<b>${lc.depth.ppt} ± ${lc.depth.sigma_ppt} ppt</b> (expected ${r.depth_ppt?.toFixed(1)}; ${lc.depth.n_in} in, ${lc.depth.n_out} out)` : `not yet (${lc.depth?.n_in ?? 0} in transit, ${lc.depth?.n_out ?? 0} outside)`}</td></tr>
        ${last && html`<tr><th>Last frame</th><td>${hhmm(last.t_ns)} · FWHM ${last.fwhm_arcsec}″ · airmass ${last.airmass} · ${last.offset_arcsec}″ off centre · field at ${last.roll_deg}° · ${last.solve}${last.saturated ? html` · <span class="warn">saturated</span>` : ''}</td></tr>`}
        ${lc.comp_check?.some((c) => c.dropped) && html`<tr><th>Dropped</th><td class="warn">${lc.comp_check.filter((c) => c.dropped).map((c) => `${c.name}: ${c.dropped}`).join('; ')}</td></tr>`}
        ${lc.neighbours?.length ? (() => {
          const open = lc.neighbours.filter((n) => n.verdict !== 'cleared');
          return html`<tr><th>Neighbours</th><td>${lc.neighbours.length - open.length} of ${lc.neighbours.length} cleared${open.length ? '; ' : ''}
            ${open.slice(0, 8).map((n) => html`<span class="warn">${n.name} ${n.verdict}</span>${n.depth_ppt != null ? ` (${fmtSigned(n.depth_ppt, 1)} ± ${n.sigma_ppt} ppt, needs ${n.needed_ppt})` : ''}; `)}${open.length > 8 ? `… (the Field tab lists them all)` : ''}</td></tr>`;
        })() : ''}
        ${job.dir && html`<tr><th>Frames in</th><td>${job.dir}</td></tr>`}
      </tbody></table>` : ''}
      <details><summary class="small">Log</summary><pre class="small log">${(job.log || []).slice(-20).join('\n')}</pre></details>`}
    <span class="small muted">Quick-look only: aperture photometry against the comparison ensemble, for watching the night. Reduce the frames in AstroImageJ for ExoClock or ExoFOP; they carry OBJECT, the coordinates, FILTER, FOCPOS, AIRMASS and the site.</span>
  </div>`;
}

export function TransitScreen({ active, ask, send }) {
  const [list, setList] = useState(null);
  const [src, setSrcState] = useState(loadPref('transit_src', 'all'));
  const [obsOnly, setObsOnlyState] = useState(loadPref('transit_obs_only', true));
  const [sel, setSel] = useState(null);
  const [detail, setDetail] = useState(null);
  const [reply, setReply] = useState(null);
  const [tab, setTabState] = useState(loadPref('transit_tab', 'night'));
  const [job, setJob] = useState(null);
  const setTab = (v) => { setTabState(v); savePref('transit_tab', v); };
  const setSrc = (v) => { setSrcState(v); savePref('transit_src', v); };
  const setObsOnly = (v) => { setObsOnlyState(v); savePref('transit_obs_only', v); };

  const get = async () => {
    const r = await ask('transit_list', {});
    setList(r.ok ? { ...r.data, message: r.message } : { transits: [], message: r.message });
  };
  useEffect(() => {
    if (!active) return undefined;
    get();
    const id = setInterval(get, 120000);
    return () => clearInterval(id);
  }, [active]);
  // The run: polled while one is going (or the Observe tab is open).
  const running = job && (job.state === 'waiting' || job.state === 'running');
  useEffect(() => {
    if (!active) return undefined;
    let stop = false;
    const poll = async () => { const x = await ask('transit_run', {}); if (!stop) setJob(x.ok ? x.data : null); };
    poll();
    const id = setInterval(poll, running || tab === 'observe' ? 3000 : 20000);
    return () => { stop = true; clearInterval(id); };
  }, [active, running, tab]);
  useEffect(() => {
    if (!active || !sel) { setDetail(null); return; }
    setReply(null);
    ask('transit_detail', { key: sel }).then((r) => setDetail(r.ok ? r.data : { error: r.message }));
  }, [active, sel]);

  const rows = (list?.transits || []).filter((r) => (src === 'all' || r.source === src)
    && (!obsOnly || r.verdict === 'good' || r.verdict === 'marginal'));
  const feeds = list?.feeds || {};
  const feedLine = Object.entries(feeds).map(([k, v]) => `${k} ${v.ok ? v.n : 'failing'}${v.t ? ` (${Math.round((Date.now() / 1000 - v.t) / 3600)} h old)` : ''}`).join(' · ');
  const night = list?.night;
  const r = detail?.transit;
  const row = (k, v) => html`<tr><th>${k}</th><td>${v}</td></tr>`;
  const refresh = async () => { setReply(await ask('transit_refresh', {})); setTimeout(get, 30000); };
  const track = async () => {
    if (!window.confirm(`Go to ${r.name} and track it until ${hhmm(r.end_ns)} UTC?`)) return;
    setReply({ ok: true, message: 'slewing…' });
    setReply(await send('transit_track', { key: r.key }));
  };

  return html`<div class="neo-screen transit-screen">
    <section class="panel" aria-label="Transits tonight">
      <div class="head"><h2>Transits tonight</h2>
        <label class="small">Show <${Select} aria-label="Source" value=${src} onChange=${setSrc} options=${SOURCES} /></label>
        <label class="check small" title="Only good or marginal: S/N 5 or more with enough of the transit and baseline above ${list?.settings?.min_el_deg ?? 30}° in the dark">
          <input type="checkbox" checked=${obsOnly} onChange=${(e) => setObsOnly(e.target.checked)} /> Observable</label>
        <button class="btn small" onClick=${refresh} title="Download the three lists again now (otherwise daily)">Refresh lists</button>
      </div>
      ${running && html`<div class="small warn">Observing <a href="#transits" onClick=${(e) => { e.preventDefault(); setSel(job.key); setTab('observe'); }}>${job.name}</a>: ${job.progress}</div>`}
      <span class="small">${list ? list.message : 'loading…'}${night?.dark ? ` · dark ${hhmm(night.start_ns)}–${hhmm(night.end_ns)} UTC, Moon ${Math.round(night.moon_illum * 100)}% lit` : ''}
        ${feedLine ? html`<br />lists: ${feedLine}${list?.targets ? ` · ${list.targets} targets` : ''}` : ''}</span>
      <div class="tablewrap"><table>
        <thead><tr>
          <th title="good: S/N ≥ 10, full coverage, mid-time known to 30 min · marginal: S/N 5–10 or less coverage · hover a row for why">Verdict</th>
          <th>Target</th><th title="TOI: TFOP SG1 priority (1 highest) · ExoClock: alert, high, medium, low · NASA: known planet">Priority</th>
          <th title="host magnitude (band: T TESS, V, R, G)">Mag</th><th title="transit depth, parts per thousand">Depth</th><th title="transit duration">Dur</th>
          <th title="mid-transit UTC ± its 1-sigma uncertainty from the ephemeris">Mid (UTC)</th><th title="ingress – egress, UTC">Transit</th>
          <th title="elevation at ingress, mid, egress">El</th><th>Cover</th><th title="expected S/N of the depth">S/N</th><th>Notes</th></tr></thead>
        <tbody class="mono">
          ${!rows.length && html`<tr class="empty"><td colspan="12">${list ? 'Nothing to show with these filters.' : 'Loading…'}</td></tr>`}
          ${rows.map((x) => html`<tr class=${x.key === sel ? 'selected' : ''} tabindex="0" aria-selected=${x.key === sel} title=${why(x)}
              onClick=${() => setSel(x.key === sel ? null : x.key)} onKeyDown=${(k) => { if (k.key === 'Enter') setSel(x.key); }}>
            <td style="font-family:inherit"><${Verdict} r=${x} /></td>
            <td style="font-family:inherit"><b>${x.name}</b> <span class="muted small">${x.source}</span></td>
            <td style="font-family:inherit">${x.priority}</td>
            <td>${x.mag != null ? `${x.mag.toFixed(1)} ${x.band}` : '—'}</td>
            <td>${x.depth_ppt != null ? x.depth_ppt.toFixed(1) : '—'}</td>
            <td>${x.duration_h != null ? `${x.duration_h.toFixed(1)} h` : '—'}</td>
            <td>${hhmm(x.mid_ns)}${x.sigma_min >= 1 ? html` <span class=${x.sigma_min > 30 ? 'warn' : 'muted'}>±${Math.round(x.sigma_min)}m</span>` : ''}</td>
            <td>${hhmm(x.ingress_ns)}–${hhmm(x.egress_ns)}</td>
            <td>${x.el_deg.map((e) => `${e}`).join('/')}</td>
            <td style="font-family:inherit">${x.coverage}</td>
            <td>${x.snr ?? '—'}</td>
            <td class="why" style="font-family:inherit">${x.flags.join('; ')}</td>
          </tr>`)}
        </tbody></table></div>
    </section>
    <div class="neo-side">
      <section class="panel" aria-label="Transit details">
        <div class="head"><h2>${r ? r.name : 'Selected'}</h2>${r && html`<${Verdict} r=${r} />`}</div>
        ${sel && html`<div class="tabs" role="tablist">
          ${[['night', 'Night'], ['field', 'Field'], ['observe', 'Observe']].map(([k, t]) => html`<button type="button" role="tab" aria-selected=${tab === k}
            class=${tab === k ? 'on' : ''} onClick=${() => setTab(k)}>${t}</button>`)}
        </div>`}
        ${!sel ? html`<span class="small">Select a transit to see the night around it.</span>`
          : detail?.error ? html`<span class="small warn">${detail.error}</span>`
          : !r ? html`<span class="small">loading…</span>`
          : tab === 'field' ? html`<${FieldTab} ask=${ask} sel=${sel} active=${active} results=${job?.transit?.key === sel ? job?.lc?.neighbours : null} />`
          : tab === 'observe' ? html`<${ObserveTab} ask=${ask} send=${send} r=${r} job=${job} setJob=${setJob} />` : html`
          <table class="kv mono"><tbody>
            ${row('Source', `${r.source} · ${r.priority}`)}
            ${row('Position', `RA ${hms(r.ra_deg / 15, 1)} Dec ${dms(r.dec_deg)}`)}
            ${row('Host', r.mag != null ? `${r.mag.toFixed(2)} ${r.band}` : '—')}
            ${row('Transit', `depth ${r.depth_ppt?.toFixed(2) ?? '—'} ppt · ${r.duration_h?.toFixed(2)} h · period ${r.period_d?.toFixed(5)} d (epoch ${r.epoch})`)}
            ${row('Window', html`${hhmm(r.start_ns)} → ingress ${hhmm(r.ingress_ns)} · mid ${hhmm(r.mid_ns)} · egress ${hhmm(r.egress_ns)} → ${hhmm(r.end_ns)} UTC<br />
              mid-time ±${r.sigma_min} min (1σ)${r.sigma_min > 30 ? html` · <span class="warn">stale ephemeris: the window is widened</span>` : ''}`)}
            ${row('Coverage', `${COVERAGE[r.coverage] || r.coverage} · in transit ${Math.round(r.in_frac * 100)}% · before ${Math.round(r.pre_frac * 100)}% · after ${Math.round(r.post_frac * 100)}%`)}
            ${row('Elevation', `${r.el_deg.join('° / ')}° at ingress / mid / egress`)}
            ${r.snr != null && row('Expected', html`S/N <b>${r.snr}</b> · depth ±${r.sigma_depth_ppt} ppt · ${r.exp_s} s frames, ~${r.frames} over the window<br />
              noise ${r.noise_ppt} ppt per frame, ${r.noise_10min_ppt} ppt per 10 min at mid-transit`)}
            ${row('Field', `rotates up to ${r.rotation_deg_h ?? '—'}°/h (no derotator)`)}
            ${row('Moon', r.moon_up ? `${Math.round(r.moon_illum * 100)}% lit, ${r.moon_sep_deg}° away at mid-transit` : `down at mid-transit (${Math.round(r.moon_illum * 100)}% lit)`)}
            ${r.flags.length ? row('Notes', html`<span class="warn">${r.flags.join('; ')}</span>`) : ''}
            ${r.info?.tic && row('TIC', `${r.info.tic} · TFOPWG ${r.info.tfopwg} · SG1A ${r.info.sg1a || '—'} / SG1B ${r.info.sg1b || '—'}`)}
            ${r.info?.min_aperture_in != null && row('ExoClock', `from ${r.info.min_aperture_in}″ · ${r.info.observations ?? '?'} observations${r.info.o_c_min != null ? ` · O−C ${r.info.o_c_min} min` : ''}`)}
            ${row('Links', html`${[...(r.links || []), ['Transit finder', 'https://astro.swarthmore.edu/transits/transits.cgi']].map(([t, u]) => html`<a href=${u} target="_blank" rel="noopener">${t}</a> `)}`)}
          </tbody></table>
          <${TransitChart} d=${detail} />
          <div class="toolbar">
            <button class="btn primary" onClick=${track} title="Slew to the host star and track it (sidereal) until the window ends">Go to & track</button>
          </div>
          ${reply && html`<span class=${'small' + (reply.ok ? '' : ' warn')}>${reply.message}</span>`}
          <span class="small muted">Estimates: the noise model is a textbook one (scintillation after Young and Osborn, photon, sky, read noise, a ${list?.settings?.red_noise_ppt ?? 0.4} ppt floor) until real light curves measure it.</span>
        `}
      </section>
    </div>
  </div>`;
}

