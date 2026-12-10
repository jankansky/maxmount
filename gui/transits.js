// SPDX-License-Identifier: GPL-3.0-or-later
// Transits screen: tonight's exoplanet transits from the site (gateway transits.py): TESS
// candidates (ExoFOP TOIs, with their TFOP SG1 priority), ExoClock's planets and the NASA
// Exoplanet Archive's, each with its window (ingress - baseline to egress + baseline, widened by
// the ephemeris uncertainty), coverage, and an S/N estimate for the C8 + ASI533MM. The selected
// transit's elevation and per-frame noise over the night, and Go to & track.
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

export function TransitScreen({ active, ask, send }) {
  const [list, setList] = useState(null);
  const [src, setSrcState] = useState(loadPref('transit_src', 'all'));
  const [obsOnly, setObsOnlyState] = useState(loadPref('transit_obs_only', true));
  const [sel, setSel] = useState(null);
  const [detail, setDetail] = useState(null);
  const [reply, setReply] = useState(null);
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
        ${!sel ? html`<span class="small">Select a transit to see the night around it.</span>`
          : detail?.error ? html`<span class="small warn">${detail.error}</span>`
          : !r ? html`<span class="small">loading…</span>` : html`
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

