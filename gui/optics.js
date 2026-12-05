// SPDX-License-Identifier: GPL-3.0-or-later
// The C8's focuser and filter wheel (mount-svc optics: focuser/<id>, filterwheel/<id>) and the
// slitless spectrum shown while a grating (the SA200) is in the beam (camera/zwo/spectrum).
import { html, useEffect, useRef, useState } from './vendor/preact-htm-standalone.module.js';
import { drawXY, cssVar } from './lib/charts.js';

const fmt = (v, d = 1) => (v == null || !Number.isFinite(Number(v)) ? '—' : Number(v).toFixed(d));
const utcHM = (tns) => (tns && Number(tns) > 0 ? new Date(Number(BigInt(tns) / 1000000n)).toISOString().slice(11, 19) : '');
const KIND_TITLE = { filter: 'filter', grating: 'slitless grating: spectrum mode', polarizer: 'linear polarizer', dark: 'opaque blank (darks)', empty: 'empty slot' };

// Lines marked on the spectrum: Balmer series, sodium, and the atmosphere's oxygen bands.
const LINES = [
  { x: 410.17, label: 'Hδ' }, { x: 434.05, label: 'Hγ' }, { x: 486.13, label: 'Hβ' }, { x: 589.3, label: 'Na D' },
  { x: 656.28, label: 'Hα' }, { x: 686.9, label: 'O₂ B' }, { x: 759.4, label: 'O₂ A' },
];

function VCurve({ last }) {
  const ref = useRef(null);
  useEffect(() => {
    if (!ref.current || !last?.positions?.length) return;
    const pts = last.positions.map((x, i) => [Number(x), Number(last.metrics[i])]).filter((p) => p[1] > 0);
    const series = [{ points: pts, color: cssVar('--accent'), dots: true }];
    if (last.ok && Number(last.fit_a) > 0) {
      const xs = pts.map((p) => p[0]);
      const lo = Math.min(...xs), hi = Math.max(...xs);
      const fit = [];
      for (let k = 0; k <= 60; k++) {
        const x = lo + ((hi - lo) * k) / 60;
        fit.push([x, Math.sqrt(Math.max(Number(last.fit_a) * (x - Number(last.best)) ** 2 + Number(last.fit_c), 0))]);
      }
      series.push({ points: fit, color: cssVar('--muted'), width: 1.2 });
    }
    drawXY(ref.current, { series, marks: last.ok ? [{ x: Number(last.best), label: 'best' }] : [], xlabel: 'focuser steps',
      ylabel: last.mode === 'spectrum' ? `σ across the spectrum at ${fmt(last.wavelength_nm, 0)} nm, px` : 'half-flux radius, px',
      yzero: true, xfmt: (v) => String(Math.round(v)), aspect: 0.4 });
  });
  if (!last?.positions?.length) return null;
  return html`<canvas ref=${ref} class="vcurve" role="img" aria-label="Autofocus V-curve"></canvas>`;
}

// One side of a collimation check: the sensor with each donut where its star is, drawn larger
// than life, the hole's offset from the disc's centre exaggerated EXAG times.
const EXAG = 4;
function DonutMap({ c, side, label }) {
  const W = Number(c.sensor_width) || 1, H = Number(c.sensor_height) || 1;
  const stars = (c.stars || []).filter((s) => s.side === side);
  const R = 0.07 * W;
  return html`<figure class="donutmap">
    <svg viewBox=${`0 0 ${W} ${H}`} role="img" aria-label=${`Donuts ${label}`}>
      <rect x="0" y="0" width=${W} height=${H} class="sensor" />
      ${stars.map((s) => {
        const r = Number(s.radius_px) || 1;
        const k = R / r;
        const hr = Number(s.hole_radius_px) * k;
        const hx = Number(s.x_px) + Number(s.dx_px) * k * EXAG, hy = Number(s.y_px) + Number(s.dy_px) * k * EXAG;
        return html`<g><circle cx=${s.x_px} cy=${s.y_px} r=${R} class="ring" /><circle cx=${hx} cy=${hy} r=${hr} class="hole" /></g>`;
      })}
    </svg>
    <figcaption class="small muted">${label}: ${stars.length} stars</figcaption></figure>`;
}

function CollimationView({ c }) {
  if (!c || (!c.ok && !c.message)) return null;
  if (!c.ok) return html`<span class="small">${c.message}</span>`;
  const pct = (v) => (Number.isFinite(Number(v)) ? `${(100 * Number(v)).toFixed(1)} %` : '—');
  return html`<div class="collimation">
    <div class="donutmaps"><${DonutMap} c=${c} side="below" label=${`below focus (${c.below})`} />
      <${DonutMap} c=${c} side="above" label=${`above focus (${c.above})`} /></div>
    <span class="small mono" title=${`Hole offsets drawn ${EXAG}x. The shadow moves off centre the same way on both sides when the secondary is off; the corrector's field coma (radial) is fitted out.`}>
      shadow off centre ${pct(c.offset)} of the radius towards ${fmt(c.offset_angle_deg, 0)}° (x right, y down; below ${pct(c.offset_below)},
      above ${pct(c.offset_above)}) · field coma ${pct(c.field_coma)} · obstruction ${fmt(c.obstruction, 2)} · ellipticity ${fmt(c.ellipticity, 2)}
      · tilt ${fmt(c.tilt_um, 0)} µm (${fmt(c.tilt_steps, 0)} steps) across the sensor, focusing farther out towards ${fmt(c.tilt_angle_deg, 0)}°
      · ${fmt(c.um_per_step, 2)} µm/step</span></div>`;
}

export function OpticsPanel({ focuser: f, wheel: w, cam, send }) {
  const [wl, setWl] = useState('');
  const [collim, setCollim] = useState(true);
  const fcmd = (args) => send('focuser', { id: f?.focuser_id || 'c8', ...args });
  const wcmd = (args) => send('filterwheel', { id: w?.wheel_id || 'c8', ...args });
  if (!f && !w) {
    return html`<section class="panel optics" aria-label="Focus and filters">
      <div class="head"><h2>Focus & filters</h2></div>
      <span class="small">Focuser and filter wheel service not running. Start it on the Pi with
        <code>mount-svc --system $SYS optics</code> (add <code>--sim</code> to try it without the hardware).</span></section>`;
  }
  const slot = w && w.position >= 0 ? (w.slots || [])[w.position] : null;
  const grating = slot?.kind === 'grating';
  const focusing = f?.state === 'focusing';
  const off = !f?.connected || focusing;
  const last = f?.last;
  const step = (n) => html`<button class="btn" disabled=${off} title=${`move ${n > 0 ? 'out' : 'in'} ${Math.abs(n)} steps (finishing ${f?.approach || 'out'}ward)`}
    onClick=${() => fcmd({ move_by: n })}>${n > 0 ? '+' : '−'}${Math.abs(n)}</button>`;
  return html`<section class="panel optics" aria-label="Focus and filters">
    <div class="head"><h2>Focus & filters</h2>
      <span class="small mono">${f ? `${f.connected ? f.state : 'focuser not connected'}${f.simulated ? ' · simulated' : ''}` : 'no focuser'}${w ? ` · wheel ${w.connected ? (w.moving ? 'moving' : 'ready') : 'not connected'}` : ''}</span></div>
    ${w && html`<div class="toolbar wheel">
      <div class="seg" role="group" aria-label="Filter wheel">
        ${(w.slots || []).map((s) => html`<button class=${w.position === s.index ? 'on' : ''} aria-pressed=${w.position === s.index}
          title=${`${KIND_TITLE[s.kind] || s.kind}${s.focus_offset ? ` · focus offset ${s.focus_offset > 0 ? '+' : ''}${s.focus_offset} steps` : ''}`}
          disabled=${!w.connected || w.moving} onClick=${() => wcmd({ slot: s.index })}>${s.name}</button>`)}</div>
      <span class="small muted">${w.backend === 'manual' ? 'manual: say what is in the beam' : ''}${grating ? 'spectrum mode' : ''}</span>
    </div>`}
    ${f && html`<div class="toolbar focuser">
      <span class="mono">${f.connected ? html`<b>${f.position}</b>${f.moving ? ` → ${f.target}` : ''}` : '—'}</span>
      <span class="small mono">${Number.isFinite(Number(f.temperature_c)) ? `${fmt(f.temperature_c)} °C` : ''}</span>
      ${step(-500)}${step(-100)}${step(-20)}${step(20)}${step(100)}${step(500)}
      ${focusing ? html`<button class="btn" onClick=${() => fcmd({ abort: true })}>Abort</button>`
        : html`<button class="btn primary" disabled=${!f.connected} title=${grating ? 'focus on the spectrum (its width across the dispersion)' : 'focus on the stars (half-flux radius)'}
          onClick=${() => fcmd({ autofocus: { mode: grating ? 'spectrum' : 'stars', wavelength_nm: grating && Number(wl) > 0 ? Number(wl) : 0, ...(grating ? {} : { collimation: collim }) } })}>Autofocus${grating ? ' on spectrum' : ''}</button>`}
      ${!grating && html`<label class="check small" title="After the V-curve, measure defocused stars on both sides of focus: secondary collimation and sensor tilt">
        <input type="checkbox" checked=${collim} disabled=${off} onChange=${(e) => setCollim(e.target.checked)} /> Collimation</label>`}
      ${grating && html`<label class="small">at <input type="number" min="380" max="950" step="10" style="width:64px" aria-label="Focus wavelength, nm"
        placeholder=${fmt(slot.grating?.focus_nm, 0)} value=${wl} onInput=${(e) => setWl(e.target.value)} /> nm</label>`}
      <label class="check small" title="Refocus when the temperature, the elevation or the side changes, or after a while; not during satellite passes or recordings">
        <input type="checkbox" checked=${!!f.auto_refocus} disabled=${!f.connected} onChange=${(e) => fcmd({ auto_refocus: e.target.checked })} /> Auto refocus</label>
    </div>`}
    ${f && html`<span class="small">${f.message}${f.auto_refocus && f.next_refocus ? html`<br /><span class="muted">next: ${f.next_refocus}</span>` : ''}</span>`}
    ${last?.positions?.length > 0 && html`<${VCurve} last=${last} />`}
    ${last?.collimation && html`<${CollimationView} c=${last.collimation} />`}
    ${last?.t_ns > 0 && html`<span class="small mono">${last.ok ? `last run ${utcHM(last.t_ns)} UTC · ${last.mode}${last.filter ? ` · ${last.filter}` : ''} · best ${last.best} (${fmt(last.best_metric, 2)} px) · ${fmt(last.temperature_c)} °C` : `last run: ${last.message}`}
      ${f?.temp_slope_steps_per_c ? ` · learned ${fmt(f.temp_slope_steps_per_c, 0)} steps/°C (${f.temp_slope_runs} runs)` : ''} · backlash ${f?.backlash} steps, approach ${f?.approach}</span>`}
  </section>`;
}

export function SpectrumPanel({ spectrum: sp, cam, send }) {
  const ref = useRef(null);
  const [rel, setRel] = useState(true);
  useEffect(() => {
    if (!ref.current || !sp?.wl?.length) return;
    let fl = sp.flux.map((v) => (v == null ? NaN : v));
    if (rel) {
      const vals = fl.filter(Number.isFinite).sort((a, b) => a - b);
      const top = vals.length ? vals[Math.floor(vals.length * 0.98)] : 1;
      fl = fl.map((v) => v / (top || 1));
    }
    drawXY(ref.current, { series: [{ points: sp.wl.map((x, i) => [x, fl[i]]), color: cssVar('--accent'), width: 1.3 }], marks: LINES,
      xlabel: 'wavelength, nm', ylabel: rel ? 'relative flux (98th percentile = 1)' : 'ADU per frame', yzero: true,
      xfmt: (v) => String(Math.round(v)), yfmt: (v) => (rel ? v.toFixed(1) : String(Math.round(v))), aspect: 0.36 });
  });
  const cmd = (args) => send('camera', { camera_id: cam?.camera_id || 'zwo', ...args });
  const [kind, setKind] = useState('object');
  const [minutes, setMinutes] = useState('');
  const integ = cam?.spec_active && (cam.spec_kind === 'object' || cam.spec_kind === 'standard');
  const live = sp?.integrating ? `integrating ${sp.total_frames} frames (${fmt(sp.total_s, 1)} s)` : `${sp?.frames || 0} frames`;
  return html`<section class="panel spectrum" aria-label="Spectrum">
    <div class="head"><h2>Spectrum · ${cam?.grating || sp?.grating || 'grating'}</h2>
      <span class="small mono">${sp ? `${live} · S/N ${fmt(sp.snr, 0)} · dispersion ${fmt(sp.angle_deg, 2)}° · σ ${fmt(sp.cross_sigma_px, 2)} px at ${fmt(sp.focus_nm, 0)} nm` : 'waiting for a spectrum'}</span></div>
    ${sp?.wl?.length ? html`<canvas ref=${ref} role="img" aria-label="Slitless spectrum"></canvas>`
      : html`<span class="small">The zero order must be in the frame: turn on video and ROI tracking (it locks on the zero order and holds
        the spectrum on the sensor; the camera loop puts the zero order at its home ${cam ? `${fmt(cam.spectrum_home_x, 0)}, ${fmt(cam.spectrum_home_y, 0)} px` : ''} from the centre).</span>`}
    <div class="toolbar integrate">
      ${integ ? html`<button class="btn on" onClick=${() => cmd({ spec_integrate: { on: false } })}>Stop ${cam.spec_kind}</button>
          <span class="small mono"><span class="recdot">●</span> ${cam.spec_frames} frames · ${fmt(cam.spec_elapsed_s, 0)} s</span>`
        : html`<label class="small">Integrate <select aria-label="Integration kind" value=${kind} onChange=${(e) => setKind(e.target.value)}>
            <option value="object">object</option><option value="standard">standard star</option></select></label>
          <label class="small">for <input type="number" min="0" step="1" style="width:56px" aria-label="Integration minutes" placeholder="∞"
            value=${minutes} onInput=${(e) => setMinutes(e.target.value)} /> min</label>
          <button class="btn primary" disabled=${!cam?.connected || cam?.spec_active}
            title="Record every frame (cut-outs around the zero order and the spectrum) until stopped, for reduction to an ARAS / AVSpec FITS"
            onClick=${() => cmd({ spec_integrate: { on: true, kind, max_s: Number(minutes) > 0 ? Number(minutes) * 60 : 0 } })}>Start</button>`}
    </div>
    <div class="toolbar">
      <button class="btn" disabled=${!cam?.liveview} title="Stack the live spectra for 10 s and save them on the Pi (CSV; quick look)"
        onClick=${() => cmd({ save_spectrum: { seconds: 10 } })}>Save 10 s</button>
      <label class="check small"><input type="checkbox" checked=${rel} onChange=${(e) => setRel(e.target.checked)} /> Relative</label>
      <span class="small mono">${sp?.target ? sp.target : ''}${sp?.saved ? html` · saved <span title=${sp.saved}>${sp.saved.split('/').pop()}</span>` : ''}</span>
    </div>
  </section>`;
}

// Calibration, recorded sessions and their reduction to ARAS / AVSpec FITS (specreduce.py).
const SEQUENCE = [
  ['Before', 'Cool the camera and let it settle; fix exposure, gain and format for the night (darks must match).'],
  ['Before', 'Autofocus on the spectrum (SA200 in) at the wavelength that matters most (Hα for a nova).'],
  ['Before', 'Darks: 20 frames behind the opaque slot (Darks button), at the same exposure, gain and temperature.'],
  ['Before', 'Standard star: Suggest, Track one near the object\'s airmass (ΔX < 0.15), centre its zero order, Integrate as standard star for 1–3 min.'],
  ['Object', 'Track the object, check the zero order is locked at its home, Integrate as object for the whole time on it.'],
  ['After', 'If the object\'s airmass changed by more than 0.2 or the night is long: the standard again (or a second one at another airmass).'],
  ['After', 'Darks again if the sensor temperature drifted more than 1–2 °C.'],
  ['Reduce', 'Reduce the object with the standard: check the lines, the rms and the response, then upload yourself: the .fit to ARAS, the _avspec.fits to AVSpec.'],
  ['AVSpec', 'Integrations take VSX\'s name automatically (Vega becomes alf Lyr); if VSX does not know the object, rename it by hand. Register the equipment and site nicknames in your AAVSO profile and put them in the system file (spectra:); the first upload must be a standard star.'],
];

function ReducedPlot({ spectrum, unit }) {
  const ref = useRef(null);
  useEffect(() => {
    if (!ref.current || !spectrum?.wl?.length) return;
    drawXY(ref.current, { series: [{ points: spectrum.wl.map((x, i) => [x, spectrum.flux[i]]), color: cssVar('--accent'), width: 1.3 }],
      marks: LINES, xlabel: 'wavelength, nm', ylabel: unit === 'Relative flux' ? 'relative flux' : 'ADU/s (no response)', yzero: true,
      xfmt: (v) => String(Math.round(v)), yfmt: (v) => (Math.abs(v) < 10 ? v.toFixed(1) : String(Math.round(v))), aspect: 0.32 });
  });
  return html`<canvas ref=${ref} role="img" aria-label="Reduced spectrum"></canvas>`;
}

export function SpectraPanel({ send, cam, connected }) {
  const [sessions, setSessions] = useState([]);
  const [std, setStd] = useState('');
  const [bin, setBin] = useState('');
  const [result, setResult] = useState(null);
  const [note, setNote] = useState('');
  const [busy, setBusy] = useState('');
  const [standards, setStandards] = useState(null);
  const [darkN, setDarkN] = useState(20);
  const refresh = async () => { const r = await send('spec_sessions', {}); if (r.data) setSessions(r.data.sessions || []); };
  useEffect(() => { if (connected) refresh(); }, [connected, cam?.spec_active, cam?.spec_session]);
  const reduce = async (name) => {
    setBusy(name); setNote(`reducing ${name}…`);
    const r = await send('spec_reduce', { session: name, standard: std, time_bin_s: Number(bin) || 0 });
    setBusy(''); setNote(r.message);
    if (r.ok && r.data) { setResult({ name, ...r.data }); refresh(); }
  };
  const show = async (name) => {
    const r = await send('spec_result', { session: name });
    if (r.ok && r.data) setResult({ name, ...r.data }); else setNote(r.message);
  };
  const suggest = async () => { const r = await send('spec_standards', {}); setNote(r.message); if (r.data) setStandards(r.data.standards || []); };
  const track = (s) => send('target', { track_radec: { ra_deg: s.ra_deg, dec_deg: s.dec_deg, name: s.name } }).then((r) => setNote(r.message));
  const stdSessions = sessions.filter((s) => s.kind === 'standard');
  const t = (ns) => (ns ? new Date(Number(BigInt(ns) / 1000000n)).toISOString().slice(5, 16).replace('T', ' ') : '');
  const wc = result?.wavecal;
  return html`<section class="panel spectra" aria-label="Spectra and calibration">
    <div class="head"><h2>Spectra & calibration</h2><span class="small mono">${sessions.length} sessions on the Pi</span></div>
    <details class="sequence"><summary class="small">Suggested calibration sequence</summary>
      <ol class="small">${SEQUENCE.map(([when, what]) => html`<li><b>${when}:</b> ${what}</li>`)}</ol></details>
    <div class="toolbar">
      <label class="small">Darks <input type="number" min="5" max="200" style="width:56px" aria-label="Dark frames" value=${darkN}
        onInput=${(e) => setDarkN(e.target.value)} /></label>
      <button class="btn" disabled=${!connected || cam?.spec_active} title="Wheel to the opaque slot, record the frames, wheel back"
        onClick=${() => send('spec_darks', { frames: Number(darkN) || 20 }).then((r) => setNote(r.message))}>Darks</button>
      <button class="btn" disabled=${!connected} onClick=${suggest}>Suggest standard</button>
      ${cam?.spec_active && cam?.spec_kind === 'dark' && html`<span class="small mono"><span class="recdot">●</span> darks ${cam.spec_frames}</span>`}
      <span class="small muted">Standards: A0–A2 dwarfs, V 3.5–6.5, nearest the target's airmass</span>
    </div>
    ${standards && html`<div class="tablewrap"><table aria-label="Standard stars"><thead><tr><th>Star</th><th class="num">V</th>
      <th class="num">B−V</th><th class="num">Teff</th><th class="num">El</th><th class="num">ΔX</th><th class="num">Sep</th><th></th></tr></thead>
      <tbody class="mono">${standards.map((s) => html`<tr><td>${s.name}</td><td class="num">${fmt(s.v, 1)}</td><td class="num">${fmt(s.bv, 2)}</td>
        <td class="num">${s.teff_k}</td><td class="num">${fmt(s.el_deg, 0)}°</td><td class="num">${fmt(s.d_airmass, 2)}</td><td class="num">${s.sep_deg == null ? '—' : `${fmt(s.sep_deg, 0)}°`}</td>
        <td><button class="btn" onClick=${() => track(s)}>Track</button></td></tr>`)}</tbody></table></div>`}
    <div class="toolbar">
      <label class="small">Standard <select aria-label="Standard session" value=${std} onChange=${(e) => setStd(e.target.value)}>
        <option value="">none (ADU/s)</option>${stdSessions.map((s) => html`<option value=${s.name}>${s.target} · ${t(s.start_ns)}</option>`)}</select></label>
      <label class="small">time bins <input type="number" min="0" step="1" style="width:56px" aria-label="Time bin seconds" placeholder="off"
        value=${bin} onInput=${(e) => setBin(e.target.value)} /> s</label>
      <button class="btn" onClick=${refresh}>Refresh</button>
    </div>
    <div class="tablewrap"><table aria-label="Spectrum sessions"><thead><tr><th>Start (UTC)</th><th>Kind</th><th>Target</th>
      <th class="num">Frames</th><th class="num">Exp</th><th>Reduced</th><th></th></tr></thead>
      <tbody class="mono">${!sessions.length && html`<tr class="empty"><td colspan="7">No sessions yet.</td></tr>`}
        ${sessions.map((s) => html`<tr class=${result?.name === s.name ? 'current' : ''}><td>${t(s.start_ns)}</td><td>${s.kind}${s.complete ? '' : ' …'}</td>
          <td>${s.target || ''}</td><td class="num">${s.frames}</td><td class="num">${fmt(s.exposure_s * 1000, 0)} ms</td>
          <td class="small">${(s.reduced || []).length ? html`<a href="#" onClick=${(e) => { e.preventDefault(); show(s.name); }}>${s.reduced.length} file(s)</a>` : ''}</td>
          <td>${(s.kind === 'object' || s.kind === 'standard') && s.complete
            ? html`<button class="btn" disabled=${!!busy} onClick=${() => reduce(s.name)}>${busy === s.name ? 'Reducing…' : 'Reduce'}</button>` : ''}</td></tr>`)}</tbody></table></div>
    <span class="small">${note}</span>
    ${result?.spectrum && html`<${ReducedPlot} spectrum=${result.spectrum} unit=${result.unit} />
      <span class="small mono">${result.target} · ${result.frames_used}/${result.frames_recorded} frames (${Object.entries(result.rejected || {}).filter(([, n]) => n).map(([k, n]) => `${n} ${k}`).join(', ') || 'none dropped'})
        · R ${fmt(result.resolution, 0)} · ${wc?.lines?.length || 0} lines, rms ${fmt(wc?.rms_nm, 2)} nm (${(wc?.lines || []).map((L) => L.line).join(', ')})
        · dark: ${result.dark ? result.dark.split('/').pop() : 'none'} · response: ${result.response}
        <br />${(result.files || []).map((f) => f.split('/').pop()).join(' · ')}</span>
      ${(result.warnings || []).length > 0 && html`<ul class="small problems warn">${result.warnings.map((w) => html`<li>${w}</li>`)}</ul>`}`}
  </section>`;
}
