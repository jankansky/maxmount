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

export function OpticsPanel({ focuser: f, wheel: w, cam, send }) {
  const [wl, setWl] = useState('');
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
          onClick=${() => fcmd({ autofocus: { mode: grating ? 'spectrum' : 'stars', wavelength_nm: grating && Number(wl) > 0 ? Number(wl) : 0 } })}>Autofocus${grating ? ' on spectrum' : ''}</button>`}
      ${grating && html`<label class="small">at <input type="number" min="380" max="950" step="10" style="width:64px" aria-label="Focus wavelength, nm"
        placeholder=${fmt(slot.grating?.focus_nm, 0)} value=${wl} onInput=${(e) => setWl(e.target.value)} /> nm</label>`}
      <label class="check small" title="Refocus when the temperature, the elevation or the side changes, or after a while; not during satellite passes or recordings">
        <input type="checkbox" checked=${!!f.auto_refocus} disabled=${!f.connected} onChange=${(e) => fcmd({ auto_refocus: e.target.checked })} /> Auto refocus</label>
    </div>`}
    ${f && html`<span class="small">${f.message}${f.auto_refocus && f.next_refocus ? html`<br /><span class="muted">next: ${f.next_refocus}</span>` : ''}</span>`}
    ${last?.positions?.length > 0 && html`<${VCurve} last=${last} />`}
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
  return html`<section class="panel spectrum" aria-label="Spectrum">
    <div class="head"><h2>Spectrum · ${cam?.grating || sp?.grating || 'grating'}</h2>
      <span class="small mono">${sp ? `${sp.frames} frames · S/N ${fmt(sp.snr, 0)} · dispersion ${fmt(sp.angle_deg, 2)}° · σ ${fmt(sp.cross_sigma_px, 2)} px at ${fmt(sp.focus_nm, 0)} nm` : 'waiting for a spectrum'}</span></div>
    ${sp?.wl?.length ? html`<canvas ref=${ref} role="img" aria-label="Slitless spectrum"></canvas>`
      : html`<span class="small">The zero order must be in the frame: turn on video and ROI tracking (it locks on the zero order and holds
        the spectrum on the sensor; the camera loop puts the zero order at its home ${cam ? `${fmt(cam.spectrum_home_x, 0)}, ${fmt(cam.spectrum_home_y, 0)} px` : ''} from the centre).</span>`}
    <div class="toolbar">
      <button class="btn primary" disabled=${!cam?.liveview} title="Stack the spectra for 10 s and save them on the Pi (CSV)"
        onClick=${() => cmd({ save_spectrum: { seconds: 10 } })}>Save 10 s</button>
      <label class="check small"><input type="checkbox" checked=${rel} onChange=${(e) => setRel(e.target.checked)} /> Relative</label>
      <span class="small mono">${sp?.target ? sp.target : ''}${sp?.saved ? html` · saved <span title=${sp.saved}>${sp.saved.split('/').pop()}</span>` : ''}</span>
    </div>
  </section>`;
}
