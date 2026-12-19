// SPDX-License-Identifier: GPL-3.0-or-later
// Drives screen: per-axis CiA 402 state, statusword, faults (with the drive's vendor error
// register), limit inputs, controller flags, configuration, enable/disable and a supervised
// jog for commissioning. Enable, disable and fault reset go straight to mount-rt; jogs go
// through mount-svc, which owns the trajectory stream.
import { html, useState, useEffect, useRef } from './vendor/preact-htm-standalone.module.js';
import { drawStrip, drawBode, cssVar } from './lib/charts.js';
import { Select } from './lib/ui.js';

// ---- decoding -------------------------------------------------------------------------------
const LADDER = ['NOT_READY_TO_SWITCH_ON', 'SWITCH_ON_DISABLED', 'READY_TO_SWITCH_ON', 'SWITCHED_ON', 'OPERATION_ENABLED'];
const STATE_LABEL = {
  UNKNOWN: 'unknown', NOT_READY_TO_SWITCH_ON: 'not ready', SWITCH_ON_DISABLED: 'switch-on disabled',
  READY_TO_SWITCH_ON: 'ready', SWITCHED_ON: 'switched on', OPERATION_ENABLED: 'operation enabled',
  QUICK_STOP_ACTIVE: 'quick stop', FAULT_REACTION_ACTIVE: 'fault reaction', FAULT: 'FAULT',
};

// CiA 402 statusword (0x6041). Bits 12/13 are the CSP meanings; 8, 14, 15 are manufacturer-specific.
const SW_BITS = [
  [0, 'ready to switch on'], [1, 'switched on'], [2, 'operation enabled'], [3, 'fault'],
  [4, 'voltage enabled'], [5, 'quick stop off', true], [6, 'switch on disabled'], [7, 'warning'],
  [8, 'mfr bit 8'], [9, 'remote'], [10, 'target reached'], [11, 'internal limit'],
  [12, 'follows target'], [13, 'following error'], [14, 'mfr bit 14'], [15, 'mfr bit 15'],
];

// Controller flags from mount-rt.
const FLAGS = [[0, 'limited'], [1, 'starved'], [2, 'holding'], [3, 'before start'], [4, 'FE trip'], [5, 'exciting'],
  [6, 'homing'], [7, 'homed'], [8, 'sun keep-out']];

// 0x60FD digital inputs: bits 0-2 are standard; 16-31 are manufacturer-specific.
const DI_BITS = [[0, 'neg. limit'], [1, 'pos. limit'], [2, 'home']];

// Vendor error registers, by the descriptor's diagnostics.error_register.decode.
const VENDOR_DECODERS = {
  // Technosoft Motion Error Register (MER); technosoftmotion.com ESM-um-html/tml_mer.htm.
  technosoft_mer: [
    [0, 'bus communication error (EtherCAT/CAN)'], [1, 'short-circuit'], [2, 'invalid setup table'], [3, 'control error'],
    [4, 'serial/internal communication error'], [5, 'Hall / resolver / BiSS / position wrap-around error'],
    [6, 'positive limit switch active'], [7, 'negative limit switch active'], [8, 'over-current'],
    [9, 'I²t protection (drive or motor)'], [10, 'motor over-temperature'], [11, 'drive over-temperature'],
    [12, 'over-voltage'], [13, 'under-voltage'], [14, 'command error'], [15, 'drive/motor disabled'],
  ],
};

// CiA 301/402 emergency error codes: the high nibble is standardised; a few common full codes.
const ERR_CODES = {
  0x2310: 'continuous over-current', 0x2340: 'short-circuit (motor side)', 0x3210: 'DC-link over-voltage',
  0x3220: 'DC-link under-voltage', 0x4210: 'device over-temperature', 0x4310: 'drive over-temperature',
  0x7300: 'sensor / feedback', 0x7500: 'communication', 0x8130: 'life guard / heartbeat',
  0x8611: 'following error', 0x8612: 'reference limit',
};
const ERR_CLASS = {
  0x2: 'current', 0x3: 'voltage', 0x4: 'temperature', 0x5: 'device hardware', 0x6: 'device software',
  0x7: 'additional modules', 0x8: 'monitoring / communication', 0x9: 'external', 0xF: 'manufacturer-specific',
};
export function describeError(code) {
  if (!code) return 'no error';
  return ERR_CODES[code] || `${ERR_CLASS[code >> 12] || 'unclassified'} error (see the drive manual)`;
}
const hex = (v, digits = 4) => '0x' + (Number(v) >>> 0).toString(16).toUpperCase().padStart(digits, '0');
const bit = (v, b) => ((Number(v) >>> b) & 1) === 1;
const f = (v, d = 4) => (Number.isFinite(v) ? v.toFixed(d) : '—');
// An axis without counts_per_rev reports raw encoder counts in its "radian" fields; the
// gateway converts radians to degrees, so undo that.
const counts = (deg) => (Number.isFinite(deg) ? Math.round((deg * Math.PI) / 180).toLocaleString() + ' cnt' : '—');

// ---- pieces ------------------------------------------------------------------------------------
function Led({ on, kind = 'on', children, title }) {
  return html`<span class=${'led ' + (on ? kind : '')} title=${title}><i></i>${children}</span>`;
}

function StateLadder({ state }) {
  const faulty = state === 'FAULT' || state === 'FAULT_REACTION_ACTIVE' || state === 'QUICK_STOP_ACTIVE';
  return html`<div class="ladder" role="list" aria-label="CiA 402 state">
    ${LADDER.map((s) => html`<span role="listitem" class=${'step ' + (s === state ? 'cur' : '')} aria-current=${s === state}>${STATE_LABEL[s]}</span>`)}
    <span role="listitem" class=${'step fault ' + (faulty ? 'cur' : '')}>${faulty ? STATE_LABEL[state] : 'fault'}</span>
  </div>`;
}

function RangeBar({ min, max, value, cmd }) {
  if (!Number.isFinite(min) || !Number.isFinite(max) || max <= min) return null;
  const x = (v) => `${Math.min(100, Math.max(0, ((v - min) / (max - min)) * 100))}%`;
  return html`<div class="rangebar" aria-label=${`position ${f(value, 2)}° within soft limits ${min}° to ${max}°`}>
    <div class="track">
      ${min < 0 && max > 0 && html`<span class="zero" style=${{ left: x(0) }}></span>`}
      ${Number.isFinite(cmd) && html`<span class="cmd" style=${{ left: x(cmd) }}></span>`}
      ${Number.isFinite(value) && html`<span class="act" style=${{ left: x(value) }}></span>`}
    </div>
    <div class="ends mono small"><span>${min}°</span><span>soft limits</span><span>${max}°</span></div>
  </div>`;
}

function FaultBox({ a, cfg, last, send }) {
  const code = a?.error_code || 0;
  const vendor = a?.vendor_error || 0;
  const er = cfg.error_register;
  const shown = code || vendor ? { code, vendor, t: null } : last;
  const decoder = er && VENDOR_DECODERS[er.decode];
  const active = a?.state === 'FAULT' || a?.state === 'FAULT_REACTION_ACTIVE';
  if (!active && !shown) return html`<div class="small">No fault since the GUI connected.</div>`;
  return html`<div class=${'faultbox ' + (active ? 'active' : '')}>
    <div class="head"><strong>${active ? 'Fault' : 'Last fault'}</strong>
      ${shown?.t && html`<span class="small mono">${new Date(shown.t).toISOString().slice(11, 19)} UTC</span>`}</div>
    <div class="kv mono">
      <span class="k">Error code</span><span class="v">${shown?.code ? hex(shown.code) : active ? 'reading…' : '—'}</span>
    </div>
    <div class="small">${shown?.code ? describeError(shown.code) : ''}</div>
    ${er && html`<div class="kv mono"><span class="k">${er.name || 'vendor register'}</span><span class="v">${shown?.vendor ? hex(shown.vendor) : '—'}</span></div>`}
    ${decoder && shown?.vendor ? html`<ul class="bitlist">${decoder.filter(([b]) => bit(shown.vendor, b)).map(([b, name]) => html`<li><span class="mono">bit ${b}</span> ${name}</li>`)}</ul>` : null}
    ${active && html`<button class="btn" onClick=${() => send('fault_reset')}>Fault reset (all drives)</button>`}
  </div>`;
}

const STEPS = [0.01, 0.1, 1, 5, 10, 45];
const SPEEDS = [0.1, 0.5, 1, 2, 5];

function Jog({ cfg, a, send, svcBusy, hardware, tripped }) {
  const [step, setStep] = useState(1);
  const [speed, setSpeed] = useState(1);
  const [to, setTo] = useState('');
  const [armed, setArmed] = useState(false);
  const [reply, setReply] = useState(null);
  const faulted = a?.state === 'FAULT' || a?.state === 'FAULT_REACTION_ACTIVE';
  useEffect(() => { if (faulted || tripped) setArmed(false); }, [faulted, tripped]);
  const lim = cfg.limits || {};
  const speeds = SPEEDS.filter((v) => !(lim.max_vel_deg_s > 0) || v <= lim.max_vel_deg_s);
  const why = !a ? `${cfg.name} is not on the bus (mount-rt --axes?)`
    : !cfg.commissioned ? 'not commissioned: set counts_per_rev in the system file'
      : faulted ? 'drive in fault: reset it first'
        : tripped ? 'following-error trip latched: fault reset first'
          : svcBusy ? 'mount-svc has an active target: Hold or STOP it first'
            : hardware && !armed ? 'arm motion first' : '';
  const go = async (args) => {
    setReply({ ok: true, message: 'sending…' });
    const r = await send('jog', { axis: cfg.name, vel_deg_s: speed, acc_deg_s2: Math.min(2 * speed, lim.max_acc_deg_s2 || 2 * speed), ...args });
    setReply(r);
  };
  const goTo = () => {
    const v = Number(to);
    if (to.trim() === '' || !Number.isFinite(v)) { setReply({ ok: false, message: 'position in degrees' }); return; }
    go({ absolute: true, to_deg: v });
  };
  return html`<div class="jog">
    ${hardware && html`<label class="arm"><input type="checkbox" checked=${armed} disabled=${!a || !cfg.commissioned} onChange=${(e) => setArmed(e.target.checked)} />
      Arm motion: I can see the mount and the path and cables are clear</label>`}
    <div class="toolbar">
      <label>Step <${Select} value=${step} onChange=${setStep} options=${STEPS.map((s) => [s, `${s}°`])} /></label>
      <label>Speed <${Select} value=${speed} onChange=${setSpeed} options=${speeds.map((s) => [s, `${s} °/s`])} /></label>
    </div>
    <div class="grid2">
      <button class="btn" disabled=${!!why} onClick=${() => go({ by_deg: -step })} aria-label=${`Jog ${cfg.name} minus ${step} degrees`}>− ${step}°</button>
      <button class="btn" disabled=${!!why} onClick=${() => go({ by_deg: step })} aria-label=${`Jog ${cfg.name} plus ${step} degrees`}>+ ${step}°</button>
    </div>
    <div class="toolbar">
      <label style="flex:1;display:flex;gap:6px;align-items:center">Move to <input style="flex:1;min-width:0" value=${to} onInput=${(e) => setTo(e.target.value)} placeholder="axis °" aria-label=${`${cfg.name} absolute target in degrees`} /></label>
      <button class="btn" disabled=${!!why} onClick=${goTo}>Go</button>
    </div>
    ${why && html`<span class="small">${why}</span>`}
    ${reply && html`<div class=${'reply ' + (reply.ok ? '' : 'bad')}>${reply.message}</div>`}
  </div>`;
}

function AxisCard({ cfg, a, tel, send, status, history, now, hardware, lastFault, hello }) {
  const ref = useRef(null);
  useEffect(() => {
    if (ref.current) drawStrip(ref.current, { now_s: now / 1000, unit: '″', minTop: 2, aspect: 0.16, series: [{ points: history[cfg.name] || [], color: cssVar('--accent') }] });
  });
  const lim = cfg.limits || {};
  const state = a?.state || 'UNKNOWN';
  const enabled = state === 'OPERATION_ENABLED';
  const badge = state === 'OPERATION_ENABLED' ? 'ok' : state === 'FAULT' || state === 'FAULT_REACTION_ACTIVE' ? 'bad' : state === 'QUICK_STOP_ACTIVE' ? 'warn' : '';
  const svcBusy = !!status && ['SERVICE_STATE_WAITING', 'SERVICE_STATE_SLEWING', 'SERVICE_STATE_TRACKING'].includes(status.state) && status.target_kind !== 'jog';
  const di = a?.di ?? 0;
  const [hint, setHint] = useState('');
  const [refDeg, setRefDeg] = useState('');
  return html`<section class="panel axis" aria-label=${`Axis ${cfg.name}`}>
    <div class="head">
      <div><span class="axisname">${cfg.name}</span> <span class="small">${cfg.vendor} ${cfg.model} · ${cfg.simulated && hello?.backend !== 'sim' ? 'simulated' : `bus ${cfg.bus_position ?? '—'}`}</span></div>
      <span class=${'badge ' + badge}>${a ? STATE_LABEL[state] || state : 'no data'}</span>
    </div>
    ${cfg.mechanics && html`<span class="small">${cfg.mechanics}</span>`}
    <${StateLadder} state=${state} />
    <div class="cols">
      <div class="col">
        <h3>Position (axis frame)</h3>
        <div class="kv mono">
          <span class="k">Actual</span><span class="v">${!a ? '—' : cfg.commissioned ? f(a.act_deg) + '°' : counts(a.act_deg)}</span>
          <span class="k">Command</span><span class="v">${!a ? '—' : cfg.commissioned ? f(a.cmd_deg) + '°' : counts(a.cmd_deg)}</span>
          <span class="k">Cmd − act</span><span class="v">${a && cfg.commissioned ? f(a.err_arcsec, 1) + '″' : '—'}</span>
          <span class="k">Cmd velocity</span><span class="v">${a && cfg.commissioned ? f(a.cmd_vel_deg_s, 3) + ' °/s' : '—'}</span>
          <span class="k">Drive ferr</span><span class="v">${a ? a.ferr_counts + ' cnt' : '—'}</span>
          <span class="k">Buffered pts</span><span class="v">${a ? a.buffered : '—'}</span>
        </div>
        ${cfg.commissioned && html`<${RangeBar} min=${lim.min_deg} max=${lim.max_deg} value=${a?.act_deg} cmd=${a?.cmd_deg} />`}
        <h3>Controller</h3>
        <div class="leds">${FLAGS.map(([b, n]) => html`<${Led} on=${a && bit(a.flags, b)} kind=${b === 4 || b === 8 ? 'fault' : 'on'}>${n}<//>`)}</div>
        <h3>Inputs <span class="mono small">0x60FD ${a ? hex(di, 8) : ''}</span></h3>
        <div class="leds">${DI_BITS.map(([b, n]) => html`<${Led} on=${a && bit(di, b)} kind=${b < 2 ? 'fault' : 'on'}>${n}<//>`)}</div>
      </div>
      <div class="col">
        <h3>Statusword <span class="mono small">${a ? hex(a.sw) : ''}</span></h3>
        <div class="bits">${SW_BITS.map(([b, n, inv]) => {
          const on = a && bit(a.sw, b);
          const kind = (b === 3 || b === 13 || (b === 7) || b === 11) ? 'fault' : 'on';
          return html`<${Led} on=${on} kind=${kind} title=${`bit ${b}${inv ? ' (0 = quick stop active)' : ''}`}>${n}<//>`;
        })}</div>
        <h3>Fault</h3>
        <${FaultBox} a=${a} cfg=${cfg} last=${lastFault} send=${send} />
      </div>
    </div>
    <h3>Following error |cmd − act| · 60 s</h3>
    <canvas ref=${ref} role="img" aria-label=${`${cfg.name} following error over the last minute, arcseconds`}></canvas>
    <div class="cols">
      <div class="col">
        <h3>Power</h3>
        <div class="grid2">
          <button class="btn primary" disabled=${!a || enabled || !cfg.commissioned || a.commutation === 'fault'} onClick=${() => send('enable', { axis: cfg.name })} title=${!cfg.commissioned ? 'not commissioned' : ''}>Enable</button>
          <button class="btn" disabled=${!a} onClick=${() => send('disable', { axis: cfg.name })}>Disable</button>
        </div>
        <span class="small">Enable holds the current position. Disable decelerates to rest first${cfg.brake ? ', then the drive applies the brake' : ''}.</span>
        ${a?.commutation === 'searching' && html`<span class="small warn">The drive is finding the rotor angle: ${cfg.name} moves by itself for a while.</span>`}
        ${a?.commutation === 'fault' && html`<span class="small warn">Commutation check failed: ${a.commutation_fault}. The power stage stays off: engage the brake, power-cycle the drive, then restart mount-rt.</span>`}
        ${cfg.brake && html`
          <h3>Brake <span class=${`badge ${a?.brake === 'released' ? 'warn' : ''}`}>${a?.brake || '—'}${a?.brake_free ? ' · free' : ''}</span></h3>
          <div class="grid2">
            <button class="btn" disabled=${!a || enabled || a.brake_free}
              onClick=${() => send('brake', { axis: cfg.name, release: true })}
              title="release the brake without enabling the motor: the axis turns freely (e.g. to check the encoder by hand)">Release</button>
            <button class="btn" disabled=${!a || !a.brake_free}
              onClick=${() => send('brake', { axis: cfg.name, release: false })}>Engage</button>
          </div>
          ${a?.brake_free && html`<span class="small warn">${cfg.name} is unbraked and unpowered: it turns freely. Engage before leaving it.</span>`}`}
        ${cfg.homing && html`
          <h3>Homing</h3>
          <div class="grid2">
            <button class="btn" disabled=${!a || !cfg.commissioned || (a.homing && a.homing !== 'idle')}
              onClick=${() => send('home', hint === '' ? { axis: cfg.name } : { axis: cfg.name, hint_deg: Number(hint) })}
              title=${cfg.homing.flag === 'none'
                ? 'enable, find the reference mark nearest the saved (or given) position, and set the axis frame'
                : `enable, find the flag edge${cfg.homing.index ? ' and the next reference mark' : ''}, and set the axis frame`}>Home</button>
            <span class="mono small">${!a ? '—' : a.homing !== 'idle' ? a.homing + '…' : (a.homing_result || 'not homed')}
              ${a && bit(a.flags, 7) ? ` · offset ${f(a.home_offset_deg, 4)}°` : ''}</span>
          </div>
          ${cfg.homing.flag === 'none' ? html`
            <div class="kv mono">
              <span class="k">Saved position</span><span class="v">${a?.home_hint_deg != null ? f(a.home_hint_deg, 3) + '°' : html`<span class="warn">none</span>`}</span>
            </div>
            <label class="small">Approximate ${cfg.name} now (°), if no position is saved or the axis was moved:
              <input class="mono" type="number" step="1" value=${hint} onInput=${(e) => setHint(e.target.value)} placeholder="saved" style="width:6em" /></label>
            <span class="small">Heads for the reference mark nearest that position and fails if the mark is more than
              ${cfg.homing.hint_tolerance_deg ?? 10}° from where expected. Disable aborts.</span>`
          : html`<span class="small">Moves up to ${cfg.homing.max_travel_deg}° to find the flag. Disable aborts.</span>`}`}
        ${!cfg.homing && html`
          <h3>Reference</h3>
          <div class="grid2">
            <button class="btn" disabled=${!a || enabled || !cfg.commissioned || a.state === 'FAULT' || a.state === 'FAULT_REACTION_ACTIVE'}
              onClick=${() => send('set_position', { axis: cfg.name, position_deg: Number(refDeg || 0) })}
              title="latch the current position as this value (e.g. level ${cfg.name} with a bubble level, then latch 0)">Set position here</button>
            <span class="mono small">${!a ? '—' : bit(a.flags, 7) ? `set · offset ${f(a.home_offset_deg, 4)}°` : 'not set'}</span>
          </div>
          <label class="small">${cfg.name} now (°):
            <input class="mono" type="number" step="0.01" value=${refDeg} onInput=${(e) => setRefDeg(e.target.value)} placeholder="0" style="width:6em" /></label>
          <span class="small">Only while disabled. ${cfg.name} has no reference mark: the setting lasts until mount-rt or the drive restarts.</span>`}
        <h3>Configuration</h3>
        <div class="kv mono">
          <span class="k">counts/rev</span><span class="v">${cfg.counts_per_rev ?? html`<span class="warn">not set</span>`}</span>
          <span class="k">invert / offset</span><span class="v">${cfg.invert ? 'yes' : 'no'} / ${cfg.offset_deg}°</span>
          <span class="k">Soft limits</span><span class="v">${lim.min_deg}° … ${lim.max_deg}°</span>
          <span class="k">Max vel / acc</span><span class="v">${lim.max_vel_deg_s} °/s · ${lim.max_acc_deg_s2} °/s²</span>
          <span class="k">Max foll. error</span><span class="v">${lim.max_following_error_deg ?? html`<span class="warn">none</span>`}${lim.max_following_error_deg != null ? '°' : ''}</span>
        </div>
      </div>
      <div class="col">
        <h3>Jog (axis frame)</h3>
        <${Jog} cfg=${cfg} a=${a} send=${send} svcBusy=${svcBusy} hardware=${hardware} tripped=${tel?.tripped} />
      </div>
    </div>
  </section>`;
}

function BusPanel({ tel, hello, status, send, history, now }) {
  const ref = useRef(null);
  useEffect(() => {
    if (ref.current) drawStrip(ref.current, { now_s: now / 1000, minTop: 20, aspect: 0.22, series: [{ points: history.lat, color: cssVar('--accent') }] });
  });
  const fb = hello?.fieldbus || {};
  const anyFault = tel?.axes.some((a) => a.state === 'FAULT' || a.state === 'FAULT_REACTION_ACTIVE');
  return html`<section class="panel bus" aria-label="Bus and controller">
    <div class="head"><h2>EtherCAT · mount-rt</h2>
      <span class="small mono">${fb.backend || hello?.backend || '—'}${fb.interface ? ' on ' + fb.interface : ''} · ${fb.cycle_us || '—'} µs cycle</span></div>
    <div class="cols">
      <div class="col">
        <div class="kv mono">
          <span class="k">Cycles</span><span class="v">${tel ? Number(tel.loop.cycles).toLocaleString() : '—'}</span>
          <span class="k">Overruns</span><span class="v">${tel ? tel.loop.overruns : '—'}</span>
          <span class="k">Lost frames</span><span class="v">${tel ? tel.bus.lost : '—'}</span>
          <span class="k">WKC errors</span><span class="v">${tel ? tel.bus.wkc : '—'}</span>
          <span class="k">mount-svc</span><span class="v">${status ? (status.state || '').replace('SERVICE_STATE_', '').toLowerCase() : 'not running'}</span>
        </div>
        <div class="leds">
          <${Led} on=${tel?.inputs_fresh}>inputs fresh<//>
          <${Led} on=${tel?.enabled}>any enabled<//>
          <${Led} on=${tel?.tripped} kind="fault">FE trip latched<//>
          <${Led} on=${anyFault} kind="fault">drive fault<//>
        </div>
      </div>
      <div class="col" style="flex:2 1 320px">
        <h3>Loop wake-up latency · 60 s <span style="text-transform:none">(µs)</span></h3>
        <canvas ref=${ref} role="img" aria-label="Real-time loop wake-up latency over the last minute, microseconds"></canvas>
      </div>
      <div class="col actions" style="flex:0 0 200px">
        <button class="btn stop" onClick=${() => send('stop')}>STOP</button>
        <button class="btn" onClick=${() => send('fault_reset')} title="reset drive faults and a latched following-error trip">Fault reset</button>
        <button class="btn" onClick=${() => send('disable', { axis: '' })}>Disable all</button>
      </div>
    </div>
  </section>`;
}

function EventLog({ events }) {
  return html`<section class="panel" aria-label="Drive events">
    <h2>Drive events (this browser session)</h2>
    <div class="eventlog mono">
      ${events.length === 0 ? html`<span class="small">No state changes yet.</span>`
        : events.slice().reverse().map((e) => html`<div class=${e.bad ? 'bad' : ''}><span class="t">${e.t}</span> ${e.text}</div>`)}
    </div>
  </section>`;
}

// ---- frequency response (system identification, gateway ident.py) ---------------------------------
// A number field that keeps what is being typed. The panel re-renders with every telemetry
// update, so a field bound to the saved value is reset to it while typing (and the saved value
// lags fast typing). So the input owns its text: every valid keystroke saves the value, and
// the text is rewritten only while the field does not have focus (a preset, picked from its
// menu) or when it is left empty or invalid.
function NumField({ label, step, value, onValue }) {
  const ref = useRef(null);
  useEffect(() => {
    const el = ref.current;
    if (el && document.activeElement !== el && el.value !== String(value ?? '')) el.value = value ?? '';
  }, [value]);
  return html`<label>${label} <input type="number" step=${step} aria-label=${label} style="width:70px" ref=${ref}
    onBlur=${(e) => { if (e.target.value === '' || !Number.isFinite(Number(e.target.value))) e.target.value = value ?? ''; }}
    onInput=${(e) => {
      const t = e.target.value;
      if (t !== '' && Number.isFinite(Number(t))) onValue(Number(t));
    }} /></label>`;
}

// Measures an enabled axis with a multisine on its command while the drive's loops hold it:
// torque -> position for each encoder (the plant, shown as |G| w^2 J: 0 dB for a rigid body,
// peaks = resonances, dips = antiresonances), commanded -> actual (closed loop), the inertia,
// and notch suggestions in the drive's BiQuad format. Two passes cover the band: a shaped full
// sweep (inertia, low modes) and a flat high band at small amplitude (structural modes).
const PRESETS = {
  full: { label: 'Full band (shaped)', amplitude_arcsec: 30, f_lo_hz: 1, f_hi_hz: 450, period_s: 1, periods: 8, corner_hz: 30 },
  // Moving at a constant speed: bearing friction slides instead of acting as a spring, which
  // at standstill corrupts the low band (ident.py). Fast enough that the excitation never
  // reverses the axis; the move is ~(period x (periods + 2) + 1.5) s x speed plus the ramps.
  moving: { label: 'Full band, moving (~35°)', amplitude_arcsec: 10, f_lo_hz: 2, f_hi_hz: 450, period_s: 0.5, periods: 6, corner_hz: 30,
    move_deg_s: 5, move_acc_deg_s2: 5 },
  // The low band in detail (0.5 Hz bins: the speed/position loop peak, typically 3-8 Hz),
  // flat and larger than 'moving', which leaves 8-30 Hz in the noise. ~42° of travel.
  lowmoving: { label: 'Low band, moving (~42°)', amplitude_arcsec: 30, f_lo_hz: 1, f_hi_hz: 15, period_s: 2, periods: 4, corner_hz: 0,
    move_deg_s: 3, move_acc_deg_s2: 5 },
  high: { label: 'High band (flat)', amplitude_arcsec: 1.5, f_lo_hz: 100, f_hi_hz: 450, period_s: 1, periods: 10, corner_hz: 0 },
  // The drive's notches bypassed and its gains halved for the measurement (gateway drivemem.py):
  // the modes under the notches become measurable, so the notches can be re-centred after a
  // payload change. Smaller amplitude: nothing holds the torque at the modes down any more.
  high_off: { label: 'High band, notches off', amplitude_arcsec: 0.75, f_lo_hz: 100, f_hi_hz: 480, period_s: 1, periods: 12, corner_hz: 0,
    notches_off: true, gain_scale: 0.5 },
};

// The drive's BiQuads and loop gains as its memory holds them (read only), and a restore when a
// notches-off measurement was interrupted.
function DriveFilters({ ax, ask, memory }) {
  const [d, setD] = useState(null);
  const [msg, setMsg] = useState('');
  const read = async () => { const r = await ask('drive_filters', { axis: ax }); setMsg(r.ok ? '' : r.message); setD(r.ok ? r.data : null); };
  const restore = async () => {
    if (!window.confirm(`Write ${ax}'s saved filters and gains back to its drive? The axis is disabled for it and enabled again if it was.`)) return;
    const r = await ask('drive_restore', { axis: ax }); setMsg(r.message); read();
  };
  useEffect(() => { setD(null); setMsg(''); }, [ax]);
  if (!memory) return '';
  return html`<div class="drivefilters">
    <div class="toolbar"><button class="btn" onClick=${read}>Read drive filters</button>
      <span class="small">${ax}: ${memory.verified ? `memory map ${memory.firmware || ''}` : 'memory map not verified for this firmware: read only'}</span>
      ${d?.pending_restore && html`<button class="btn warn" onClick=${restore}>Restore filters</button>`}
      ${msg && html`<span class="small warn">${msg}</span>`}</div>
    ${d && html`<table class="mono small"><thead><tr><th>BQ</th><th>on</th><th>type</th><th>Hz</th><th>Q</th><th>stable</th></tr></thead><tbody>
      ${[...(d.speed_filters || []), ...d.filters].map((f) => html`<tr><td>${f.k}</td><td>${f.chain === 'speed' ? 'speed ref' : 'current ref'}</td><td>${f.type}</td><td>${f.freq_hz ?? '—'}</td><td>${f.q ?? '—'}</td><td>${f.stable ? 'yes' : 'NO'}</td></tr>`)}
      ${!d.filters.length && !d.speed_filters?.length ? html`<tr><td colspan="6">no active filters</td></tr>` : ''}
    </tbody></table>
    <div class="small mono">gains ${Object.entries(d.gains).map(([k, v]) => `${k} ${v}`).join(' · ')}</div>
    ${d.problems?.length ? html`<ul class="small warnlist">${d.problems.map((x) => html`<li>${x}</li>`)}</ul>` : ''}
    ${d.pending_restore ? html`<p class="small warn">A notches-off measurement was interrupted: the drive still runs with the changed filters and gains (until restored or reset).</p>` : ''}`}
  </div>`;
}
const LINK_TROUBLE = /timed out|connection lost|not connected/;
const GOOD_REL = 0.12;

function IdentPlots({ res }) {
  const plantRef = useRef(null), clRef = useRef(null);
  useEffect(() => {
    if (!res) return;
    const f = res.freq_hz;
    const curves = [];
    const enc = res.modes || {};
    if (enc.load) curves.push({ label: 'load encoder', color: cssVar('--accent') || '#4aa3ff', mag: enc.load.accelerance_db, good: res.plant_load.rel_err.map((r) => r < GOOD_REL) });
    if (enc.motor) curves.push({ label: 'motor encoder', color: cssVar('--warn') || '#e0a040', mag: enc.motor.accelerance_db, good: res.plant_motor.rel_err.map((r) => r < GOOD_REL) });
    const marks = [
      ...res.resonances.map((d) => ({ f: d.freq_hz, label: `${Math.round(d.freq_hz)}`, color: cssVar('--ok') || '#3c3' })),
      ...res.antiresonances.map((d) => ({ f: d.freq_hz, label: `a${Math.round(d.freq_hz)}`, color: cssVar('--muted') })),
    ];
    drawBode(plantRef.current, { freq: f, curves, marks, ylabel: '|G| w² J  dB' });
    drawBode(clRef.current, { freq: f, curves: [{ label: 'commanded → actual', color: cssVar('--accent') || '#4aa3ff', mag: res.closed_loop.mag_db }], aspect: 0.3, ylabel: 'dB' });
  }, [res]);
  return html`<div class="identplots">
    <h3>Plant: torque → position, normalised (0 dB = rigid body)</h3>
    <canvas ref=${plantRef} role="img" aria-label="Plant frequency response"></canvas>
    <h3>Closed loop: commanded → actual position</h3>
    <canvas ref=${clRef} role="img" aria-label="Closed-loop frequency response"></canvas>
  </div>`;
}

// [209, 210, 211, 366, 367] -> '209–211, 366–367' (consecutive bins of 1/period spacing).
function ranges(fs) {
  const out = [];
  let a = fs[0], b = fs[0];
  const step = fs.length > 1 ? Math.min(...fs.slice(1).map((f, i) => f - fs[i])) : 1;
  for (const f of fs.slice(1)) {
    if (f - b <= step * 1.5) b = f; else { out.push(a === b ? `${a}` : `${a}–${b}`); a = b = f; }
  }
  out.push(a === b ? `${a}` : `${a}–${b}`);
  return out.join(', ');
}

function IdentResult({ res }) {
  const tr = res.tracking || {};
  return html`<div class="identresult">
    <div class="kv mono">
      <span class="k">Axis</span><span class="v">${res.axis} · ${res.time_utc || ''}</span>
      <span class="k">Inertia</span><span class="v">${res.inertia ?? '—'} ${res.inertia_units}</span>
      <span class="k">Closed loop</span><span class="v">−3 dB at ${tr.bandwidth_hz ?? '> band'} Hz · peak ${tr.peak_db} dB at ${tr.peak_hz} Hz</span>
      <span class="k">Torque</span><span class="v">peak ${res.torque_peak} ${res.torque_units}${res.saturated_fraction > 0.005 ? ` · at its peak ${(100 * res.saturated_fraction).toFixed(1)}% of the time` : ''}</span>
      ${res.drive_changes ? html`<span class="k">Drive</span><span class="v">notches ${res.drive_changes.bypassed.map((b) => b.freq_hz).join(', ')} Hz bypassed, gains ×${res.drive_changes.gain_scale} (restored after)</span>` : ''}
      ${res.torque_dropouts_hz?.length ? html`<span class="k">Torque dropouts</span><span class="v" title="frequencies where the drive's torque vanishes: its existing notch filters">${ranges(res.torque_dropouts_hz)} Hz (existing notches?)</span>` : ''}
    </div>
    ${res.warnings?.length ? html`<ul class="small warnlist">${res.warnings.map((w) => html`<li>${w}</li>`)}</ul>` : ''}
    <${IdentPlots} res=${res} />
    <table class="mono small modes"><thead><tr><th>Feature</th><th>Hz</th><th>Q</th><th>ζ</th><th>dB</th><th>encoder</th></tr></thead><tbody>
      ${res.resonances.map((d) => html`<tr><td>resonance</td><td>${d.freq_hz}</td><td>${d.q}</td><td>${d.zeta}</td><td>${d.prominence_db}</td><td>${d.encoder}</td></tr>`)}
      ${res.antiresonances.map((d) => html`<tr><td>antiresonance</td><td>${d.freq_hz}</td><td>${d.q}</td><td>${d.zeta}</td><td>${d.prominence_db}</td><td>${d.encoder}</td></tr>`)}
      ${!res.resonances.length && !res.antiresonances.length ? html`<tr><td colspan="6">no modes found in the well-measured band</td></tr>` : ''}
    </tbody></table>
    ${res.notches?.length ? html`<h3>Suggested notches (BiQuad at ${res.fs_hz} Hz, as the iPOS stores them)</h3>
      <table class="mono small notches"><thead><tr><th>Hz</th><th>Q</th><th>A1</th><th>A2</th><th>B0</th><th>B1</th><th>B2</th></tr></thead><tbody>
        ${res.notches.map((n) => html`<tr><td>${n.freq_hz}</td><td>${n.q}</td>${['A1', 'A2', 'B0', 'B1', 'B2'].map((k) => html`<td title=${n.coeffs[k.toLowerCase()]}>${n.ipos_hex[k]}</td>`)}</tr>`)}
      </tbody></table>
      <p class="small">Not applied: review against the plots first. A notch on a mode the speed loop does not excite costs phase for nothing.</p>` : ''}
  </div>`;
}

// ---- controller design (gateway tuning.py) -------------------------------------------------------
// From one or two measurements of an axis: a fitted plant model (checked against the controller in
// use: predicted vs measured command -> position), then the highest speed-loop bandwidth meeting
// the phase/gain margin, peak sensitivity, crossover and torque-noise limits, with notches at the
// modes the loop reaches. Nothing is written to a drive; in the simulator a design can be tried.
const fmt = (v, d = 1) => (v == null ? '—' : Number(v).toFixed(d));

function DesignPlots({ d }) {
  const lRef = useRef(null), gRef = useRef(null), cRef = useRef(null);
  useEffect(() => {
    if (!d?.proposed?.ok) return;
    const p = d.proposed, cur = d.current;
    const acc = cssVar('--accent') || '#4aa3ff', muted = cssVar('--muted'), ok = cssVar('--ok') || '#3c3';
    const curves = (key) => [...(cur ? [{ label: 'current', color: muted, mag: cur[key] }] : []), { label: 'proposed', color: acc, mag: p[key] }];
    // Integrators make |L| huge at low frequency: show the range around the crossover.
    drawBode(lRef.current, { freq: p.freq_hz, curves: curves('L_db'), aspect: 0.3, ylabel: '|L| dB', yrange: [-60, 60],
      marks: p.margins.crossover_hz ? [{ f: p.margins.crossover_hz, label: `${fmt(p.margins.crossover_hz)} Hz`, color: acc }] : [] });
    drawBode(gRef.current, { freq: p.freq_hz, curves: curves('Gd_db'), aspect: 0.3, ylabel: 'rad/N m dB' });
    if (d.model_check?.freq_hz) {
      const mc = d.model_check;
      drawBode(cRef.current, { freq: mc.freq_hz, aspect: 0.3, ylabel: 'dB', curves: [
        { label: 'measured', color: muted, mag: mc.measured_db }, { label: 'model', color: ok, mag: mc.predicted_db }] });
    }
  }, [d]);
  return html`<div class="identplots">
    <h3>Loop gain |L| (broken at the torque)</h3><canvas ref=${lRef} role="img" aria-label="Loop gain"></canvas>
    <h3>Torque disturbance → position (lower is stiffer)</h3><canvas ref=${gRef} role="img" aria-label="Disturbance response"></canvas>
    ${d.model_check?.freq_hz && html`<h3>Model check: command → position with the current controller</h3>
      <canvas ref=${cRef} role="img" aria-label="Model check"></canvas>`}
  </div>`;
}

function DesignPanel({ res, name, list, ask, hello }) {
  const [also, setAlso] = useState('');
  const [t, setT] = useState({ pm: 45, gm: 8, ms_db: 6 });
  const [d, setD] = useState(null);
  const [busy, setBusy] = useState('');
  useEffect(() => { setD(null); setAlso(''); }, [name]);
  const others = list.filter((x) => x.axis === res.axis && x.name !== name);
  const run = async () => {
    setBusy('designing…');
    const r = await ask('ident_design', { names: [name, ...(also ? [also] : [])], ...t });
    setBusy(r.ok ? '' : r.message);
    if (r.ok) setD(r.data);
  };
  const trySim = async () => {
    const r = await ask('sim_servo', { axis: d.axis, controller: d.proposed.controller, inertia: d.plant.inertia, fs_hz: d.fs_hz });
    setBusy(r.ok ? `${r.message} - measure again to compare with the prediction` : r.message);
  };
  const num = (k, label) => html`<label>${label} <input type="number" aria-label=${label} style="width:60px" value=${t[k]}
    onChange=${(e) => setT({ ...t, [k]: Number(e.target.value) })} /></label>`;
  const p = d?.proposed, cur = d?.current, pl = d?.plant;
  const row = (label, k, dg = 1, unit = '') => html`<tr><th>${label}</th><td>${cur ? fmt(cur.margins[k], dg) + unit : '—'}</td><td>${p?.ok ? fmt(p.margins[k], dg) + unit : '—'}</td></tr>`;
  const sim = (hello?.backend || '') === 'sim' || !!(hello?.axes || []).find((a) => a.name === res.axis)?.simulated;
  return html`<div class="design" aria-label="Controller design">
    <h3>Controller design</h3>
    <div class="toolbar">
      <label>Also use <${Select} aria-label="Second measurement" value=${also} options=${[['', '—'], ...others.map((x) => [x.name, `${x.time_utc || x.name} · ${x.spec?.f_lo_hz}–${x.spec?.f_hi_hz} Hz`])]} onChange=${setAlso} /></label>
      ${num('pm', 'PM °')} ${num('gm', 'GM dB')} ${num('ms_db', 'Ms dB')}
      <button class="btn primary" onClick=${run}>Design</button>
      ${sim && p?.ok && html`<button class="btn" onClick=${trySim} title="load the proposed controller into the simulated drive">Try in simulator</button>`}
    </div>
    ${busy && html`<span class="small">${busy}</span>`}
    ${d && html`<div>
      <div class="kv mono">
        <span class="k">Model</span><span class="v">J ${pl.inertia} · delay ${fmt(pl.tau_s * 1000, 2)} ms · fit ${Object.entries(pl.fit_db).map(([k, v]) => `${k} ${v} dB`).join(', ')}</span>
        ${d.model_check?.rms_db != null && html`<span class="k">Model check</span><span class=${'v' + (d.model_check.rms_db > 2 ? ' warn' : '')}>${d.model_check.rms_db} dB rms against the measured closed loop${d.model_check.rms_db > 2 ? ' - treat the design with care' : ''}</span>`}
      </div>
      <table class="mono small modes"><thead><tr><th>Mode Hz</th><th>ζ</th><th>load</th><th>motor</th></tr></thead><tbody>
        ${pl.modes.map((m) => html`<tr><td>${m.freq_hz}</td><td>${m.zeta}</td><td>${m.load}</td><td>${m.motor}</td></tr>`)}
      </tbody></table>
      ${pl.notes?.length ? html`<ul class="small">${pl.notes.map((n) => html`<li>${n}</li>`)}</ul>` : ''}
      ${p && !p.ok && html`<div class="small warn">${p.message}</div>`}
      <table class="mono small margins"><thead><tr><th></th><th>current</th><th>proposed</th></tr></thead><tbody>
        ${row('Crossover', 'crossover_hz', 1, ' Hz')} ${row('Phase margin', 'phase_margin_deg', 1, '°')} ${row('Gain margin', 'gain_margin_db', 1, ' dB')}
        ${row('Peak sensitivity', 'ms_db', 1, ' dB')} ${row('Bandwidth (−3 dB)', 'bandwidth_hz', 1, ' Hz')}
        ${row('Disturbance at 1 Hz', 'stiffness_db_1hz', 1, ' dB')} ${row('Torque noise rms', 'torque_noise_rms', 4)}
      </tbody></table>
      ${p?.ok && html`<table class="mono small gains"><thead><tr><th></th><th>kp_pos 1/s</th><th>kv</th><th>ki_speed 1/s</th><th>accel ff</th><th>speed fb</th></tr></thead><tbody>
          ${cur && html`<tr><th>current</th><td>${fmt(cur.controller.kp_pos, 2)}</td><td>${fmt(cur.controller.kv, 3)}</td><td>${fmt(cur.controller.ki_speed, 2)}</td><td>${fmt(cur.controller.accel_ff, 2)} J</td><td>${cur.controller.speed_feedback}</td></tr>`}
          <tr><th>proposed</th><td>${fmt(p.controller.kp_pos, 2)}</td><td>${fmt(p.controller.kv, 3)}</td><td>${fmt(p.controller.ki_speed, 2)}</td><td>${fmt(p.controller.accel_ff, 2)} J</td><td>${p.controller.speed_feedback}</td></tr>
        </tbody></table>
        <table class="mono small notches"><thead><tr><th>Filter</th><th>Hz</th><th>Q</th><th>A1</th><th>A2</th><th>B0</th><th>B1</th><th>B2</th></tr></thead><tbody>
          ${p.controller.filters.map((f) => html`<tr><td>${f.type}${f.kept ? ' (kept)' : ''}</td><td>${f.freq_hz}</td><td>${f.q}</td>${['A1', 'A2', 'B0', 'B1', 'B2'].map((k) => html`<td>${f.ipos_hex[k]}</td>`)}</tr>`)}
        </tbody></table>
        ${d.kept_notches?.length ? html`<p class="small">Kept: existing notches with no measurable mode near them (a mode under a notch cannot be measured).</p>` : ''}
        <p class="small">Gains are in load-side units (${res.torque_units}); kv is torque per rad/s at the load. Not written to the drive.</p>`}
      <${DesignPlots} d=${d} />
    </div>`}
  </div>`;
}

function IdentPanel({ hello, tel, ask }) {
  const axes = (hello?.axes || []).filter((a) => a.commissioned);
  const [axis, setAxis] = useState('');
  const [p, setP] = useState(PRESETS.full);
  const [job, setJob] = useState(null);
  const [list, setList] = useState([]);
  const [shown, setShown] = useState(null);
  const [shownName, setShownName] = useState('');
  const ax = axis || axes[0]?.name || '';
  const enabled = tel?.axes.find((a) => a.axis === ax)?.state === 'OPERATION_ENABLED';
  const mem = axes.find((a) => a.name === ax)?.memory;
  const refresh = async () => { const r = await ask('ident_list', {}); if (r.ok) setList(r.data); };
  useEffect(() => { if (hello) refresh(); }, [!!hello]); // after the gateway link is up
  useEffect(() => {
    if (!job?.id || job.state !== 'running') return undefined;
    const t = setTimeout(async () => {
      const r = await ask('ident_status', { job: job.id });
      if (r.ok) {
        setJob(r.data);
        if (r.data.state === 'done') { setShown(r.data.result); setShownName(r.data.file); refresh(); }
      } else if (LINK_TROUBLE.test(r.message || '')) setJob({ ...job, link: r.message });
      else setJob({ ...job, state: 'error', progress: r.message });
    }, 1000);
    return () => clearTimeout(t);
  }, [job]);
  const start = async () => {
    const secs = p.period_s * (Number(p.periods) + 2);
    const mv = p.move_deg_s ? ` ${ax} moves at ${p.move_deg_s} °/s during the measurement, about ${Math.round(Math.abs(p.move_deg_s) * (secs + 1.5 + Math.abs(p.move_deg_s) / (p.move_acc_deg_s2 || 2)))}° ${p.move_deg_s > 0 ? 'in the + direction' : 'in the − direction'}, and stops there.` : '';
    const off = p.notches_off ? ` Its drive's notch filters are bypassed and its gains scaled ×${p.gain_scale} for the measurement (the axis is disabled and enabled again around each change), then restored.` : '';
    if (!window.confirm(`Measure ${ax}: the mount holds, then ${ax} is moved by a multisine of up to about ±${p.amplitude_arcsec}″ for ${secs} s (${p.f_lo_hz}–${p.f_hi_hz} Hz).${mv}${off} Continue?`)) return;
    const r = await ask('ident_start', { axis: ax, ...p });
    setJob(r.ok ? { id: r.data.job, state: 'running', percent: 0, progress: r.message } : { state: 'error', progress: r.message });
  };
  const field = (k, label, step) => html`<${NumField} label=${label} step=${step} value=${p[k]}
    onValue=${(v) => setP((q) => ({ ...q, [k]: v }))} />`;
  const load = async (name) => { const r = await ask('ident_get', { name }); if (r.ok) { setShown(r.data); setShownName(name); } };
  return html`<section class="panel ident" aria-label="Frequency response">
    <div class="head"><h2>Frequency response</h2><span class="small">system identification · the axis must be enabled</span></div>
    <div class="toolbar">
      <label>Axis <${Select} aria-label="Identification axis" value=${ax} options=${axes.map((a) => [a.name, a.name])} onChange=${setAxis} /></label>
      <label>Preset <${Select} aria-label="Identification preset" value=${Object.keys(PRESETS).find((k) => PRESETS[k].label === p.label) || ''}
        options=${Object.entries(PRESETS).map(([k, v]) => [k, v.label])} onChange=${(k) => setP(PRESETS[k])} /></label>
      ${field('amplitude_arcsec', 'Amplitude ″', 0.5)} ${field('f_lo_hz', 'From Hz', 1)} ${field('f_hi_hz', 'To Hz', 10)}
      ${field('corner_hz', 'Corner Hz', 5)} ${field('period_s', 'Period s', 0.5)} ${field('periods', 'Periods', 1)}
      <span title="0 holds the axis; otherwise it moves at this speed (signed) so friction slides">${field('move_deg_s', 'Move °/s', 1)}</span>
      <label title=${mem?.verified ? 'bypass the drive\'s notches and scale its gains for the measurement' : 'needs a verified drive-memory map'}><input type="checkbox" aria-label="Notches off"
        disabled=${!mem?.verified} checked=${!!p.notches_off} onChange=${(e) => setP({ ...p, notches_off: e.target.checked, gain_scale: p.gain_scale ?? 0.5 })} /> Notches off</label>
      ${p.notches_off ? field('gain_scale', 'Gains ×', 0.05) : ''}
      <button class="btn primary" disabled=${!enabled || job?.state === 'running'} title=${enabled ? '' : 'enable the axis first'} onClick=${start}>Measure</button>
      ${job?.state === 'running' && html`<button class="btn" onClick=${() => ask('ident_abort', { job: job.id })}>Abort</button>`}
    </div>
    <${DriveFilters} ax=${ax} ask=${ask} memory=${mem} />
    ${job && html`<div class="mprogress" aria-live="polite">
      ${job.state === 'running' && html`<progress max="100" value=${job.percent || 0} aria-label="Identification progress"></progress>`}
      <span class=${'small mono' + (job.state === 'error' ? ' warn' : '')}>${job.state === 'running' ? `${job.percent || 0}% · ` : `${job.state}: `}${job.progress}${job.link ? ` · gateway not answering (${job.link}): retrying` : ''}</span>
    </div>`}
    ${list.length ? html`<div class="toolbar"><label>Earlier <${Select} aria-label="Earlier measurements" value=${''}
      options=${[['', '—'], ...list.map((x) => [x.name, `${x.axis} ${x.time_utc || ''} · J ${x.inertia ?? '—'} · ${x.spec?.f_lo_hz}–${x.spec?.f_hi_hz} Hz${x.resonances?.length ? ' · ' + x.resonances.map(Math.round).join('/') + ' Hz' : ''}`])]}
      onChange=${(n) => n && load(n)} /></label></div>` : ''}
    ${shown && html`<${IdentResult} res=${shown} />`}
    ${shown && shownName && html`<${DesignPanel} res=${shown} name=${shownName} list=${list} ask=${ask} hello=${hello} />`}
  </section>`;
}

export function DrivesScreen({ tel, hello, status, send, ask, history, now, events, faults }) {
  const axes = hello?.axes || [];
  const hardware = (hello?.backend || '') !== 'sim';
  return html`<div class="drives">
    <${BusPanel} tel=${tel} hello=${hello} status=${status} send=${send} history=${history} now=${now} />
    <div class="row">
      ${axes.map((cfg) => html`<${AxisCard} cfg=${cfg} a=${tel?.axes.find((x) => x.axis === cfg.name)} tel=${tel} send=${send}
        status=${status} history=${history} now=${now} hardware=${hardware && !cfg.simulated} lastFault=${faults[cfg.name]} hello=${hello} />`)}
      ${axes.length === 0 && html`<section class="panel"><span class="small">Waiting for the gateway's axis list…</span></section>`}
    </div>
    ${ask && html`<${IdentPanel} hello=${hello} tel=${tel} ask=${ask} />`}
    <${EventLog} events=${events} />
  </div>`;
}
