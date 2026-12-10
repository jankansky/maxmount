// SPDX-License-Identifier: GPL-3.0-or-later
// NEOs screen: near-Earth objects from the MPC NEO Confirmation Page, JPL Scout, JPL close
// approaches and JPL Sentry (gateway neo.py), prioritised; the selected object's ephemeris as
// seen from the site (fetched in the background), and Go to & track. NeoAlertBanner shows on
// every screen when an event reaches the alert level (system file neo.alert_level).
import { html, useState, useEffect, useRef, useMemo } from './vendor/preact-htm-standalone.module.js';
import { Select } from './lib/ui.js';
import { drawSky } from './lib/charts.js';
import { useSkyHover, SkyTip, skyState, sunText, rangeText } from './lib/skyhover.js';
import { utc, loadPref, savePref, mountAzEl } from './lib/util.js';

const LD_KM = 384400;
const iso = (ns) => new Date(Number(ns) / 1e6).toISOString();
const utcFull = (ns) => iso(ns).slice(0, 19).replace('T', ' ');   // 2026-12-04 00:35:00
const utcDT = (ns) => iso(ns).slice(5, 16).replace('T', ' ');     // 12-04 00:35
const PRIO_LABEL = { impact: 'IMPACT', critical: 'CRITICAL', high: 'high', medium: 'medium', low: 'low' };
const TRANSIENT = new Set(['bright supernova', 'neutron star merger']);
const fmtDays = (dt) => (Math.abs(dt) < 1 ? `${(dt * 24).toFixed(1)} h` : `${dt.toFixed(1)} d`);

function when(e, now) {
  if (e.time_ns) {
    const dt = (Number(e.time_ns) / 1e6 - now) / 86400e3;
    return html`<span title=${utcFull(e.time_ns) + ' UTC'}>${utcDT(e.time_ns)} <span class="muted">(${dt >= 0 ? 'in ' + fmtDays(dt) : fmtDays(-dt) + ' ago'})</span></span>`;
  }
  if (e.kind === 'impact risk') return e.impact_years || '—';
  return html`<span class="muted">on NEOCP now</span>`;
}

const links = (e) => {
  const d = encodeURIComponent(e.des);
  const l = [];
  if (e.kind === 'unconfirmed NEO') {
    l.push(['Scout', `https://cneos.jpl.nasa.gov/scout/#/object/${d}`]);
    l.push(['NEOCP', 'https://www.minorplanetcenter.net/iau/NEO/toconfirm_tabular.html']);
  } else {
    l.push(['SBDB', `https://ssd.jpl.nasa.gov/tools/sbdb_lookup.html#/?sstr=${d}`]);
    if (e.kind === 'impact risk') l.push(['Sentry', `https://cneos.jpl.nasa.gov/sentry/details.html#?des=${d}`]);
  }
  return l;
};

// ---- alerts ------------------------------------------------------------------------------------
const ACK_KEY = 'neo_ack';
const loadAck = () => new Set(loadPref(ACK_KEY, []));

function beep() {
  try {
    const ac = new (window.AudioContext || window.webkitAudioContext)();
    [0, 0.25, 0.5].forEach((t) => {
      const o = ac.createOscillator(), g = ac.createGain();
      o.frequency.value = 880; g.gain.value = 0.15;
      o.connect(g); g.connect(ac.destination);
      o.start(ac.currentTime + t); o.stop(ac.currentTime + t + 0.15);
    });
    setTimeout(() => ac.close(), 1500);
  } catch (e) { /* no audio */ }
}

// Banner across the top of every screen for unacknowledged alerts (NEOs, impacts on the Earth
// or the Moon, very bright supernovae and neutron-star mergers up tonight, and SOCRATES
// conjunctions that are close and visible at night), highest priority first; a sound and (if
// allowed) a desktop notification the first time each one appears. With the browser closed the
// gateway's ntfy push notifications cover impacts and transients. Acknowledged alerts are remembered in this
// browser; a higher priority for the same object is a new alert.
export function NeoAlertBanner({ alerts, open }) {
  const [ack, setAck] = useState(loadAck);
  const told = useRef(new Set());
  const list = (alerts || []).filter((a) => !ack.has(a.key));
  useEffect(() => {
    const fresh = list.filter((a) => !told.current.has(a.key));
    if (!fresh.length) return;
    fresh.forEach((a) => told.current.add(a.key));
    beep();
    try {
      if (window.Notification && Notification.permission === 'granted') {
        for (const a of fresh) new Notification(`${alertTitle(a)}: ${a.des}`, { body: a.reasons.join('; '), tag: a.key });
      }
    } catch (e) { /* not available (needs https or localhost) */ }
  });
  if (!list.length) return null;
  const acknowledge = (keys) => {
    const s = new Set([...ack, ...keys]);
    setAck(s);
    savePref(ACK_KEY, [...s].slice(-500));
  };
  const a = list[0];
  const conj = a.kind === 'conjunction', tr = TRANSIENT.has(a.kind);
  const showTip = conj ? 'Passes → Conjunctions (widen "within" hours if it is further ahead)' : tr ? 'Open the source page' : '';
  return html`<div class=${'neo-alert ' + a.priority} role="alert">
    <b>${alertTitle(a)}${list.length > 1 ? ` (${list.length})` : ''}:</b>
    <span><b>${a.des}</b> · ${conj || tr ? '' : `${a.kind} · ${PRIO_LABEL[a.priority] || a.priority} · `}${a.reasons.join('; ')}${a.visibility ? ` · ${a.visibility}` : ''}${a.time_ns ? ` · ${utcFull(a.time_ns)} UTC${tr ? ' (best tonight)' : ''}` : ''}</span>
    <span class="grow"></span>
    <button class="btn" title=${showTip} onClick=${() => open(a)}>Show</button>
    <button class="btn" onClick=${() => acknowledge([a.key])}>Acknowledge</button>
    ${list.length > 1 && html`<button class="btn" onClick=${() => acknowledge(list.map((x) => x.key))}>Acknowledge all</button>`}
  </div>`;
}

function alertTitle(a) {
  if (a.kind === 'conjunction') return 'Conjunction alert';
  if (a.kind === 'bright supernova') return 'Supernova alert';
  if (a.kind === 'neutron star merger') return 'GW merger alert';
  return a.priority === 'impact' ? 'IMPACT ALERT' : 'NEO alert';
}

// ---- screen ------------------------------------------------------------------------------------
// An interval above the mask: its dark part, or that it is in twilight / daylight only.
function darkness(u) {
  if (u.dark?.length) {
    const all = u.dark.length === 1 && u.dark[0][0] <= u.rise_ns + 60e9 && u.dark[0][1] >= u.set_ns - 60e9;
    return all ? 'all dark' : `dark ${u.dark.map(([a, b]) => `${utc(a).slice(0, 5)}–${utc(b).slice(0, 5)}`).join(', ')}`;
  }
  const worst = Math.max(u.sun_el_rise_deg ?? 99, u.sun_el_set_deg ?? 99), best = Math.min(u.sun_el_rise_deg ?? 99, u.sun_el_set_deg ?? 99);
  return best < -6 ? 'twilight, no dark sky' : worst >= -6 ? 'daylight' : 'daylight / twilight';
}

// Tonight (gateway neosky.py): is it worth observing from here? The best moment of tonight
// (Sun below -6 deg: the dark hours and the twilights) above the mask: predicted V against the
// faintest V the C8 + ZWO can measure there (the sky with the Moon and the twilight, the
// object's rate, extinction). "twilight" marks a best moment with the Sun above -12 deg, "near
// Sun" a solar elongation below 60 deg, where few surveys look and follow-up counts most. "too
// uncertain": bright enough, but its 1-sigma position is off by more than half the C8 field.
const VERDICT = {
  good: ['good', 'ok'], marginal: ['marginal', 'warn'], 'too faint': ['too faint', 'muted'], 'not up': ['not up', 'muted'],
  'no dark sky': ['no dark sky', 'muted'], 'no brightness': ['V unknown', 'muted'], pending: ['…', 'muted'],
  'too uncertain': ['too uncertain', 'muted'],
};
function tonightTitle(t) {
  if (!t) return 'select it to fetch its ephemeris';
  if (t.note && t.v == null) return t.note + (t.limit != null ? ` · limit V ${t.limit} at ${utc(t.best_ns).slice(0, 5)} UTC` : '');
  return `best ${utc(t.best_ns).slice(0, 5)} UTC: V ${t.v} against a limit of ${t.limit} (${t.margin >= 0 ? `${t.margin} mag to spare` : `${-t.margin} mag too faint`})`
    + ` · el ${t.el_deg}° · sky ${t.sky_mag} mag/″² · Moon ${Math.round(t.moon_illum_best * 100)}% lit, ${t.moon_el_deg > 0 ? `${t.moon_sep_deg}° away` : 'down'}`
    + (t.sun_el_deg != null ? ` · Sun ${t.sun_el_deg}°${t.twilight ? ' (twilight)' : ''}, ${t.elong_deg}° from the object${t.low_elong ? ': near the Sun, few surveys reach it' : ''}` : '')
    + (t.window ? ` · measurable ${utc(t.window[0]).slice(0, 5)}–${utc(t.window[1]).slice(0, 5)} UTC` : '') + ` · from ${t.from}, ${t.rate_arcsec_min}″/min`
    + (t.unc_arcmin != null ? ` · position ±${t.unc_arcmin}′ (1σ) against a ${t.field_arcmin}′ field${t.verdict === 'too uncertain' ? ': too uncertain to point at' : ''}` : '');
}
function TonightBadge({ t }) {
  if (!t) return html`<span class="muted" title=${tonightTitle(t)}>—</span>`;
  const [label, cls] = VERDICT[t.verdict] || [t.verdict, 'muted'];
  const ok = t.verdict === 'good' || t.verdict === 'marginal';
  return html`<span class=${'tonight ' + cls} title=${tonightTitle(t)}>${label}${t.best_ns && ok ? ` ${utc(t.best_ns).slice(0, 5)}` : ''}${ok && t.twilight ? ' ☀' : ''}${ok && t.low_elong ? html` <span class="tag-sun">near Sun</span>` : ''}</span>`;
}

export function NeoScreen({ active, ask, send, hello, tel, focus, setFocus }) {
  const [minPrio, setMinPrioState] = useState(loadPref('neo_min', 'medium'));
  const [obsOnly, setObsOnlyState] = useState(loadPref('neo_obs_only', false));
  const setObsOnly = (v) => { setObsOnlyState(v); savePref('neo_obs_only', v); };
  const [list, setList] = useState(null);
  const [detail, setDetail] = useState(null);
  const [reply, setReply] = useState(null);

  const [now, setNow] = useState(Date.now());
  const skyRef = useRef(null);
  const setMinPrio = (v) => { setMinPrioState(v); savePref('neo_min', v); };
  const sel = focus;
  const hoverPts = useMemo(() => (detail?.sky?.path || []).map((p) => ({ az: p.az_deg, el: p.el_deg,
    lines: [`${utcDT(p.t_ns)} UTC`, `az ${p.az_deg.toFixed(1)}° el ${p.el_deg.toFixed(1)}°`,
      ...(p.range_km ? [rangeText(p.range_km)] : []),
      ...(p.vmag != null ? [`V ≈ ${p.vmag.toFixed(1)} (from ${detail.sky.h_source === 'H' ? `H ${Number(detail.sky.h_used).toFixed(1)}` : 'its size'}; ±0.5 or more)`] : []),
      ...(p.limit != null && p.el_deg > 0 ? [`limit V ${p.limit.toFixed(1)} · sky ${p.sky_mag.toFixed(1)} mag/″²${p.moon_el_deg > 0 ? ` (Moon ${Math.round(p.moon_illum * 100)}% lit, ${p.moon_sep_deg}° away)` : ' (Moon down)'}`
        + (p.elong_deg != null ? ` · ${p.elong_deg}° from the Sun` : '')
        + (p.vmag != null ? (p.vmag <= p.limit ? ' · measurable' : ' · too faint') : '')] : []),
      sunText(p.sun_el_deg)] })), [detail?.sky]);
  const [hover, onSkyMove, onSkyLeave, setHover] = useSkyHover(skyRef, hoverPts);
  useEffect(() => setHover(null), [sel]);

  useEffect(() => {
    if (!active) return undefined;
    let live = true;
    const get = async () => {
      const r = await ask('neo_list', { min_priority: minPrio });
      if (live) setList(r.ok ? { ...r.data, message: r.message } : { events: [], message: r.message });
      setNow(Date.now());
    };
    get();
    const id = setInterval(get, 60000);
    return () => { live = false; clearInterval(id); };
  }, [active, minPrio]);

  // The selected event's ephemeris: poll while the gateway fetches it, then refresh each minute.
  useEffect(() => {
    if (!active || !sel) { setDetail(null); return undefined; }
    let live = true, timer = null;
    setDetail((d) => (d?.event?.key === sel ? d : { pending: true }));
    const get = async () => {
      const r = await ask('neo_detail', { key: sel });
      if (!live) return;
      setDetail(r.ok ? { ...r.data, message: r.message } : { error: r.message });
      timer = setTimeout(get, r.ok && r.data.state === 'pending' ? 3000 : 60000);
    };
    get();
    return () => { live = false; clearTimeout(timer); };
  }, [active, sel]);

  useEffect(() => {
    if (!skyRef.current) return;
    const s = detail?.sky;
    drawSky(skyRef.current, {
      maskEl: hello?.tracking?.horizon_min_el_deg ?? 10,
      mount: mountAzEl(tel),
      sun: tel?.sun ? [tel.sun.az_deg, tel.sun.el_deg] : null,
      preview: s ? s.path.map((p) => [p.az_deg, p.el_deg, true, skyState(p.sun_el_deg)]) : null,
      points: s ? [{ az: s.az_deg, el: s.el_deg, label: detail.event.des, sel: true }] : null,
      mark: hover ? [hover.az, hover.el] : null,
      labels: ['', ''],
    });
  });

  // Hovering over the path: the time, position and sky at the nearest point.

  const events = list?.events || [];
  // Observable tonight only: good, then marginal, each by priority then by the margin to spare.
  const ok = (e) => ['good', 'marginal'].includes(e.tonight?.verdict);
  const shown = !obsOnly ? events : events.filter(ok).sort((a, b) => (a.tonight.verdict === 'good' ? 0 : 1) - (b.tonight.verdict === 'good' ? 0 : 1)
    || b.rank - a.rank || (b.tonight.margin ?? 0) - (a.tonight.margin ?? 0));
  const ev = detail?.event || events.find((e) => e.key === sel);
  const s = detail?.sky;
  const wf = hello?.widefield?.fov_deg;
  const track = async () => {
    setReply({ ok: true, message: 'planning…' });
    setReply(await send('neo_track', { key: sel }));
  };
  const feeds = list?.feeds || {};
  const feedLine = Object.entries(feeds).map(([k, v]) => `${k} ${v.ok ? `${v.n}` : 'failing'}${v.t ? ` (${Math.round((now / 1000 - v.t) / 60)} min ago)` : ''}`).join(' · ');
  const row = (k, v) => html`<tr><th>${k}</th><td>${v}</td></tr>`;
  const unc = detail?.unc_arcmin_now ?? ev?.unc_arcmin;

  return html`<div class="neo-screen">
    <section class="panel" aria-label="NEO events">
      <div class="head"><h2>Near-Earth objects</h2>
        <label class="small">Show <${Select} aria-label="Minimum priority" value=${minPrio} onChange=${setMinPrio}
          options=${[['impact', 'impacts only'], ['critical', 'critical and up'], ['high', 'high and up'], ['medium', 'medium and up'], ['low', 'everything']]} /></label>
        <label class="check small" title="Only what the C8 + ZWO can measure tonight from here (good or marginal), best first">
          <input type="checkbox" checked=${obsOnly} onChange=${(e) => setObsOnly(e.target.checked)} /> Observable tonight</label>
        ${window.Notification && Notification.permission === 'default' && html`<button class="btn small" onClick=${() => Notification.requestPermission().then(() => setNow(Date.now()))}>Desktop notifications</button>`}
      </div>
      <span class="small">${list ? list.message : 'loading…'}${feedLine ? ` · feeds: ${feedLine}` : ''}</span>
      <div class="tablewrap"><table>
        <thead><tr><th>Priority</th><th>Object</th><th>Kind</th><th>When</th><th title="closest approach to Earth, lunar distances (LD)">Dist</th><th>V</th>
          <th title="motion against the stars (Scout)">Rate</th><th title="1-sigma position uncertainty (Scout)">Unc.</th><th title="altitude now (rough position)">Alt</th>
          <th title="Worth observing tonight? Predicted V against the faintest the C8 + ZWO can measure at its best moment tonight (Sun below −6°, the twilight sky and the Moon included). ☀: best in twilight; near Sun: under 60° from the Sun, where few surveys look. Hover for details.">Tonight</th><th>Why</th></tr></thead>
        <tbody class="mono">
          ${!shown.length && html`<tr class="empty"><td colspan="11">${list ? (obsOnly ? 'Nothing observable tonight at this priority.' : 'Nothing at this priority.') : 'Loading…'}</td></tr>`}
          ${shown.map((e) => html`<tr class=${e.key === sel ? 'selected' : ''} tabindex="0" aria-selected=${e.key === sel}
              onClick=${() => setFocus(e.key === sel ? null : e.key)} onKeyDown=${(k) => { if (k.key === 'Enter') setFocus(e.key); }}>
            <td><span class=${'prio ' + e.priority}>${PRIO_LABEL[e.priority]}</span></td>
            <td style="font-family:inherit"><b>${e.des}</b></td>
            <td style="font-family:inherit">${e.kind}</td>
            <td style="font-family:inherit">${when(e, now)}</td>
            <td>${e.ca_ld != null ? `${Number(e.ca_ld).toFixed(e.ca_ld < 10 ? 2 : 1)}` : '—'}</td>
            <td>${e.vmag != null ? Number(e.vmag).toFixed(1) : '—'}</td>
            <td>${e.rate_arcsec_min != null ? `${Number(e.rate_arcsec_min).toFixed(1)}″/m` : '—'}</td>
            <td>${e.unc_arcmin != null ? `${Number(e.unc_arcmin).toFixed(0)}′` : '—'}</td>
            <td>${e.el_now_deg != null ? `${Number(e.el_now_deg).toFixed(0)}°` : '—'}</td>
            <td style="font-family:inherit"><${TonightBadge} t=${e.tonight} /></td>
            <td class="why" style="font-family:inherit">${e.reasons.join('; ')}</td>
          </tr>`)}
        </tbody></table></div>
    </section>
    <div class="neo-side">
      <section class="panel" aria-label="NEO details">
        <div class="head"><h2>${ev ? ev.des : 'Selected'}</h2>${ev && html`<span class=${'prio ' + ev.priority}>${PRIO_LABEL[ev.priority]}</span>`}</div>
        ${!ev ? html`<span class="small">Select an event to fetch its ephemeris and see it from the site.</span>` : html`
          <table class="kv mono"><tbody>
            ${row('Kind', `${ev.kind} · ${ev.source}`)}
            ${row('Why', ev.reasons.join('; '))}
            ${ev.time_ns && row('Closest', `${utcFull(ev.time_ns)} UTC · ${Number(ev.ca_ld).toFixed(2)} LD (${Math.round(ev.ca_ld * LD_KM).toLocaleString()} km)`)}
            ${ev.kind === 'unconfirmed NEO' && ev.ca_ld != null && row('Closest', `may pass within ${Number(ev.ca_ld).toFixed(2)} LD`)}
            ${ev.ip != null && row('Impact', `p = ${Number(ev.ip).toExponential(1)} · ${ev.impact_years} · Palermo ${Number(ev.ps_max).toFixed(2)} · Torino ${ev.ts_max}`)}
            ${detail?.impact_fraction != null && row('Impactors', `${(detail.impact_fraction * 100).toFixed(1)}% of Scout's sampled orbits hit the Earth`)}
            ${row('Size', `${ev.h != null ? `H ${Number(ev.h).toFixed(1)}` : ''}${ev.size ? ` · ${ev.size}` : ''}${ev.vmag != null ? ` · V ${Number(ev.vmag).toFixed(1)}` : ''}`)}
            ${(ev.v_rel_km_s || ev.v_inf_km_s) && row('Speed', `${Number(ev.v_rel_km_s || ev.v_inf_km_s).toFixed(1)} km/s relative to Earth`)}
            ${unc != null && row('Uncertainty', html`${Number(unc).toFixed(1)}′ (1σ)${wf ? (unc / 60 > Math.min(...wf) / 2 ? html` · <span class="warn">wider than the widefield finder</span>` : ' · inside the widefield finder') : ''}`)}
            ${ev.n_obs && row('Observations', `${ev.n_obs} over ${Number(ev.arc_days || 0).toFixed(2)} d${ev.not_seen_days != null ? ` · last seen ${Number(ev.not_seen_days).toFixed(2)} d ago` : ''}`)}
            ${row('Links', html`${links(ev).map(([t, u]) => html`<a href=${u} target="_blank" rel="noopener">${t}</a> `)}`)}
          </tbody></table>
          <h3 class="sub">From the site</h3>
          ${detail?.pending || detail?.state === 'pending' ? html`<span class="small">Fetching the ephemeris${ev.ephem === 'scout' ? ' from JPL Scout (can take a minute or two)' : ' from JPL Horizons'}…</span>`
            : detail?.error || detail?.state === 'error' ? html`<span class="small warn">${detail.error || detail.message}</span>`
            : s && html`<table class="kv mono"><tbody>
              ${row('Now', `az ${s.az_deg.toFixed(1)}° el ${s.el_deg.toFixed(1)}° · ${s.el_deg >= (hello?.tracking?.horizon_min_el_deg ?? 10) ? 'up' : 'below the mask'}`)}
              ${row('Range', `${Math.round(s.range_km).toLocaleString()} km (${(s.range_km / LD_KM).toFixed(2)} LD) · parallax ${s.parallax_deg >= 0.1 ? s.parallax_deg.toFixed(2) + '°' : (s.parallax_deg * 3600).toFixed(0) + '″'}`)}
              ${row('Motion', `${(s.rate_stars_arcsec_min).toFixed(1)}″/min against the stars · mount ${s.rate_arcsec_s.toFixed(1)}″/s`)}
              ${row('Closest', `${utcDT(s.closest_ns)} UTC · ${Math.round(s.closest_km).toLocaleString()} km from the site`)}
              ${detail.tonight && row('Tonight', html`<${TonightBadge} t=${detail.tonight} /> <span class="small">${tonightTitle(detail.tonight)}</span>`)}
              ${row('Above mask', s.up.length ? html`${s.up.slice(0, 4).map((u) => html`${utcDT(u.rise_ns)}–${utc(u.set_ns).slice(0, 5)} (max ${u.max_el_deg.toFixed(0)}°) · ${darkness(u)}<br />`)}` : 'not within the ephemeris')}
              ${row('Ephemeris', `${detail.ephem_source} · fetched ${utc(detail.fetched_ns)} UTC`)}
            </tbody></table>`}
          <div class="neo-sky-wrap">
            <canvas ref=${skyRef} class="neo-sky" role="img" aria-label="Sky dome: the object's path over the next 24 h, now, mount"
              onMouseMove=${onSkyMove} onMouseLeave=${onSkyLeave}></canvas>
            <${SkyTip} hover=${hover} />
          </div>
          <span class="small">North up, east left · the path over the ephemeris (up to 24 h), above the horizon: <b>thick</b> dark sky (Sun below −18°) · thin: twilight · dotted: daylight · dot: now · ring: mount · hover for the time</span>
          <div class="toolbar">
            <button class="btn primary" disabled=${!s || detail?.state !== 'ok'} onClick=${track}>Go to & track</button>
          </div>
          ${reply && html`<span class=${'small' + (reply.ok ? '' : ' warn')}>${reply.message}</span>`}
          <${AcquirePanel} ev=${ev} ask=${ask} ready=${detail?.state === 'ok'} />
          <${MeasurePanel} ev=${ev} ask=${ask} sim=${hello?.backend === 'sim'} />
        `}
      </section>
    </div>
  </div>`;
}

// ---- Measure & report ------------------------------------------------------------------------------
// Frames the camera took of the selected object (on the Pi) -> plate solutions against Gaia,
// the object found by stacking along its predicted motion, a tracklet with uncertainties, the
// identification checks, and an ADES report saved on the Pi (gateway neomeasure.py). Nothing
// is submitted from here.
const MARK = { pass: '✔', warn: '⚠', fail: '✖' };
function download(name, text) {
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([text], { type: 'text/plain' }));
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}


// The measurement's result: plate solutions, verdict, checks, stamp, tracklet, ADES.
function MeasureResult({ res }) {
  const verdictCls = !res?.ok ? 'warn' : res.verdict.startsWith('consistent') ? 'ok' : res.verdict.startsWith('do not') ? 'bad' : 'warn';
  return html`<div>
    ${res && !res.ok && html`<div class="small warn">${res.message}</div>`}
    ${res && res.frames && html`<span class="small">Plate solutions: ${res.frames.filter((f) => f.ok).length} of ${res.frames.length} frames
      ${res.ref?.arcsec_per_px ? ` · ${res.ref.arcsec_per_px}″/px · FWHM ${res.fwhm_arcsec}″` : ''}
      ${res.frames.some((f) => f.ok) ? ` · rms ${Math.min(...res.frames.filter((f) => f.ok).map((f) => f.rms_arcsec)).toFixed(2)}–${Math.max(...res.frames.filter((f) => f.ok).map((f) => f.rms_arcsec)).toFixed(2)}″ against Gaia DR3` : ''}</span>`}
    ${res?.ok && html`
      <div class=${'verdict ' + verdictCls} role="status">${res.verdict}</div>
      <ul class="checks">${res.checks.map((c) => html`<li class=${c.status}><b>${MARK[c.status]} ${c.check}</b> <span>${c.detail}</span></li>`)}</ul>
      <div class="stampline">
        ${res.stamp_jpeg && html`<img class="stamp" alt="the object, stacked along its motion" src=${`data:image/jpeg;base64,${res.stamp_jpeg}`} />`}
        <span class="small">Stack along the motion: ${res.detection.rate_arcsec_min}″/min (predicted ${res.detection.rate_pred_arcsec_min}),
          S/N ${res.detection.snr}${res.detection.trail_arcsec ? `, trail ${res.detection.trail_arcsec}″ per exposure` : ''}${res.zp_mag != null ? ` · G zero point ${res.zp_mag}` : ''}</span>
      </div>
      <div class="tablewrap"><table class="mono">
        <thead><tr><th>UTC (mid)</th><th>RA</th><th>Dec</th><th>σ″</th><th>G</th><th>S/N</th><th title="observed minus predicted, east and north">O−C″</th></tr></thead>
        <tbody>${res.points.map((p) => html`<tr><td>${p.utc.slice(11)}</td><td>${p.ra}</td><td>${p.dec}</td><td>${p.sig_arcsec.toFixed(2)}</td>
          <td>${p.mag ?? '—'}</td><td>${p.snr}</td><td>${p.o_c_east_arcsec.toFixed(1)}, ${p.o_c_north_arcsec.toFixed(1)}</td></tr>`)}</tbody>
      </table></div>
      <h3 class="sub">ADES report</h3>
      ${!res.mpc_code_set && html`<div class="small warn">No MPC observatory code yet (system file reporting.mpc_code): the report says XXX.</div>`}
      <textarea class="ades mono" readonly rows="8" aria-label="ADES report">${res.ades}</textarea>
      <div class="toolbar">
        <button class="btn small" onClick=${() => download(res.report_file.split('/').pop(), res.ades)}>Download .psv</button>
        <span class="small">Saved on the Pi: ${res.report_file}. Check it with the MPC's ADES validator and submit it yourself.</span>
      </div>`}
  </div>`;
}

// A job keeps running on the Pi whatever happens to the link: a status poll that gets no reply
// (Wi-Fi drop, gateway busy) is retried, not taken as the job failing.
const LINK_TROUBLE = /timed out|connection lost|not connected/;
function nextJob(job, r) {
  if (r.ok) return { ...r.data };
  if (LINK_TROUBLE.test(r.message || '')) return { ...job, link: r.message, polls: (job.polls || 0) + 1 };
  return { ...job, state: 'error', progress: r.message };
}
const linkNote = (job) => (job?.link ? html` <span class="warn">· gateway not answering (${job.link}): retrying</span>` : '');

export function MeasurePanel({ ev, ask, sim }) {
  const [camera, setCamera] = useState(loadPref('measure_cam', 'zwo'));
  const [minutes, setMinutes] = useState(loadPref('measure_min', 60));
  const [frames, setFrames] = useState(null);
  const [job, setJob] = useState(null);
  const [busy, setBusy] = useState('');
  useEffect(() => { setJob(null); setFrames(null); }, [ev?.key]);
  const find = async () => {
    savePref('measure_cam', camera); savePref('measure_min', minutes);
    setFrames(await ask('neo_frames', { camera, minutes: Number(minutes) }));
  };
  useEffect(() => { if (ev) find(); }, [ev?.key, camera]);
  // Poll a running job.
  useEffect(() => {
    if (!job?.id || job.state !== 'running') return undefined;
    const t = setTimeout(async () => {
      const r = await ask('neo_measure_status', { job: job.id });
      setJob(nextJob(job, r));
    }, job.link ? 3000 : 1500);
    return () => clearTimeout(t);
  }, [job]);
  const measure = async () => {
    const r = await ask('neo_measure', { key: ev.key, camera, minutes: Number(minutes) });
    setJob(r.ok ? { id: r.data.job, state: 'running', progress: r.message } : { state: 'error', progress: r.message });
  };
  const synth = async () => {
    setBusy('writing a synthetic series…');
    const r = await ask('neo_synth', { key: ev.key, camera });
    setBusy(r.message);
    find();
  };
  const res = job?.result;
  return html`<div class="measure report">
    <h3 class="sub">Measure & report</h3>
    <div class="toolbar">
      <label>Camera <${Select} aria-label="Camera" value=${camera} onChange=${setCamera}
        options=${[['zwo', 'ZWO (C8)'], ['dslr', 'D500 (C8)'], ['widefield', 'Widefield']]} /></label>
      <label>Last <input type="number" aria-label="Minutes" min="1" max="1440" style="width:64px" value=${minutes}
        onChange=${(e) => setMinutes(e.target.value)} /> min</label>
      <button class="btn small" onClick=${find}>Find frames</button>
    </div>
    <span class="small">${frames ? frames.message : '…'}${frames?.ok && frames.data.count ? ` (${frames.data.files.slice(-3).join(', ')}${frames.data.count > 3 ? ', …' : ''})` : ''}</span>
    <div class="toolbar">
      ${sim && html`<button class="btn small" title="simulator only: frames with real Gaia stars and this object, as the camera would take them" onClick=${synth}>Synthesize a series</button>`}
      <button class="btn primary" disabled=${!frames?.data?.count || job?.state === 'running'} onClick=${measure}>Measure</button>
    </div>
    ${busy && html`<span class="small">${busy}</span>`}
    ${job?.state === 'running' && html`<div class="mprogress" aria-live="polite">
      <progress max="100" value=${job.percent || 0} aria-label="Measurement progress"></progress>
      <span class="small mono">${job.percent || 0}% · ${job.progress}${job.started ? ` · ${Math.round(Date.now() / 1000 - job.started)} s` : ''}${linkNote(job)}</span>
    </div>`}
    ${job?.state === 'error' && html`<div class="small warn">${job.progress}</div>`}
    ${res && html`<${MeasureResult} res=${res} />`}
  </div>`;
}

// ---- Acquire (ZWO) ---------------------------------------------------------------------------------
// Plans a series for the selected object (exposure from the star-trail limit, frames from an
// S/N model), and on Start: tracks it, sets up the ZWO, centres the object on a plate-solved
// frame, records the series as SER and measures it (gateway acquire.py). Nothing is submitted.
export function AcquirePanel({ ev, ask, ready }) {
  const [plan, setPlan] = useState(null);
  const [job, setJob] = useState(null);
  useEffect(() => { setPlan(null); setJob(null); }, [ev?.key]);
  useEffect(() => {
    if (!ev || !ready) return undefined;
    let live = true;
    const get = async () => { const r = await ask('neo_acquire_plan', { key: ev.key }); if (live) setPlan(r); };
    get();
    const id = setInterval(get, 60000);
    return () => { live = false; clearInterval(id); };
  }, [ev?.key, ready]);
  useEffect(() => {
    if (!job?.id || job.state !== 'running') return undefined;
    const t = setTimeout(async () => {
      const r = await ask('neo_acquire_status', { job: job.id });
      setJob(nextJob(job, r));
    }, job.link ? 3000 : 1000);
    return () => clearTimeout(t);
  }, [job]);
  const p = plan?.ok ? plan.data : null;
  const start = async () => {
    if (!window.confirm(`Acquire ${ev.des}: the mount will slew and track it, and the ZWO will record ${p.frames} × ${p.exp_s} s (${(p.duration_s / 60).toFixed(1)} min). Start?`)) return;
    const r = await ask('neo_acquire', { key: ev.key });
    setJob(r.ok ? { id: r.data.job, state: 'running', percent: 0, progress: r.message, log: [] } : { state: 'error', progress: r.message });
  };
  const abort = async () => { if (job?.id) await ask('neo_acquire_abort', { job: job.id }); };
  const res = job?.result?.measure;
  return html`<div class="measure acquire">
    <h3 class="sub">Acquire (ZWO)</h3>
    ${!ready ? html`<span class="small">Waiting for the ephemeris…</span>` : !plan ? html`<span class="small">Planning…</span>`
      : !plan.ok ? html`<span class="small warn">${plan.message}</span>` : html`
      <table class="kv mono"><tbody>
        <tr><th>Series</th><td>${p.frames} × ${p.exp_s} s = ${(p.duration_s / 60).toFixed(1)} min · gain ${p.gain} · RAW16, full sensor</td></tr>
        <tr><th>Expected</th><td>S/N ${p.snr} combined (${p.snr_frame} per frame) · V ${p.v} from ${p.v_source}</td></tr>
        <tr><th>Motion</th><td>${p.rate_arcsec_min}″/min · stars trail ${p.star_trail_arcsec}″ per frame · ${p.motion_arcsec}″ over the series</td></tr>
        <tr><th>Sky</th><td>el ${p.el_deg}°${p.up_for_min != null ? ` · above the mask for ${p.up_for_min} min` : ''}</td></tr>
      </tbody></table>
      ${p.warnings.length ? html`<ul class="small warnlist">${p.warnings.map((w) => html`<li>${w}</li>`)}</ul>` : ''}`}
    <div class="toolbar">
      <button class="btn primary" disabled=${!p?.ok || job?.state === 'running'} onClick=${start}>Start acquisition</button>
      ${job?.state === 'running' && html`<button class="btn" onClick=${abort}>Abort</button>`}
    </div>
    ${job && html`<div class="mprogress" aria-live="polite">
      ${job.state === 'running' && html`<progress max="100" value=${job.percent || 0} aria-label="Acquisition progress"></progress>`}
      <span class=${'small mono' + (job.state === 'error' ? ' warn' : '')}>${job.state === 'running' ? `${job.percent || 0}% · ` : `${job.state}: `}${job.progress}${job.state === 'running' ? linkNote(job) : ''}</span>
      ${job.log?.length ? html`<details><summary class="small">log</summary><pre class="small acqlog">${job.log.join('\n')}</pre></details>` : ''}
    </div>`}
    ${job?.result && html`<span class="small">${job.result.simulated_frames ? 'Simulator: measured a synthetic series with the recording\'s exposures and times. ' : ''}Recording: ${job.result.record_file || '—'} · centring ${job.result.centre}</span>`}
    ${res && html`<${MeasureResult} res=${res} />`}
  </div>`;
}
