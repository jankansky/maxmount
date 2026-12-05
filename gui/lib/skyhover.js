// SPDX-License-Identifier: GPL-3.0-or-later
// Hovering over a path on a sky dome (drawSky): the nearest point within 14 px, and a tooltip.
import { html, useState } from '../vendor/preact-htm-standalone.module.js';
import { skyProjection } from './charts.js';

// points: [{ az, el, lines: [text, ...] }, ...] (only those above the horizon are picked).
// Returns [hover, onMouseMove, onMouseLeave]; hover = the point plus its canvas x, y.
export function useSkyHover(ref, points) {
  const [hover, setHover] = useState(null);
  const move = (e) => {
    if (!points?.length || !ref.current) return;
    const rect = ref.current.getBoundingClientRect();
    const mx = e.clientX - rect.left, my = e.clientY - rect.top;
    const P = skyProjection(ref.current);
    let best = null, bd = 14 * 14;
    for (const p of points) {
      if (p.el < -1) continue;
      const [x, y] = P(p.az, p.el);
      const d = (x - mx) ** 2 + (y - my) ** 2;
      if (d < bd) { bd = d; best = { ...p, x, y }; }
    }
    // The tooltip is placed in the canvas's positioned parent: add the canvas's offset in it
    // (a centred canvas sits inside a wider wrapper).
    if (best) { best.tx = best.x + ref.current.offsetLeft; best.ty = best.y + ref.current.offsetTop; }
    setHover(best);
  };
  return [hover, move, () => setHover(null), setHover];
}

export function SkyTip({ hover }) {
  if (!hover) return null;
  return html`<div class="sky-tip mono" role="tooltip" style=${`left:${Math.round(hover.tx + 12)}px; top:${Math.round(hover.ty - 10)}px`}>
    ${hover.lines.map((l, i) => html`${i ? html`<br />` : ''}${l}`)}</div>`;
}

// The sky at the site from the Sun's elevation (deg); null when not known.
export function skyState(sunEl) {
  if (sunEl == null || !Number.isFinite(Number(sunEl))) return null;
  return sunEl < -18 ? 'dark' : sunEl < -6 ? 'twilight' : 'day';
}
export function sunText(sunEl) {
  const t = skyState(sunEl);
  if (!t) return 'sky state unknown';
  return `${t === 'dark' ? 'dark sky' : t === 'twilight' ? 'twilight' : 'daylight'} (Sun ${Number(sunEl).toFixed(0)}°)`;
}

// A range for the hover: km, with lunar distances (384,400 km) beyond 20,000 km and au beyond
// 0.05 au.
export function rangeText(km) {
  const r = Number(km);
  if (!Number.isFinite(r) || r <= 0) return '';
  const k = Math.round(r).toLocaleString('en-US');
  if (r < 20000) return `range ${k} km`;
  const ld = r / 384400, au = r / 149597870.7;
  return au >= 0.05 ? `range ${au.toFixed(3)} au (${ld.toFixed(0)} LD)` : `range ${k} km (${ld.toFixed(ld < 10 ? 2 : 1)} LD)`;
}
