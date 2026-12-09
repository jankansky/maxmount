// SPDX-License-Identifier: GPL-3.0-or-later
// Camera previews with DS9/JS9-style display controls. The camera service scales each frame
// (zscale, asinh, minmax or linear: camera.SCALES) into an 8-bit JPEG; here the browser maps
// those 8-bit values through a colour map with contrast and bias (DS9's formula), so changing
// them costs no round trip. Drag with the right mouse button (or shift + drag) on the image:
// sideways moves the bias, up and down the contrast, as in DS9 and JS9.
import { html, useEffect, useRef, useState } from '../vendor/preact-htm-standalone.module.js';
import { Select } from './ui.js';

// Colour maps: control points [position, r, g, b] (0-1), interpolated linearly.
const CMAPS = {
  grey: [[0, 0, 0, 0], [1, 1, 1, 1]],
  red: [[0, 0, 0, 0], [1, 1, 0, 0]],
  // DS9's heat: red rises first, then green, then blue.
  heat: [[0, 0, 0, 0], [0.34, 1, 0.34, 0], [0.65, 1, 0.65, 0], [1, 1, 1, 1]],
  // DS9's cool.
  cool: [[0, 0, 0, 0], [0.29, 0, 0.1, 0.55], [0.53, 0.05, 0.4, 1], [0.76, 0.1, 0.72, 1], [1, 1, 1, 1]],
  viridis: [[0, 0.267, 0.005, 0.329], [0.125, 0.283, 0.141, 0.458], [0.25, 0.254, 0.265, 0.53], [0.375, 0.207, 0.372, 0.553],
    [0.5, 0.164, 0.471, 0.558], [0.625, 0.128, 0.567, 0.551], [0.75, 0.267, 0.679, 0.481], [0.875, 0.578, 0.788, 0.283],
    [1, 0.993, 0.906, 0.144]],
  rainbow: [[0, 0, 0, 0], [0.15, 0.3, 0, 0.6], [0.3, 0, 0, 1], [0.45, 0, 0.9, 1], [0.6, 0, 1, 0], [0.75, 1, 1, 0],
    [0.9, 1, 0.4, 0], [1, 1, 0, 0]],
};
export const COLORMAPS = Object.keys(CMAPS);

function cmapAt(pts, x) {
  if (x <= pts[0][0]) return pts[0].slice(1);
  for (let i = 1; i < pts.length; i++) {
    if (x <= pts[i][0]) {
      const a = pts[i - 1], b = pts[i], t = (x - a[0]) / (b[0] - a[0] || 1);
      return [a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2]), a[3] + t * (b[3] - a[3])];
    }
  }
  return pts[pts.length - 1].slice(1);
}

// 256 entries x RGB: DS9's contrast and bias, x -> (x - bias) * contrast + 0.5, then the map.
function makeLut(view, colour) {
  const pts = CMAPS[colour ? 'grey' : view.cmap] || CMAPS.grey;
  const lut = new Uint8ClampedArray(256 * 3);
  for (let i = 0; i < 256; i++) {
    let x = (i / 255 - view.bias) * view.contrast + 0.5;
    x = Math.min(1, Math.max(0, x));
    if (view.invert) x = 1 - x;
    const c = cmapAt(pts, x);
    lut[3 * i] = c[0] * 255; lut[3 * i + 1] = c[1] * 255; lut[3 * i + 2] = c[2] * 255;
  }
  return lut;
}

export const DEFAULT_VIEW = { cmap: 'grey', contrast: 1, bias: 0.5, invert: false };
const isDefault = (v) => v.cmap === 'grey' && v.contrast === 1 && v.bias === 0.5 && !v.invert;

// The display settings of one camera's previews, remembered in this browser.
export function useColorView(key) {
  const storeKey = `maxmount.view.${key}`;
  const [view, setViewState] = useState(() => {
    try { return { ...DEFAULT_VIEW, ...JSON.parse(localStorage.getItem(storeKey) || '{}') }; } catch (e) { return { ...DEFAULT_VIEW }; }
  });
  const setView = (v) => {
    setViewState((old) => {
      const nv = typeof v === 'function' ? v(old) : { ...old, ...v };
      try { localStorage.setItem(storeKey, JSON.stringify(nv)); } catch (e) { /* private window */ }
      return nv;
    });
  };
  const drag = useRef(null);
  // Wrap a container's pointer handlers: right button or shift + left drags contrast/bias;
  // everything else goes to the original handlers (zoom, pan, pick).
  const wrap = (box) => ({
    ...box,
    onContextMenu: (e) => e.preventDefault(),
    onPointerDown: (e) => {
      if (e.button === 2 || (e.button === 0 && e.shiftKey)) {
        drag.current = { x: e.clientX, y: e.clientY, v0: view, w: e.currentTarget.clientWidth || 1, h: e.currentTarget.clientHeight || 1 };
        e.currentTarget.setPointerCapture(e.pointerId);
        e.preventDefault();
        return;
      }
      box.onPointerDown?.(e);
    },
    onPointerMove: (e) => {
      const d = drag.current;
      if (!d) { box.onPointerMove?.(e); return; }
      const dx = (e.clientX - d.x) / d.w, dy = (e.clientY - d.y) / d.h;
      setView({ bias: Math.min(1.5, Math.max(-0.5, d.v0.bias - dx)), contrast: Math.min(20, Math.max(0.05, d.v0.contrast * 10 ** (-2 * dy))) });
    },
    onPointerUp: (e) => {
      if (drag.current) { drag.current = null; return; }
      box.onPointerUp?.(e);
    },
    onPointerCancel: (e) => { drag.current = null; box.onPointerCancel?.(e); },
  });
  return { view, setView, wrap, reset: () => setView({ ...DEFAULT_VIEW, cmap: view.cmap }) };
}

// The frame (camframe message: jpeg base64, width, height) on a canvas, through the view's
// colour map. colour: an RGB camera (the D500): contrast and bias per channel, no colour map.
export function FramePreview({ frame, view, colour = false, alt, style }) {
  const ref = useRef(null);
  const decoded = useRef({ jpeg: null, data: null });
  const [, setTick] = useState(0);
  useEffect(() => {
    if (!frame?.jpeg || decoded.current.jpeg === frame.jpeg) return;
    let gone = false;
    const bytes = Uint8Array.from(atob(frame.jpeg), (c) => c.charCodeAt(0));
    createImageBitmap(new Blob([bytes], { type: 'image/jpeg' })).then((bm) => {
      if (gone) return;
      const c = document.createElement('canvas');
      c.width = bm.width; c.height = bm.height;
      const g = c.getContext('2d');
      g.drawImage(bm, 0, 0);
      decoded.current = { jpeg: frame.jpeg, data: g.getImageData(0, 0, bm.width, bm.height) };
      setTick((t) => t + 1);
    }).catch(() => { /* a bad frame: keep the last */ });
    return () => { gone = true; };
  }, [frame?.jpeg]);
  useEffect(() => {
    const src = decoded.current.data, cv = ref.current;
    if (!src || !cv) return;
    if (cv.width !== src.width || cv.height !== src.height) { cv.width = src.width; cv.height = src.height; }
    const g = cv.getContext('2d');
    if (isDefault(view)) { g.putImageData(src, 0, 0); return; }
    const lut = makeLut(view, colour);
    const out = g.createImageData(src.width, src.height);
    const s = src.data, o = out.data;
    if (colour) {
      for (let i = 0; i < s.length; i += 4) {
        o[i] = lut[3 * s[i]]; o[i + 1] = lut[3 * s[i + 1]]; o[i + 2] = lut[3 * s[i + 2]]; o[i + 3] = 255;
      }
    } else {
      for (let i = 0; i < s.length; i += 4) {
        const k = 3 * s[i];
        o[i] = lut[k]; o[i + 1] = lut[k + 1]; o[i + 2] = lut[k + 2]; o[i + 3] = 255;
      }
    }
    g.putImageData(out, 0, 0);
  });
  return html`<canvas ref=${ref} class="frameimg" role="img" aria-label=${alt} style=${style}></canvas>`;
}

const SCALE_TITLES = {
  zscale: 'zscale (IRAF/DS9): background and faint stars; bright stars saturate',
  asinh: 'asinh between the 0.5th and 99.9th percentiles: faint and bright together',
  minmax: 'linear from the darkest to the brightest pixel',
  linear: 'linear over the camera\'s full range (no stretch)',
};

// The dropdowns' options, built once (Select): an open dropdown survives the GUI's ~10 re-renders
// a second (rebuilding <option>s closes or resets it in Firefox, so a pick was lost).
const SCALE_OPTIONS = Object.keys(SCALE_TITLES).map((k) => [k, k]);
const CMAP_OPTIONS = COLORMAPS.map((k) => [k, k]);

// Scale (the camera service), colour map, invert and reset (this browser).
export function ViewControls({ cam, cmd, cv, colour = false }) {
  const scale = cam?.scale || (cam?.stretch ? 'zscale' : 'linear');
  const v = cv.view;
  return html`<span class="viewctl">
    <label class="small" title=${SCALE_TITLES[scale]}>Scale <${Select} aria-label="Preview scale" value=${scale}
      options=${SCALE_OPTIONS} onChange=${(k) => cmd({ scale: k })} /></label>
    ${!colour && html`<label class="small">Colour <${Select} aria-label="Colour map" value=${v.cmap}
      options=${CMAP_OPTIONS} onChange=${(k) => cv.setView({ cmap: k })} /></label>`}
    <label class="check small"><input type="checkbox" checked=${v.invert} onChange=${(e) => cv.setView({ invert: e.target.checked })} /> Invert</label>
    <button class="btn small" title="contrast 1, bias 0.5 (right-drag or shift-drag on the image to change them)"
      disabled=${v.contrast === 1 && v.bias === 0.5} onClick=${cv.reset}>Reset contrast</button>
  </span>`;
}

// What a preview shows: the scale and its black and white levels, in the frame's own units.
export function scaleTag(frame, view) {
  if (!frame?.scale) return '';
  const r = (x) => (Math.abs(x) >= 100 ? Math.round(x) : Number(x).toPrecision(3));
  const cb = view && (view.contrast !== 1 || view.bias !== 0.5) ? ` · c ${view.contrast.toFixed(2)} b ${view.bias.toFixed(2)}` : '';
  return `${frame.scale} ${r(frame.lo)}–${r(frame.hi)} (range ${r(frame.data_min)}–${r(frame.data_max)})${cb}`;
}

// A link that opens a saved FITS capture in the JS9 viewer (js9.html), binned on large frames.
export function inspectLink(frame) {
  const f = (frame?.files || []).find((p) => !p.startsWith('card:') && /\.(fits?|fts)$/i.test(p));
  if (!f) return null;
  // Previews of big frames are decimated (camera.frame_from_array, 1600 px): a 3008 px frame shows as 1504.
  const bin = Math.max(frame.width || 0, frame.height || 0) > 1200 ? 2 : 1;
  const theme = document.documentElement.dataset.theme || 'dark';
  // A colour camera's capture is its raw mosaic: open its luminance (the viewer can switch).
  return `js9.html?path=${encodeURIComponent(f)}&bin=${bin}&theme=${theme}${frame.color ? '&bayer=1&view=lum' : ''}`;
}
