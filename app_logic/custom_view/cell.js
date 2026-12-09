// Lens cell panels of the custom view: the lens mount (which lens is where)
// and the lens position in front of the camera (x / y across the beam, z and
// beam diameter along it). Plain SVG, no library (no CDN on a show floor).
//
// Inputs: /api/context (held_lens, next_slot, n_slots), the hub channels
// lens_pose / cell_geometry / lens_calibration / result
// (see __init__.py), passed in by index.html through CellView.update(state).
(function (global) {
    'use strict';

    const TRAIL_S = 12;            // seconds of lens path drawn in the x/y view
    const NS = 'http://www.w3.org/2000/svg';
    const css = getComputedStyle(document.documentElement);
    const token = (name, fallback) => css.getPropertyValue(name).trim() || fallback;
    const C = {
        accent: token('--color-accent', '#5DEFBF'),
        soft: token('--color-accent-soft', '#9DF5D7'),
        muted: token('--color-muted', '#9aa39f'),
        border: token('--color-border', '#2E4032'),
        text: token('--color-text', '#FCFDFC'),
        yellow: token('--color-yellow', '#ffd447'),
        red: token('--color-red', '#ff5a6b'),
        blue: token('--color-blue', '#3bb8ff'),
        orange: token('--color-orange', '#ff9b42'),
        grid: 'rgba(255, 255, 255, 0.06)',
    };

    const $ = id => document.getElementById(id);

    function el(name, attrs, parent) {
        const node = document.createElementNS(NS, name);
        Object.entries(attrs || {}).forEach(([k, v]) => node.setAttribute(k, v));
        if (parent) parent.appendChild(node);
        return node;
    }

    function text(parent, x, y, content, attrs) {
        const t = el('text', Object.assign({ x, y, fill: C.muted, 'font-size': 11 }, attrs || {}), parent);
        t.textContent = content;
        return t;
    }

    // --- Context (variables / params) ----------------------------------------

    let ctx = { held: 0, next: 1, nSlots: 4, ok: false };

    function readContext() {
        fetch('/api/context', { cache: 'no-store' })
            .then(r => r.json())
            .then((snap) => {
                const v = name => ((snap.variables || {})[name] || {}).value;
                const p = name => ((snap.params || {})[name] || {}).value;
                ctx = {
                    held: Number(v('held_lens')) || 0,
                    next: Number(v('next_slot')) || 1,
                    nSlots: Math.max(1, Number(p('n_slots')) || 4),
                    ok: !!snap.enabled,
                };
            })
            .catch(() => { ctx.ok = false; })
            .finally(() => setTimeout(readContext, 1000));
    }

    // --- Lens mount ---------------------------------------------------------

    function whereText(pose) {
        if (!pose) return 'position unknown';
        if (pose.where === 'beam') return 'in the beam';
        if (pose.where === 'slot') return `at slot ${pose.slot}`;
        if (pose.where === 'moving') return 'moving';
        return 'position unknown';
    }

    function renderMount(pose) {
        const svg = $('mount-svg');
        if (!svg) return;
        const n = ctx.nSlots;
        const pitch = 64;
        const w = Math.max(n * pitch + 24, 280);
        const h = 118;
        svg.setAttribute('viewBox', `0 0 ${w} ${h}`);
        svg.replaceChildren();
        const x0 = (w - n * pitch) / 2 + pitch / 2;
        const cy = 62;
        // holder bar
        el('rect', { x: x0 - pitch / 2 + 4, y: cy - 26, width: n * pitch - 8, height: 52, rx: 8,
            fill: 'rgba(255,255,255,0.03)', stroke: C.border }, svg);
        const gripperAt = pose && pose.where === 'slot' ? pose.slot : null;
        for (let k = 1; k <= n; k++) {
            const x = x0 + (k - 1) * pitch;
            const held = ctx.held === k;
            const next = !ctx.held && ctx.next === k;
            // socket
            el('circle', { cx: x, cy, r: 20, fill: '#07100a', stroke: next ? C.accent : C.border,
                'stroke-width': next ? 2 : 1.2 }, svg);
            if (!held) {
                // a lens: glass disc with a highlight
                el('circle', { cx: x, cy, r: 15, fill: 'rgba(93,239,191,0.18)', stroke: C.accent, 'stroke-width': 1.5 }, svg);
                el('path', { d: `M ${x - 8} ${cy - 6} A 10 10 0 0 1 ${x + 2} ${cy - 11}`, fill: 'none',
                    stroke: C.soft, 'stroke-width': 2, 'stroke-linecap': 'round', opacity: 0.8 }, svg);
            } else {
                el('circle', { cx: x, cy, r: 15, fill: 'none', stroke: C.muted, 'stroke-width': 1.2,
                    'stroke-dasharray': '3 3' }, svg);
            }
            if (gripperAt === k) {        // the gripper is over this slot
                el('path', { d: `M ${x - 14} ${cy - 40} L ${x - 14} ${cy - 28} M ${x + 14} ${cy - 40} L ${x + 14} ${cy - 28} M ${x - 14} ${cy - 40} L ${x + 14} ${cy - 40}`,
                    stroke: C.yellow, 'stroke-width': 3, fill: 'none', 'stroke-linecap': 'round' }, svg);
            }
            text(svg, x, cy + 42, `Slot ${k}`, { 'text-anchor': 'middle', fill: held || next ? C.text : C.muted, 'font-weight': held || next ? 700 : 400 });
            const tag = held ? 'IN GRIPPER' : next ? 'NEXT' : '';
            if (tag) text(svg, x, 14, tag, { 'text-anchor': 'middle', fill: held ? C.yellow : C.accent, 'font-size': 10, 'font-weight': 700, 'letter-spacing': '0.08em' });
        }
    }

    // --- Lens position: x / y across the beam -----------------------------------

    // Lens x / y (mm from the align pose) putting the beam on the centre of the
    // active area, at lens height z: interpolated in the calibration's
    // beam_centre_mm ([[x, y, z], ...] over its z range). Null before any
    // calibration (the dot then stays at the align pose).
    function beamCentre(cal, z) {
        const path = cal && Array.isArray(cal.beam_centre_mm) ? cal.beam_centre_mm : null;
        if (!path || !path.length) return null;
        if (path.length === 1 || typeof z !== 'number') {
            const mid = path[Math.floor(path.length / 2)];
            return [mid[0], mid[1]];
        }
        if (z <= path[0][2]) return [path[0][0], path[0][1]];
        for (let i = 1; i < path.length; i++) {
            const a = path[i - 1], b = path[i];
            if (z <= b[2]) {
                const t = (z - a[2]) / ((b[2] - a[2]) || 1);
                return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
            }
        }
        const last = path[path.length - 1];
        return [last[0], last[1]];
    }

    function renderXY(trail, pose, cal) {
        const svg = $('xy-svg');
        if (!svg) return;
        const S = 180;
        svg.setAttribute('viewBox', `0 0 ${S} ${S}`);
        svg.replaceChildren();
        const atBeam = pose && pose.where === 'beam' && pose.offset_mm;
        // drawn relative to the beam centre (the red dot, always in the middle):
        // where the lens puts the beam on the centre of the active area, at the
        // lens's current z; the align pose until a calibration says
        const centre = beamCentre(cal, atBeam ? pose.offset_mm[2] : null) || [0, 0];
        const rel = o => [o[0] - centre[0], o[1] - centre[1]];
        const pts = trail.filter(p => p.where === 'beam' && p.offset_mm).map(p => rel(p.offset_mm));
        let R = 1;
        pts.forEach(o => { R = Math.max(R, Math.abs(o[0]) * 1.25, Math.abs(o[1]) * 1.25); });
        R = Math.min(10, R <= 1 ? 1 : R <= 2 ? 2 : R <= 3 ? 3 : R <= 5 ? 5 : 10);
        const m = 18;
        const sc = (S / 2 - m) / R;
        const X = x => S / 2 + x * sc;
        const Y = y => S / 2 - y * sc;            // tool-frame +y up
        // grid every 1 mm (0.5 mm when zoomed in)
        const step = R <= 1 ? 0.25 : R <= 3 ? 0.5 : 1;
        for (let v = -R; v <= R + 1e-9; v += step) {
            const major = Math.abs(v - Math.round(v)) < 1e-9;
            el('line', { x1: X(v), y1: Y(-R), x2: X(v), y2: Y(R), stroke: major ? 'rgba(255,255,255,0.09)' : C.grid }, svg);
            el('line', { x1: X(-R), y1: Y(v), x2: X(R), y2: Y(v), stroke: major ? 'rgba(255,255,255,0.09)' : C.grid }, svg);
        }
        el('rect', { x: X(-R), y: Y(R), width: 2 * R * sc, height: 2 * R * sc, fill: 'none', stroke: C.border }, svg);
        text(svg, X(R), S - 6, `±${R} mm`, { 'text-anchor': 'end', 'font-size': 12 });
        text(svg, X(-R), m - 6, 'tool frame', { 'font-size': 12 });
        // the beam centre
        const beam = el('g', {}, svg);
        const bx = X(0), by = Y(0);
        el('circle', { cx: bx, cy: by, r: 9, fill: 'rgba(255,90,107,0.18)' }, beam);
        el('circle', { cx: bx, cy: by, r: 4, fill: 'rgba(255,90,107,0.55)' }, beam);
        el('circle', { cx: bx, cy: by, r: 1.6, fill: C.red }, beam);
        // trail, fading
        if (pts.length > 1) {
            const d = pts.map((o, i) => `${i ? 'L' : 'M'} ${X(o[0]).toFixed(1)} ${Y(o[1]).toFixed(1)}`).join(' ');
            el('path', { d, fill: 'none', stroke: C.accent, 'stroke-width': 1.4, opacity: 0.45,
                'stroke-linejoin': 'round' }, svg);
        }
        if (atBeam) {
            const [x, y] = rel(pose.offset_mm);
            const lx = X(Math.max(-R, Math.min(R, x)));
            const ly = Y(Math.max(-R, Math.min(R, y)));
            el('circle', { cx: lx, cy: ly, r: 11, fill: 'rgba(93,239,191,0.16)', stroke: C.accent, 'stroke-width': 2 }, svg);
            el('line', { x1: lx - 5, y1: ly, x2: lx + 5, y2: ly, stroke: C.accent }, svg);
            el('line', { x1: lx, y1: ly - 5, x2: lx, y2: ly + 5, stroke: C.accent }, svg);
        } else {
            el('rect', { x: X(-R), y: S / 2 - 16, width: 2 * R * sc, height: 32, fill: 'rgba(12,26,15,0.85)' }, svg);
            const msg = !pose ? 'No robot position'
                : pose.where === 'unknown' ? 'Poses load when a task starts' : `Lens ${whereText(pose)}`;
            text(svg, S / 2, S / 2 + 4, msg, { 'text-anchor': 'middle', fill: C.text, 'font-size': 12 });
        }
    }

    // --- Lens position: z and beam diameter (the focus curve) -------------------

    function renderZ(trail, pose, cal, geometry, beam, target) {
        const svg = $('z-svg');
        if (!svg) return;
        const W = 300, H = 262;
        svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
        svg.replaceChildren();
        const zl = cal ? Math.max(Math.abs(cal.z_limits_mm[0]), Math.abs(cal.z_limits_mm[1]))
            : geometry && geometry.z_limit_mm ? geometry.z_limit_mm : 5;
        let zMin = -zl - 0.5, zMax = zl + 0.5;
        const focusZ = cal && typeof cal.focus_z_mm === 'number' ? cal.focus_z_mm : null;
        if (focusZ !== null && focusZ > zMax && focusZ < zMax + 3) zMax = focusZ + 0.5;
        if (focusZ !== null && focusZ < zMin && focusZ > zMin - 3) zMin = focusZ - 0.5;
        const pts = cal && cal.points ? cal.points : [];
        let dMax = 200;
        pts.forEach(p => { dMax = Math.max(dMax, p[1]); });
        if (beam && beam.d) dMax = Math.max(dMax, beam.d);
        if (target && target.d) dMax = Math.max(dMax, target.d);
        dMax = Math.ceil(dMax * 1.1 / 100) * 100;
        const L = 38, Rm = 8, T = 22, B = 34;
        const X = z => L + (z - zMin) / (zMax - zMin) * (W - L - Rm);
        const Y = d => H - B - d / dMax * (H - T - B);
        // axes / grid
        const dStep = dMax > 800 ? 200 : 100;
        for (let d = 0; d <= dMax; d += dStep) {
            el('line', { x1: L, y1: Y(d), x2: W - Rm, y2: Y(d), stroke: C.grid }, svg);
            text(svg, L - 6, Y(d) + 4, d, { 'text-anchor': 'end', 'font-size': 12 });
        }
        const zStep = (zMax - zMin) > 8 ? 2 : 1;
        for (let z = Math.ceil(zMin / zStep) * zStep; z <= zMax; z += zStep) {
            el('line', { x1: X(z), y1: T, x2: X(z), y2: H - B, stroke: z === 0 ? 'rgba(255,255,255,0.18)' : C.grid }, svg);
            text(svg, X(z), H - B + 14, (z > 0 ? '+' : '') + z, { 'text-anchor': 'middle', 'font-size': 12 });
        }
        text(svg, W - Rm, H - 3, 'lens z from align pose (mm)', { 'text-anchor': 'end', 'font-size': 12 });
        text(svg, 2, 10, 'beam ⌀ (µm)', { 'font-size': 12 });
        // z limits: outside shaded
        if (cal || geometry) {
            const lo = cal ? cal.z_limits_mm[0] : -zl, hi = cal ? cal.z_limits_mm[1] : zl;
            el('rect', { x: X(zMin), y: T, width: Math.max(0, X(lo) - X(zMin)), height: H - T - B, fill: 'rgba(255,90,107,0.07)' }, svg);
            el('rect', { x: X(hi), y: T, width: Math.max(0, X(zMax) - X(hi)), height: H - T - B, fill: 'rgba(255,90,107,0.07)' }, svg);
        }
        // fitted focus curve and the calibration points
        if (cal && typeof cal.um_per_mm === 'number') {
            let d = '';
            for (let i = 0; i <= 120; i++) {
                const z = zMin + (zMax - zMin) * i / 120;
                const dd = Math.hypot(cal.focus_d_um, cal.um_per_mm * (z - focusZ));
                d += `${i ? 'L' : 'M'} ${X(z).toFixed(1)} ${Y(Math.min(dd, dMax)).toFixed(1)} `;
            }
            el('path', { d, fill: 'none', stroke: C.blue, 'stroke-width': 1.5, opacity: 0.7 }, svg);
            if (focusZ >= zMin && focusZ <= zMax) {
                el('line', { x1: X(focusZ), y1: T, x2: X(focusZ), y2: H - B, stroke: C.blue, 'stroke-dasharray': '3 3', opacity: 0.6 }, svg);
                text(svg, X(focusZ) - 3, T + 10, 'focus', { 'text-anchor': 'end', fill: C.blue, 'font-size': 12 });
            } else if (focusZ !== null) {
                const right = focusZ > zMax;
                text(svg, right ? W - Rm - 2 : L + 2, T + 10, `${right ? '' : '← '}focus ${focusZ > 0 ? '+' : ''}${focusZ.toFixed(1)} mm${right ? ' →' : ''}`,
                    { 'text-anchor': right ? 'end' : 'start', fill: C.blue, 'font-size': 12 });
            }
            pts.forEach(p => el('circle', { cx: X(p[0]), cy: Y(p[1]), r: 2.2, fill: C.blue }, svg));
        } else {
            text(svg, (L + W - Rm) / 2, (T + H - B) / 2, 'Focus curve after the next calibration', { 'text-anchor': 'middle', 'font-size': 13 });
        }
        // target diameter
        if (target && target.d) {
            el('line', { x1: L, y1: Y(target.d), x2: W - Rm, y2: Y(target.d), stroke: C.yellow, 'stroke-dasharray': '5 4', opacity: 0.8 }, svg);
            text(svg, W - Rm - 2, Y(target.d) - 4, `target ${Math.round(target.d)} µm`, { 'text-anchor': 'end', fill: C.yellow, 'font-size': 12 });
        }
        // the lens: z from the robot, diameter from the camera
        const atBeam = pose && pose.where === 'beam' && pose.offset_mm;
        if (atBeam) {
            const z = Math.max(zMin, Math.min(zMax, pose.offset_mm[2]));
            el('line', { x1: X(z), y1: T, x2: X(z), y2: H - B, stroke: C.accent, opacity: 0.5 }, svg);
            el('path', { d: `M ${X(z) - 6} ${H - B + 1} L ${X(z) + 6} ${H - B + 1} L ${X(z)} ${H - B - 8} Z`, fill: C.accent }, svg);
            if (beam && beam.d) {
                el('circle', { cx: X(z), cy: Y(Math.min(beam.d, dMax)), r: 6, fill: 'rgba(93,239,191,0.25)', stroke: C.accent, 'stroke-width': 2 }, svg);
            }
        }
    }

    // --- Entry point ----------------------------------------------------------

    function update(state) {
        const pose = state.latest('lens_pose');
        const geometry = state.latest('cell_geometry');
        const cal = state.latest('lens_calibration');
        const result = state.latest('result');
        const data = result && result.data ? result.data : {};
        const beam = data.found ? { d: data.diameter_um } : null;
        const tgt = data.target && data.target.enabled && !data.target.done ? { d: data.target.diameter_um } : null;

        const since = state.now - TRAIL_S;
        const trail = (state.channels.lens_pose || []).filter(([t]) => t >= since).map(([, v]) => v);

        renderMount(pose);
        renderXY(trail, pose, cal);
        renderZ(trail, pose, cal, geometry, beam, tgt);
    }

    readContext();
    global.CellView = { update };
})(window);
