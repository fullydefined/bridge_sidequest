/**
 * Web Worker for background 2D Plane-Stress FEM & Live Stiffness Optimization.
 * Keeps the interactive CAD canvas at 60 FPS while solving or optimizing!
 */
'use strict';

importScripts(
  './constants.js?v=22',
  './geometry.js?v=22',
  './constraints.js?v=22',
  './booleanUnion.js?v=22',
  './optimizer.js?v=22',
  './fem.js?v=22'
);

const G = self.BridgeCAD.Geometry;
const K = self.BridgeCAD.Constraints;
const FEM = self.BridgeCAD.FEM;

let activeOpt = null;
let activeOptId = null;
let activeOptOpts = null;
let optCancelled = false;
let optTimer = null;

function collectTransfers(fem) {
  const list = [];
  if (!fem || !fem.ok) return list;
  for (const key of ['elemCx', 'elemCy', 'elemUx', 'elemUy', 'elemVm', 'elemTxy', 'elemTauMax']) {
    if (fem[key] && fem[key].buffer) list.push(fem[key].buffer);
  }
  return list;
}

function runOptTick() {
  if (!activeOpt) return;
  if (optCancelled || activeOpt.isFinished()) {
    const optRef = activeOpt;
    const id = activeOptId;
    const wasCancelled = optCancelled;
    const finalH = (activeOptOpts && activeOptOpts.finalH) || 2.0;
    activeOpt = null;
    activeOptId = null;
    optCancelled = false;
    optTimer = null;

    const finalRes = optRef.finalize(finalH);
    const transfers = collectTransfers(finalRes.fem);
    self.postMessage({ type: 'opt-done', id, cancelled: wasCancelled, result: finalRes }, transfers);
    return;
  }

  const prog = activeOpt.stepBatch(4);
  self.postMessage({ type: 'opt-progress', id: activeOptId, progress: prog });

  if (prog.done) {
    runOptTick();
  } else {
    optTimer = setTimeout(runOptTick, 0);
  }
}

self.onmessage = function (e) {
  const msg = e.data || {};
  if (msg.cmd === 'cancel') {
    optCancelled = true;
    return;
  }

  if (msg.cmd === 'solve') {
    try {
      const st = msg.state;
      const o = msg.options || {};
      // Use clampForRender: true so tight bends (where D < 2*rMin) still emit valid arcs/lines and mesh cleanly!
      const path = G.computeFilletedPath(st.nodes, st.rMin, { clampForRender: true, maxWrapDeg: st.maxWrapDeg });
      const sym = st.symmetry ? K.analyzeSymmetry(st.nodes).isSymmetric : false;
      const res = FEM.solveBridgeFEM(path, {
        lw: st.lw,
        thicknessMm: st.numLayers * st.lh,
        E: o.E,
        nu: o.nu !== undefined ? o.nu : 0.35,
        totalForceN: o.totalForceN,
        designSpace: st.designSpace,
        h: o.h || 2.0,
        useHalfSymmetry: sym,
        includeField: true,
      });
      const transfers = collectTransfers(res);
      self.postMessage({ type: 'solved', id: msg.id, result: res }, transfers);
    } catch (err) {
      self.postMessage({ type: 'solved', id: msg.id, result: { ok: false, error: err.message || String(err) } });
    }
    return;
  }

  if (msg.cmd === 'optimize') {
    try {
      if (optTimer) clearTimeout(optTimer);
      optCancelled = false;
      activeOptId = msg.id;
      activeOptOpts = msg.options || {};
      activeOpt = FEM.createStiffnessOptimizer(msg.state, activeOptOpts);
      if (activeOpt.isFinished()) {
        runOptTick();
      } else {
        optTimer = setTimeout(runOptTick, 0);
      }
    } catch (err) {
      activeOpt = null;
      self.postMessage({ type: 'opt-error', id: msg.id, error: err.message || String(err) });
    }
  }
};
