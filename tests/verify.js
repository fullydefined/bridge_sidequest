/**
 * Automated Engineering Verification Suite for LFAM Bridge CAD (Circle-Tangent Engine).
 * Run with: node tests/verify.js
 */
'use strict';

const assert = require('assert');
const fs = require('fs');
const path = require('path');
const C = require('../js/constants.js');
const G = require('../js/geometry.js');
const K = require('../js/constraints.js');
const BU = require('../js/booleanUnion.js');
const E = require('../js/exporters.js');
const A1 = require('../js/gcodeA1.js');
const O = require('../js/optimizer.js');
const FEM = require('../js/fem.js');

let passed = 0;
let failed = 0;

function test(name, fn) {
  try {
    fn();
    console.log(`  [PASS] ${name}`);
    passed++;
  } catch (err) {
    console.error(`  [FAIL] ${name}`);
    console.error(`         ${err.message}`);
    failed++;
  }
}

function approx(actual, expected, tol, label) {
  if (Math.abs(actual - expected) > tol) {
    throw new Error(`${label || 'Value'}: expected ${expected} ± ${tol}, got ${actual}`);
  }
}

console.log('\n=== LFAM Bridge CAD Verification Suite ===\n');

// 1. TPAC Bead Dimensions vs BeadDimensions.xlsx
test('TPAC BeadDimensions.xlsx exact match (2, 4, 6, 9, 12 mm)', () => {
  const expected = [
    { d: 2,  r: 3, rectLh: 0.92, rectLw: 2.75, rndLh: 0.95, rndLw: 2.85 },
    { d: 4,  r: 4, rectLh: 1.59, rectLw: 6.34, rndLh: 1.63, rndLw: 6.52 },
    { d: 6,  r: 4, rectLh: 2.38, rectLw: 9.51, rndLh: 2.44, rndLw: 9.78 },
    { d: 9,  r: 4, rectLh: 3.57, rectLw: 14.27, rndLh: 3.67, rndLw: 14.67 },
    { d: 12, r: 5, rectLh: 4.25, rectLw: 21.27, rndLh: 4.35, rndLw: 21.74 },
  ];
  for (const row of expected) {
    const rect = C.computeBeadFromNozzle(row.d, row.r, 0.8, 'rectangular');
    const rnd  = C.computeBeadFromNozzle(row.d, row.r, 0.8, 'rounded');
    approx(rect.lh, row.rectLh, 0.015, `D=${row.d} rect Lh`);
    approx(rect.lw, row.rectLw, 0.015, `D=${row.d} rect Lw`);
    approx(rnd.lh,  row.rndLh,  0.015, `D=${row.d} rnd Lh`);
    approx(rnd.lw,  row.rndLw,  0.015, `D=${row.d} rnd Lw`);
  }
});

// 2. RPM calibration regression vs RPM2deposition.xlsx
test('RPM2deposition.xlsx linear fit accuracy', () => {
  for (const pt of C.RPM_CALIBRATION_POINTS) {
    approx(C.depositionToRpmPct(pt.deposition), pt.rpm, 1.2, `RPM at Q=${pt.deposition}`);
  }
});

// 3. Non-convex trapezoid design space containment
test('Non-convex trapezoid design space containment', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  assert.strictEqual(dsPoly.length, 8);
  assert(G.polygonSignedArea(dsPoly) > 0);
  assert.strictEqual(G.pointInPolygon({ x: 0, y: -25 }, dsPoly), true);
  assert.strictEqual(G.pointInPolygon({ x: -300, y: -10 }, dsPoly), false);
  assert.strictEqual(G.pointInPolygon({ x: 300, y: -10 }, dsPoly), false);
});

// 4. All 3 Starter Templates as Circle-Tangent nodes
test('All 3 starter templates pass radius, design space, hotspot, and STEP manifold checks', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const spec = C.getNozzleSpec(6);
  const bead = C.computeBeadFromNozzle(6, spec.ratio, 0.8, 'rounded');
  const lw = bead.lw, rMin = lw;

  for (const [key, tpl] of Object.entries(C.TEMPLATES)) {
    const cNodes = G.polygonToCircleNodes(tpl.build(C.DEFAULT_DESIGN_SPACE, lw, rMin, 0.85), rMin);
    const path = G.computeFilletedPath(cNodes, rMin, { clampForRender: false });
    assert.strictEqual(path.valid, true, `Template ${key} valid`);
    assert.strictEqual(G.hasCenterlineSelfIntersection(path), false, `Template ${key} no self-cross`);

    const box = G.checkPathInsideDesignSpace(path, dsPoly, lw, 0.05);
    assert.strictEqual(box.inside, true, `Template ${key} inside design space (minClearance=${box.minClearance.toFixed(2)})`);

    const adj = K.analyzeBeadAdjacency(path, lw, rMin, 0.85);
    assert.strictEqual(adj.hasHotspotViolation, false, `Template ${key} zero triple hotspots`);

    const union = BU.computeSolidUnion(path, lw, { maxArcDeg: 8.0 });
    const step = E.exportSTEP(path, lw, 51.24, { name: key, union });
    const mf = E.verifyStepManifold(step);
    assert.strictEqual(mf.ok, true, `Template ${key} STEP manifold: ${mf.error}`);
    assert(step.includes(',-25.620000)') && step.includes(',25.620000)'),
      `Template ${key} STEP must extrude symmetrically -H/2..+H/2 around Front Plane (z=0)`);

    const dxfCl = E.exportCenterlineDXF(path, dsPoly);
    assert(dxfCl.includes('LINE') && dxfCl.includes('ARC') && !dxfCl.includes('NaN'));
    const dxfSolidOnly = E.exportSolidOutlineDXF(path, lw, null, { union, includeCenterline: false, includeDesignSpace: false });
    assert(dxfSolidOnly.includes('SOLID_OUTLINE') && dxfSolidOnly.includes('POLYLINE') && !dxfSolidOnly.includes('NaN'),
      `Template ${key} solid-only DXF includes SOLID_OUTLINE polylines`);
    assert(!dxfSolidOnly.includes('CENTERLINE') && !dxfSolidOnly.includes('DESIGN_SPACE') && !dxfSolidOnly.includes('\nLINE\n') && !dxfSolidOnly.includes('\nARC\n'),
      `Template ${key} solid-only DXF must exclude centerline and design space`);
    const svg = E.exportSVG(path, lw, dsPoly, { union });
    assert(svg.includes('fill-rule="evenodd"') && !svg.includes('NaN'));
  }
});

// 5. Corners CAN bend past 180° (up to ~220° max) and block 270° flip-overs!
test('Corners support >180° bends (185°–220°) while blocking 270°+ flip-overs', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const lw = 10.0, rMin = 15.0;
  // Bulbous lobe at top center (0, 118) wrapping ~195°..215° (past 180° U-turn, under 220° cap!)
  const nodes = [
    { cx: -180, cy: 115, turn: -1 },
    { cx:  -26, cy:  58, turn:  1 }, // neck pinch (CCW)
    { cx:    0, cy: 115, turn: -1, radius: 19 }, // TOP BULB: wraps ~200° CW!
    { cx:   26, cy:  58, turn:  1 }, // neck pinch (CCW)
    { cx:  180, cy: 115, turn: -1 },
    { cx:  180, cy:  25, turn: -1 },
    { cx: -180, cy:  25, turn: -1 },
  ];
  const path = G.computeFilletedPath(nodes, rMin, { clampForRender: false });
  assert.strictEqual(path.valid, true, 'Loop with ~200° corner must be valid');
  assert.strictEqual(G.hasCenterlineSelfIntersection(path), false, 'Loop must not self-intersect');
  const topBulb = path.corners[2];
  assert(topBulb.sweepDeg > 185 && topBulb.sweepDeg <= 220,
    `Expected top bulb sweep in (185°, 220°], got ${topBulb.sweepDeg.toFixed(1)}°`);
  const box = G.checkPathInsideDesignSpace(path, dsPoly, lw, 0.05);
  assert.strictEqual(box.inside, true, 'Loop with >180° bend fits inside design space');
  const union = BU.computeSolidUnion(path, lw, { maxArcDeg: 8.0 });
  const step = E.exportSTEP(path, lw, 50, { name: 'over180_bend', union });
  assert.strictEqual(E.verifyStepManifold(step).ok, true, '>180° bend STEP must be manifold');

  // Verify extreme ~270° flip-over IS rejected by the default 220° cap, and custom maxWrapDeg overrides cleanly!
  const extremeNodes = nodes.map((nd, i) => i === 2 ? { ...nd, turn: 1 } : nd);
  const extremePath = G.computeFilletedPath(extremeNodes, rMin, { clampForRender: false });
  assert.strictEqual(extremePath.valid, false, 'Flipped ~270° corner must be rejected by default 220° max wrap cap');
  const tightCapPath = G.computeFilletedPath(nodes, rMin, { clampForRender: false, maxWrapDeg: 180 });
  assert.strictEqual(tightCapPath.valid, false, 'Custom maxWrapDeg=180° must reject ~200° bulb');
});

// 6. On-Curve Snapped Corners STICK Permanently & Locked Nodes Never Move!
test('Snapped corner stays 100% glued to box wall when neighbor moves, and locked nodes cannot move', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0, rMin = 15.0;
  const topEdge = dsEdges.find(e => Math.abs(e.outward.y - 1) < 0.01);

  const nodes = [
    { cx: -160, cy:  35, turn: -1 },
    { cx:    0, cy: 120, turn: -1 }, // will snap flush to y=150!
    { cx:  160, cy:  35, turn: -1 },
  ];
  // Snap corner 1 flush to top wall y = 150
  const snap = K.solveCircleFlushToWall({ x: 0, y: 120 }, rMin, topEdge, lw, true);
  assert(snap, 'Found exact 1-step flush snap');
  nodes[1].cx = snap.center.x;
  nodes[1].cy = snap.center.y;
  nodes[1].locked = true; // Lock corner 1!

  // Verify outer bead top = 150.000 mm
  approx(nodes[1].cy + rMin + lw / 2, 150.0, 1e-6, 'Outer bead top flush at 150.000 mm');

  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: false,
    looseMode: false, deadStopRadius: true, deadStopBox: true,
    snapBox: false, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // A. Attempting to drag LOCKED corner 1 must be blocked!
  const tryMoveLocked = K.solveVertexDrag(nodes, 1, { x: 40, y: 80 }, ctx, null);
  assert.strictEqual(tryMoveLocked.stopReason, 'locked');
  assert.strictEqual(tryMoveLocked.nodes[1].cy, nodes[1].cy);

  // B. Drag UNLOCKED neighbor corner 2 freely -> corner 1 does NOT move AND does NOT flip turn!
  const moveNeighbor = K.solveVertexDrag(nodes, 2, { x: 80, y: 140 }, { ...ctx, looseMode: true }, null);
  approx(moveNeighbor.nodes[1].cx, nodes[1].cx, 1e-9, 'Snapped corner X stayed 100% glued');
  approx(moveNeighbor.nodes[1].cy, nodes[1].cy, 1e-9, 'Snapped corner Y stayed 100% glued');
  assert.strictEqual(moveNeighbor.nodes[1].turn, nodes[1].turn, 'Locked corner MUST NEVER flip its bend direction!');
  assert.strictEqual(moveNeighbor.nodes[1].locked, true, 'Locked corner MUST stay locked!');
  approx(moveNeighbor.nodes[1].cy + rMin + lw / 2, 150.0, 1e-6, 'Outer bead STILL 100% flush at 150.0 mm');
});

// 7. Hard Dead-Stop on Box Edge & Min Radius
test('Hard dead-stop blocks dragging outside design space and past min radius separation', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0, rMin = 15.0;
  const nodes = [
    { cx: -150, cy: 100, turn: -1 },
    { cx:  150, cy: 100, turn: -1 },
    { cx:  150, cy:  45, turn:  1 }, // opposite turn -> internal bitangent requires D >= 2*rMin = 30!
    { cx:  220, cy:  45, turn: -1 },
    { cx:  220, cy:  20, turn: -1 },
    { cx: -150, cy:  20, turn: -1 },
  ];
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: false,
    looseMode: false, deadStopRadius: true, deadStopBox: true,
    snapBox: false, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // A. Drag corner 1 straight UP outside box -> stops at cy = 150 - 15 - 5 = 130.0
  const dragBox = K.solveVertexDrag(nodes, 1, { x: 150, y: 240 }, ctx, null);
  assert.strictEqual(dragBox.hitStop, true);
  assert.strictEqual(dragBox.stopReason, 'design_space');
  approx(dragBox.nodes[1].cy, 150 - rMin - lw / 2, 0.05, 'Stopped flush at top box edge');

  // B. Drag corner 1 straight DOWN toward opposite-turn corner 2 (cy=45) -> stops at D = 2*rMin = 30 (cy = 75.0)!
  const dragRad = K.solveVertexDrag(nodes, 1, { x: 150, y: 50 }, ctx, null);
  assert.strictEqual(dragRad.hitStop, true);
  assert.strictEqual(dragRad.stopReason, 'min_radius');
  assert.strictEqual(dragRad.path.valid, true);
  approx(dragRad.nodes[1].cy, 45 + 2 * rMin, 0.1, 'Stopped right at 2*r_min S-bend limit');
});

// 8. Stepover Snap (SO = factor * Lw)
test('Stepover snap positions rounded corner circle at exact SO = factor * Lw from chord', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0, rMin = 10.0;
  // Top chord runs at y = 140 (circles at cy = 130, R = 10, turn = -1)
  const nodes = [
    { cx: -200, cy: 130, turn: -1 },
    { cx:  200, cy: 130, turn: -1 },
    { cx:  200, cy:  30, turn: -1 },
    { cx:   90, cy:  30, turn: -1 },
    { cx:    0, cy: 118, turn:  1 }, // internal peak approaching top chord at y=140
    { cx:  -90, cy:  30, turn: -1 },
    { cx: -200, cy:  30, turn: -1 },
  ];
  for (const factor of [0.85, 0.90]) {
    const ctx = {
      lw, rMin, stepoverFactor: factor, symmetry: true,
      looseMode: false, deadStopRadius: true, deadStopBox: true,
      snapBox: false, snapStepover: true, snapAlign: false, snapGrid: false,
      snapThresholdMm: 14,
      designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
    };
    const mm = K.analyzeSymmetry(nodes).mirrorMap;
    const snap = K.computeCircleSnap(nodes, 4, { x: 0, y: 120 }, ctx, mm);
    assert(snap.snapInfo && snap.snapInfo.type === 'stepover-arc-seg', `Expected stepover snap for ${factor}`);
    const gap = 140.0 - (snap.center.y + rMin);
    approx(gap, factor * lw, 0.05, `Stepover gap for ${factor}`);
  }
});

// 9. Multi-Cavity Truss DCEL Boolean Union (NEVER fills hollow cavities!)
test('DCEL boolean union NEVER fills hollow truss cavities even with multiple touching pinch walls', () => {
  const lw = 9.78, rMin = 9.78, so = 0.85 * lw;
  const poly = [
    { x: -335, y: 145 },
    { x:  335, y: 145 },
    { x:  335, y:   6 },
    { x:  255, y:   6 },
    { x:  212, y: -44 },
    { x:  175, y: 145 - so },
    { x:  135, y: 145 - so },
    { x:  105, y: -44 },
    { x:    0, y: 145 - so + 10.5 },
    { x: -105, y: -44 },
    { x: -135, y: 145 - so },
    { x: -175, y: 145 - so },
    { x: -212, y: -44 },
    { x: -255, y:   6 },
    { x: -335, y:   6 },
  ];
  const cNodes = G.polygonToCircleNodes(poly, rMin);
  const path = G.computeFilletedPath(cNodes, rMin, { clampForRender: true });
  const union = BU.computeSolidUnion(path, lw, { maxArcDeg: 8.0 });
  const totalHoles = union.bodies.reduce((s, b) => s + b.holes.length, 0);
  assert(totalHoles >= 3, `Expected >= 3 hollow truss cavities preserved as holes, got ${totalHoles}`);
  assert(union.totalAreaMm2 < path.totalLength * lw, 'Merged area must be strictly less than L*Lw (no filled cavities!)');
  const step = E.exportSTEP(path, lw, 50, { name: 'multi_cavity_truss', union });
  assert.strictEqual(E.verifyStepManifold(step).ok, true, 'Multi-cavity truss STEP manifold');
});

// 10. 2-Line OK vs 3-Line Hotspot Detection
test('Adjacency detector permits 2 touching lines (0.85*Lw) and flags 3 touching lines as hotspot', () => {
  const lw = 10.0, rMin = 10.0, so = 0.85 * lw;
  const two = G.polygonToCircleNodes([
    { x: -200, y: 120 }, { x: 200, y: 120 }, { x: 200, y: 30 }, { x: 120, y: 30 },
    { x: 120, y: 120 - so }, { x: -120, y: 120 - so }, { x: -120, y: 30 }, { x: -200, y: 30 },
  ], rMin);
  const p2 = G.computeFilletedPath(two, rMin, { clampForRender: false });
  const a2 = K.analyzeBeadAdjacency(p2, lw, rMin, 0.85);
  assert.strictEqual(a2.hasHotspotViolation, false);
  assert.strictEqual(a2.maxAdjacentCount, 2);

  const three = G.polygonToCircleNodes([
    { x: -220, y: 120 }, { x: 220, y: 120 }, { x: 220, y: 10 }, { x: 160, y: 10 },
    { x: 160, y: 120 - so }, { x: -160, y: 120 - so }, { x: -160, y: 40 }, { x: -100, y: 40 },
    { x: -100, y: 120 - 2 * so }, { x: 100, y: 120 - 2 * so }, { x: 100, y: 10 }, { x: -220, y: 10 },
  ], rMin);
  const p3 = G.computeFilletedPath(three, rMin, { clampForRender: false });
  const a3 = K.analyzeBeadAdjacency(p3, lw, rMin, 0.85);
  assert.strictEqual(a3.hasHotspotViolation, true);
  assert(a3.maxAdjacentCount >= 3);
});

// 11. Freehand Sketch to Closest Fit + Fit-to-Rules Auto-Adding Helper Nodes Around Reflex Corner!
test('Freehand sketch & Fit-to-Rules auto-adds helper nodes around reflex corners and respects locked corners', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 9.78, rMin = 9.78;
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: true,
    deadStopRadius: true, deadStopBox: true,
    snapBox: true, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // A. Messy self-crossing freehand scribble protruding outside box -> untangles cleanly with NO >220° bends!
  const rawFreehand = [
    { x: 0, y: 168 }, { x: -120, y: 156 }, { x: -355, y: 144 },
    { x: -350, y: -8 }, { x: -240, y: 50 }, { x: -280, y: -30 }, // intentional crossing scribble!
    { x: -200, y: -62 }, { x: -80, y: -42 }, { x: 0, y: 80 },
  ];
  const fh = K.fitFreehandToClosestDesign(rawFreehand, ctx);
  assert(fh && fh.nodes && fh.nodes.length >= 4);
  const fp = G.computeFilletedPath(fh.nodes, rMin, { clampForRender: false });
  const fb = G.checkPathInsideDesignSpace(fp, dsPoly, lw, 0.08);
  assert.strictEqual(fp.valid, true, 'Freehand fitted loop satisfies r_min & <=220° wrap cap');
  assert.strictEqual(G.hasCenterlineSelfIntersection(fp), false, 'Freehand scribble untangled with zero self-crossings');
  assert.strictEqual(fb.inside, true, `Freehand fitted loop inside design space (minClearance=${fb.minClearance.toFixed(2)})`);
  assert.strictEqual(E.verifyStepManifold(E.exportSTEP(fp, lw, 50, { name: 'freehand' })).ok, true);

  // B. Fit-to-Rules on a shape whose straight bottom edge clips the trapezoid reflex corners (+/-267.5, 0)
  //    AND lock the top-left / top-right corners -> must auto-add helper nodes AND keep locked corners untouched!
  const clipped = [
    { cx: -320, cy: 130, turn: -1, locked: true },
    { cx:  320, cy: 130, turn: -1, locked: true },
    { cx:  320, cy:  18, turn: -1 },
    { cx:  200, cy: -32, turn: -1 }, // straight line from (320,18) to (200,-32) clips reflex corner (267.5,0)!
    { cx: -200, cy: -32, turn: -1 },
    { cx: -320, cy:  18, turn: -1 },
  ];
  const fit = K.fitDesignToRequirements(clipped, ctx);
  assert(fit.nodesAdded >= 2, `Expected >= 2 auto-added helper nodes around reflex corners, got ${fit.nodesAdded}`);
  assert.strictEqual(fit.valid, true, 'Auto-repaired loop must be valid & inside design space');
  assert.strictEqual(fit.nodes[0].cx, -320, 'Locked corner 0 stayed untouched');
  assert.strictEqual(fit.nodes[1].cx,  320, 'Locked corner 1 stayed untouched');
});

// 12. Weight Optimizers & 5-Nozzle Comparator
test('Weight optimizers (Layers & Line Width) and 5-nozzle comparator', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const spec = C.getNozzleSpec(6);
  const bead = C.computeBeadFromNozzle(6, spec.ratio, 0.8, 'rounded');
  const cNodes = G.polygonToCircleNodes(C.TEMPLATES.warrenTruss.build(C.DEFAULT_DESIGN_SPACE, bead.lw, bead.lw, 0.85), bead.lw);
  const state = {
    nozzleDiameter: 6, crossSectionType: 'rounded', lw: bead.lw, lh: bead.lh,
    rMin: bead.lw, rMinMultiplier: 1.0, layerTimeSec: spec.layerTime,
    stepoverFactor: 0.85, densityKgM3: 1128, maxMassKg: 2.0, numLayers: 21,
  };
  const path = G.computeFilletedPath(cNodes, state.rMin, { clampForRender: false });
  const optLayers = O.optimizeLayersForWeight(path, state, 2.0);
  assert(optLayers.massKg <= 2.0 && optLayers.massKg > 1.85);
  assert(optLayers.zHeightMm >= 50);

  // Verify SolidWorks .sldmat material library XML export
  const sldmat = E.exportSLDMAT(state);
  assert(sldmat.includes('<mstns:materials') && sldmat.includes('5492000000.0') && sldmat.includes('4953000000.0') && sldmat.includes('1128.00'),
    'SLDMAT XML contains Transmare r-PP 30GF tensile, flexural, and density properties');
  assert(!sldmat.includes('NaN'), 'SLDMAT contains no NaN');

  const cmp = O.compareNozzles(cNodes, dsPoly, state);
  assert.strictEqual(cmp.length, 5);
  assert(cmp.some(r => r.overallOk));
});

// 13. Smooth 0° -> Negative Bend Crossing, Dual Lock Modes & 3 Handle Modes
test('Smooth 0° -> negative bend crossing (no 334° pretzel), dual locks (center & full), and 3 drag handle modes', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0, rMin = 15.0;
  const baseCtx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: false,
    looseMode: false, deadStopRadius: false, deadStopBox: false,
    snapBox: false, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // A. Drag middle top node straight DOWN through flat 0° into negative bend in 'curve' mode
  //    Must flip turn smoothly WITHOUT creating a 334° crossed loop-the-loop!
  let nodes = [
    { cx: -180, cy: 100, turn: -1 },
    { cx:    0, cy: 112, turn: -1 }, // curvePt starts at (0, 127) -> slight convex bend
    { cx:  180, cy: 100, turn: -1 },
    { cx:  180, cy:  25, turn: -1 },
    { cx: -180, cy:  25, turn: -1 },
  ];
  const ys = [125, 120, 116, 114, 110, 100, 85];
  let flipped = false;
  for (const ty of ys) {
    const res = K.solveVertexDrag(nodes, 1, { x: 0, y: ty }, { ...baseCtx, handleMode: 'curve' }, null);
    assert.strictEqual(res.path.valid, true, `Path valid at y=${ty}`);
    const cor = res.path.corners[1];
    assert(cor.sweepDeg < 90, `Sweep must stay small across 0° (never 334° pretzel!), got ${cor.sweepDeg.toFixed(1)}° at y=${ty}`);
    approx(cor.curvePt.y, ty, 0.35, `On-curve handle tracks mouse y=${ty}`);
    if (res.didFlip) flipped = true;
    nodes = res.nodes;
  }
  assert.strictEqual(flipped, true, 'Corner cleanly flipped turn when crossing 0°');
  assert.strictEqual(nodes[1].turn, 1, 'Corner turn flipped from -1 (CW) to +1 (CCW negative bend)');
  assert.strictEqual(G.hasCenterlineSelfIntersection(G.computeFilletedPath(nodes, rMin, { clampForRender: false })), false, 'Zero self-intersection after negative bend');

  // B. Drag same corner BACK UP across 0° in 'virtual' mode and 'center' mode
  const resBackV = K.solveVertexDrag(nodes, 1, { x: 0, y: 132 }, { ...baseCtx, handleMode: 'virtual' }, null);
  assert.strictEqual(resBackV.path.valid, true, 'Virtual handle drag back across 0° is valid');
  assert.strictEqual(resBackV.nodes[1].turn, -1, 'Virtual handle drag flipped back to +bend (-1)');
  approx(resBackV.path.corners[1].virtualPt.y, 132, 0.6, 'Virtual corner handle tracks target');

  const resCenter = K.solveVertexDrag(resBackV.nodes, 1, { x: 0, y: 80 }, { ...baseCtx, handleMode: 'center' }, null);
  assert.strictEqual(resCenter.path.valid, true, 'Arc center handle drag across 0° is valid');
  assert.strictEqual(resCenter.nodes[1].turn, 1, 'Arc center drag flipped cleanly to negative bend');
  approx(resCenter.nodes[1].cy, 80, 0.2, 'Arc center handle stays directly at mouse (0, 80)');

  // C. Dual Lock Modes: 'center' vs 'full'
  const lockBase = [
    { cx: -180, cy: 100, turn: -1 },
    { cx:    0, cy: 115, turn: -1 },
    { cx:  180, cy: 100, turn: -1 },
    { cx:  180, cy:  25, turn: -1 },
    { cx: -180, cy:  25, turn: -1 },
  ];
  const initPath = G.computeFilletedPath(lockBase, rMin, { clampForRender: false });
  const anchor1 = { ...initPath.corners[1].curvePt };

  // C1. 'center' lock: arc center stays exact even when neighbor 2 moves dramatically down!
  const centerLocked = K.cloneNodes(lockBase);
  centerLocked[1].lockMode = 'center';
  centerLocked[1].locked = true;
  const moveNbrCenter = K.solveVertexDrag(centerLocked, 2, { x: 180, y: 55 }, { ...baseCtx, handleMode: 'center' }, null);
  approx(moveNbrCenter.nodes[1].cx, lockBase[1].cx, 1e-9, 'Center-locked cx stays fixed');
  approx(moveNbrCenter.nodes[1].cy, lockBase[1].cy, 1e-9, 'Center-locked cy stays fixed');
  assert.strictEqual(moveNbrCenter.nodes[1].turn, -1, 'Center-locked turn never flips');

  // C2. 'full' lock: on-curve corner point curvePt stays pinned to lockedAnchor (<0.05mm) when neighbor 2 moves!
  const fullLocked = K.cloneNodes(lockBase);
  fullLocked[1].lockMode = 'full';
  fullLocked[1].locked = true;
  fullLocked[1].lockedAnchor = { ...anchor1 };
  const moveNbrFull = K.solveVertexDrag(fullLocked, 2, { x: 180, y: 55 }, { ...baseCtx, handleMode: 'center' }, null);
  const fullPath = G.computeFilletedPath(moveNbrFull.nodes, rMin, { clampForRender: false });
  approx(fullPath.corners[1].curvePt.x, anchor1.x, 0.05, 'Full-locked corner X stays pinned at lockedAnchor');
  approx(fullPath.corners[1].curvePt.y, anchor1.y, 0.05, 'Full-locked corner Y stays pinned at lockedAnchor');
  assert.strictEqual(moveNbrFull.nodes[1].turn, -1, 'Full-locked turn never flips');

  // C3. Attempting to drag a 'full'-locked node directly is blocked
  const tryDragFull = K.solveVertexDrag(fullLocked, 1, { x: 20, y: 90 }, { ...baseCtx, handleMode: 'curve' }, null);
  assert.strictEqual(tryDragFull.stopReason, 'locked');

  // D. Hard 220° max_bend cap enforced EVEN when Constrain Drag (deadStopRadius/deadStopBox) is OFF!
  const bulbNodes = [
    { cx: -180, cy: 115, turn: -1 },
    { cx:  -26, cy:  58, turn:  1 },
    { cx:    0, cy: 115, turn: -1, radius: 19 }, // already ~200° CW U-turn bulb
    { cx:   26, cy:  58, turn:  1 },
    { cx:  180, cy: 115, turn: -1 },
    { cx:  180, cy:  25, turn: -1 },
    { cx: -180, cy:  25, turn: -1 },
  ];
  // Push neck node 1 inward to (15, 58) (well clear of r1+r2=34mm) to force bulb > 220° while Constrain Drag is OFF
  const pushBulb = K.solveVertexDrag(bulbNodes, 1, { x: 15, y: 58 }, { ...baseCtx, handleMode: 'center' }, null);
  assert.strictEqual(pushBulb.hitStop, true, 'Hard 220° wrap cap must stop drag even with Constrain Drag OFF');
  assert.strictEqual(pushBulb.stopReason, 'max_bend', 'Stop reason must be max_bend');
  assert(pushBulb.path.corners[2].sweepDeg <= 220.5,
    `Hard 220° wrap cap must prevent >220° inversion even with Constrain Drag OFF, got ${pushBulb.path.corners[2].sweepDeg.toFixed(1)}°`);
});

// 14. Pure-JS ZIP Archive Packager Integrity (Headers, CRC-32, Binary PNG + UTF-8 CAD Files)
test('ZIP bundle packager produces valid PKZIP archive with UTF-8 CAD files and binary PNG', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const spec = C.getNozzleSpec(6);
  const bead = C.computeBeadFromNozzle(6, spec.ratio, 0.8, 'rounded');
  const cNodes = G.polygonToCircleNodes(C.TEMPLATES.warrenTruss.build(C.DEFAULT_DESIGN_SPACE, bead.lw, bead.lw, 0.85), bead.lw);
  const path = G.computeFilletedPath(cNodes, bead.lw, { clampForRender: false });
  const union = BU.computeSolidUnion(path, bead.lw, { maxArcDeg: 8.0 });
  const state = {
    nozzleDiameter: 6, crossSectionType: 'rounded', lw: bead.lw, lh: bead.lh,
    rMin: bead.lw, rMinMultiplier: 1.0, layerTimeSec: spec.layerTime,
    stepoverFactor: 0.85, densityKgM3: 1128, maxMassKg: 2.0, numLayers: 21,
  };
  const pngStub = E.dataUrlToUint8Array('data:image/png;base64,iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==');
  const entries = [
    { name: 'bridge.step', data: E.exportSTEP(path, bead.lw, 50, { name: 'zip_test', union }) },
    { name: 'bridge_centerline.dxf', data: E.exportCenterlineDXF(path, dsPoly) },
    { name: 'bridge_solid_outline.dxf', data: E.exportSolidOutlineDXF(path, bead.lw, dsPoly, { union }) },
    { name: 'bridge_solid_outline_only.dxf', data: E.exportSolidOutlineDXF(path, bead.lw, null, { union, includeCenterline: false, includeDesignSpace: false }) },
    { name: 'bridge.svg', data: E.exportSVG(path, bead.lw, dsPoly, { union }) },
    { name: 'Transmare_rPP_30GF.sldmat', data: E.exportSLDMAT(state) },
    { name: 'bridge_preview.png', data: pngStub },
  ];
  const zipBytes = E.buildZipBytes(entries);
  const dv = new DataView(zipBytes.buffer, zipBytes.byteOffset, zipBytes.byteLength);
  // Local file header signature at byte 0: PK\x03\x04
  assert.strictEqual(dv.getUint32(0, true), 0x04034b50, 'ZIP starts with local file header signature');
  // End of Central Directory signature at byte len - 22: PK\x05\x06
  const eocdOff = zipBytes.length - 22;
  assert.strictEqual(dv.getUint32(eocdOff, true), 0x06054b50, 'ZIP ends with valid EOCD signature');
  assert.strictEqual(dv.getUint16(eocdOff + 8, true), entries.length, 'EOCD entry count matches');
  assert.strictEqual(dv.getUint16(eocdOff + 10, true), entries.length, 'EOCD total entry count matches');
  // Central directory starts with PK\x01\x02
  const cdOff = dv.getUint32(eocdOff + 16, true);
  assert.strictEqual(dv.getUint32(cdOff, true), 0x02014b50, 'Central directory signature valid');
});

// 15. Built-in 2D Plane-Stress Q4 FEM Solver (Half & Full Model) & Stiffness Optimizer
test('Built-in 2D Plane-Stress FEM (half vs full model parity) & locked-corner stiffness optimizer', () => {
  const ds = C.DEFAULT_DESIGN_SPACE;
  const spec = C.getNozzleSpec(6);
  const bead = C.computeBeadFromNozzle(6, spec.ratio, 0.8, 'rounded');
  const lw = Number(bead.lw.toFixed(2)), lh = Number(bead.lh.toFixed(2));
  const outR = 1.5 * lw;
  // Clean symmetric tied-arch triangle resting squarely on the 585 mm support rollers (±292.5 mm, y=0)
  const cNodes = [
    { cx:  -24, cy: 150 - outR - 0.1, turn: 1 },
    { cx: -308, cy: outR + 0.1,       turn: 1 },
    { cx:  308, cy: outR + 0.1,       turn: 1 },
    { cx:   24, cy: 150 - outR - 0.1, turn: 1 },
  ];
  const path = G.computeFilletedPath(cNodes, lw, { clampForRender: false });
  const optL = O.optimizeLayersForWeight(path, { lw, lh, crossSectionType: 'rounded', densityKgM3: 1128, maxMassKg: 2.0 }, 2.0);

  // A. Half-model vs Full-model FEM parity on symmetric tied-arch bridge
  const femHalf = FEM.solveBridgeFEM(path, {
    lw, thicknessMm: optL.zHeightMm, E: 4953, nu: 0.35, totalForceN: 15000,
    designSpace: ds, h: 3.0, useHalfSymmetry: true, includeField: true,
  });
  const femFull = FEM.solveBridgeFEM(path, {
    lw, thicknessMm: optL.zHeightMm, E: 4953, nu: 0.35, totalForceN: 15000,
    designSpace: ds, h: 3.0, useHalfSymmetry: false, includeField: true,
  });
  assert.strictEqual(femHalf.ok, true, 'Half-model FEM must succeed');
  assert.strictEqual(femFull.ok, true, 'Full-model FEM must succeed');
  assert(femHalf.topCenterDisp > 1.0 && femHalf.topCenterDisp < 20.0,
    `Reasonable tied-arch deflection expected (1..20 mm), got ${femHalf.topCenterDisp.toFixed(2)} mm`);
  const relDiff = Math.abs(femHalf.topCenterDisp - femFull.topCenterDisp) / femFull.topCenterDisp;
  assert(relDiff < 0.08, `Half vs Full FEM must match closely (got half=${femHalf.topCenterDisp.toFixed(3)}, full=${femFull.topCenterDisp.toFixed(3)})`);
  assert(femHalf.elemCx && femHalf.elemCx.length === femHalf.nSolvedElems * 2, 'Half-model mirrors field arrays for full-bridge heatmap');
  assert(femHalf.maxVmBody > 10 && femHalf.safetyFactor > 0, 'Computes positive von Mises stress and safety factor');

  // A2. Shear stress recovery: anti-symmetry of tau_xy, Tresca vs von Mises bounds, static V = F/2 equilibrium, & probe
  assert(femHalf.elemTxy && femHalf.elemTauMax, 'FEM returns elemTxy and elemTauMax fields');
  assert(femHalf.maxTxyBody > 1 && femHalf.maxTauMaxBody >= femHalf.maxTxyBody - 1e-6,
    'Max Tresca shear >= peak |tau_xy|');
  assert(femHalf.shearSafetyFactor > 0 && femHalf.shearLimitMPa > 30, 'Computes shear safety factor vs shear limit');
  for (let e = 0; e < femHalf.nSolvedElems; e++) {
    const em = femHalf.nSolvedElems + e;
    approx(femHalf.elemTxy[em], -femHalf.elemTxy[e], 1e-5, 'Mirrored tau_xy is strictly anti-symmetric');
    approx(femHalf.elemTauMax[em], femHalf.elemTauMax[e], 1e-5, 'Mirrored tau_max is strictly symmetric');
    const vm = femHalf.elemVm[e];
    const tm = femHalf.elemTauMax[e];
    if (vm > 0.5) {
      // Exact continuum mechanics identity: sqrt(3)/2 <= 2*tau_max/sigma_vm <= 1 => 0.433*vm <= tau_max <= 0.578*vm (plane stress)
      assert(tm >= 0.49 * vm - 0.1 && tm <= 0.58 * vm + 0.1,
        `Tresca vs von Mises identity violated at elem ${e}: vm=${vm.toFixed(2)}, tauMax=${tm.toFixed(2)}`);
    }
    assert(Math.abs(femHalf.elemTxy[e]) <= tm + 1e-4, `|tau_xy| <= tau_max at elem ${e}`);
  }
  // Static equilibrium check (Cauchy convention): on x > 0 face, upward reaction at right support gives +tau_xy -> integral = +F/2 = +7500 N!
  const targetCutX = 150.0;
  let nearestColX = null, bestDx = Infinity;
  for (let e = 0; e < femHalf.nSolvedElems; e++) {
    const dx = Math.abs(femHalf.elemCx[e] - targetCutX);
    if (dx < bestDx) { bestDx = dx; nearestColX = femHalf.elemCx[e]; }
  }
  let shearForceRightN = 0, shearForceLeftN = 0;
  for (let e = 0; e < femHalf.elemCx.length; e++) {
    if (Math.abs(femHalf.elemCx[e] - nearestColX) < 1e-3) {
      shearForceRightN += femHalf.elemTxy[e] * femHalf.h * femHalf.thicknessMm;
    } else if (Math.abs(femHalf.elemCx[e] + nearestColX) < 1e-3) {
      shearForceLeftN += femHalf.elemTxy[e] * femHalf.h * femHalf.thicknessMm;
    }
  }
  approx(shearForceRightN,  7500, 7500 * 0.02, `Right slice Cauchy shear equilibrium at x=+${nearestColX.toFixed(1)} mm (+F/2)`);
  approx(shearForceLeftN,  -7500, 7500 * 0.02, `Left slice Cauchy shear equilibrium at x=-${nearestColX.toFixed(1)} mm (-F/2)`);

  // Diverging shear colormap & point probe checks
  const sNeg = FEM.shearDivergingColorRGB(0), sZero = FEM.shearDivergingColorRGB(0.5), sPos = FEM.shearDivergingColorRGB(1);
  assert(sNeg[2] > sNeg[0] && sPos[0] > sPos[2] && Math.abs(sZero[0] - sZero[2]) < 40, 'Diverging shear colormap blue -> slate -> red');
  const probeIn = FEM.sampleFemAtPoint(femHalf, femHalf.elemCx[0], femHalf.elemCy[0], 0);
  assert(probeIn && Number.isFinite(probeIn.txy) && Number.isFinite(probeIn.tauMax), 'sampleFemAtPoint returns local stress tensor');
  assert.strictEqual(FEM.sampleFemAtPoint(femHalf, 9999, 9999, 0), null, 'sampleFemAtPoint returns null outside bridge');

  // B. Colormap LUT sanity
  const rgb0 = FEM.stressColorRGB(0), rgb1 = FEM.stressColorRGB(1);
  assert(rgb0[2] > rgb0[0] && rgb1[0] > rgb1[2], 'Stress colormap transitions blue -> red');

  // C. Stiffness optimizer respects locked corners and improves/preserves valid bridge
  const lockedNodes = K.cloneNodes(cNodes);
  lockedNodes[0].lockMode = 'center';
  lockedNodes[0].locked = true;
  lockedNodes[3].lockMode = 'center';
  lockedNodes[3].locked = true;
  const origCx0 = lockedNodes[0].cx, origCy0 = lockedNodes[0].cy;
  const st = {
    designSpace: ds, nozzleDiameter: 6, crossSectionType: 'rounded',
    lw, lh, layerTimeSec: spec.layerTime, rMin: lw, rMinMultiplier: 1.0,
    stepoverFactor: 0.85, symmetry: true, densityKgM3: 1128, maxMassKg: 2.0,
    numLayers: optL.numLayers, exportThicknessMm: Number(optL.zHeightMm.toFixed(2)),
    nodes: lockedNodes,
  };
  const optSession = FEM.createStiffnessOptimizer(st, { E: 4953, totalForceN: 15000, autoLayers: true });
  const prog = optSession.stepBatch(8);
  assert(prog.totalEvals > 0 && prog.progress > 0, 'Optimizer executes candidate batches cleanly');
  const fin = optSession.finalize(3.0);
  assert.strictEqual(fin.fem.ok, true, 'Finalized bridge passes FEM');
  assert(fin.fem.topCenterDisp <= femHalf.topCenterDisp + 0.1, 'Optimizer never worsens deflection');
  approx(fin.nodes[0].cx, origCx0, 1e-9, 'Locked corner X stayed fixed during optimization');
  approx(fin.nodes[0].cy, origCy0, 1e-9, 'Locked corner Y stayed fixed during optimization');

  // D. Fixed 585 mm support span enforcement: a narrower bridge missing the ±292.5 mm rollers MUST fail FEM
  const tooNarrow = [
    { cx:  -24, cy: 150 - outR - 0.1, turn: 1 },
    { cx: -270, cy: outR + 0.1,       turn: 1 },
    { cx:  270, cy: outR + 0.1,       turn: 1 },
    { cx:   24, cy: 150 - outR - 0.1, turn: 1 },
  ];
  const femMiss = FEM.solveBridgeFEM(G.computeFilletedPath(tooNarrow, lw, { clampForRender: false }), {
    lw, thicknessMm: 60, E: 4953, nu: 0.35, totalForceN: 15000,
    designSpace: ds, h: 3.0, useHalfSymmetry: true, includeField: false,
  });
  assert.strictEqual(femMiss.ok, false, 'Bridge that pulls inward off the fixed 585 mm rollers must be rejected');

  // E. Tight-bend FEM meshing (D < 2*rMin): clampForRender:true MUST still mesh solidly through the tight bend!
  const tightNodes = [
    { cx:  -24, cy: 150 - outR - 0.1, turn: 1 },
    { cx: -308, cy: outR + 0.1,       turn: 1 },
    { cx: -292, cy: outR + 0.1,       turn: 1 },
    { cx: -280, cy: outR - 11.0,      turn: -1 }, // tight opposite-turn bend (D = 16.3 < 2*rMin = 19.6!)
    { cx: -200, cy: -50 + outR + 0.5, turn: 1 },
    { cx:  200, cy: -50 + outR + 0.5, turn: 1 },
    { cx:  280, cy: outR - 11.0,      turn: -1 },
    { cx:  292, cy: outR + 0.1,       turn: 1 },
    { cx:  308, cy: outR + 0.1,       turn: 1 },
    { cx:   24, cy: 150 - outR - 0.1, turn: 1 },
  ];
  const tightPath = G.computeFilletedPath(tightNodes, lw, { clampForRender: true });
  const femTight = FEM.solveBridgeFEM(tightPath, {
    lw, thicknessMm: 60, E: 4953, nu: 0.35, totalForceN: 15000,
    designSpace: ds, h: 1.5, useHalfSymmetry: true, includeField: true,
  });
  assert.strictEqual(femTight.ok, true, 'Tight-bend bridge must mesh cleanly with clampForRender:true');
  // Confirm elements exist directly inside the tight-bend zone around x=280, y=5..16
  let tightElems = 0;
  for (let i = 0; i < femTight.elemCx.length; i++) {
    if (femTight.elemCx[i] > 272 && femTight.elemCx[i] < 288 && femTight.elemCy[i] > 2 && femTight.elemCy[i] < 20) {
      tightElems++;
    }
  }
  assert(tightElems >= 10, `Expected solid FEM elements inside tight bend, got ${tightElems}`);
});

// 16. Dynamic templates/ Folder Catalog & (default) Convention
test('templates/ folder manifest matches JSON files and resolves (default) template cleanly', () => {
  const rootDir = path.resolve(__dirname, '..');
  const tplDir = path.join(rootDir, 'templates');
  const manifest = JSON.parse(fs.readFileSync(path.join(tplDir, 'manifest.json'), 'utf8'));
  const diskFiles = fs.readdirSync(tplDir).filter(f => f.endsWith('.json') && f !== 'manifest.json');
  assert(diskFiles.length >= 1, 'templates/ folder contains starter JSON files');
  assert.strictEqual(manifest.templates.length, diskFiles.length, 'manifest.json matches exact JSON files in templates/');
  const defaults = manifest.templates.filter(t => t.isDefault);
  assert.strictEqual(defaults.length, 1, 'Exactly one default template marked in manifest');
  assert(/\(default\)/i.test(defaults[0].file), 'Default template matches filename containing (default)');
  assert(fs.existsSync(path.join(tplDir, 'manifest.js')), 'file:// fallback templates/manifest.js exists');
});

// 17. DOM ID Integrity, GitHub Pages Relative Assets & Right Sidebar Scroll CSS
test('DOM IDs, GitHub Pages relative assets, and right sidebar scroll CSS', () => {
  const rootDir = path.resolve(__dirname, '..');
  const html = fs.readFileSync(path.join(rootDir, 'index.html'), 'utf8');
  const css = fs.readFileSync(path.join(rootDir, 'css', 'styles.css'), 'utf8');
  const scripts = [
    fs.readFileSync(path.join(rootDir, 'js', 'app.js'), 'utf8'),
    fs.readFileSync(path.join(rootDir, 'js', 'canvas.js'), 'utf8'),
  ].join('\n');

  const ids = new Set();
  for (const m of scripts.matchAll(/(?:getElementById|on)\(\s*'([a-z0-9\-]+)'/g)) {
    if (!['click', 'change', 'input', 'keydown', 'keyup', 'resize'].includes(m[1])) ids.add(m[1]);
  }
  const missing = [...ids].filter(id => !html.includes(`id="${id}"`));
  assert.strictEqual(missing.length, 0, `Missing DOM IDs: ${missing.join(', ')}`);

  for (const m of html.matchAll(/(?:href|src)="([^"]+)"/g)) {
    const rel = m[1].split('?')[0];
    if (rel.startsWith('http') || rel.startsWith('#')) continue;
    assert(!rel.startsWith('/'), `Asset ${rel} must be relative for GitHub Pages`);
    assert(fs.existsSync(path.join(rootDir, rel)), `Missing asset ${rel}`);
  }

  assert(/\.sidebar\s*\{[^}]*overflow-y:\s*auto/.test(css));
  assert(/\.sidebar\s*\{[^}]*min-height:\s*0/.test(css));
  assert(/\.panel\s*\{[^}]*flex-shrink:\s*0/.test(css));
});

// 18. Bambu Lab A1 FullControl G-code & .gcode.3mf Exporter Verification
test('Bambu Lab A1 FullControl G-code: scaling, extrusion math, exterior prime tail, zero retracts & .gcode.3mf', () => {
  const rootDir = path.resolve(__dirname, '..');

  // A. Pure-JS MD5 verification (RFC 1321 + actual reference Disc_PLA_6m44s.gcode if present)
  assert.strictEqual(A1.md5HexUpper(Buffer.from('')), 'D41D8CD98F00B204E9800998ECF8427E');
  assert.strictEqual(A1.md5HexUpper(Buffer.from('abc')), '900150983CD24FB0D6963F7D28E17F72');
  const discGcodePath = path.join(rootDir, 'gcode', 'Disc_PLA_6m44s.gcode');
  if (fs.existsSync(discGcodePath)) {
    const discBytes = fs.readFileSync(discGcodePath);
    assert.strictEqual(A1.md5HexUpper(discBytes), '7B237F18A46A916396F69F66E8623CA2',
      'Pure-JS MD5 must exactly match BambuStudio plate_1.gcode.md5');
  }

  // B. Stadium cross-section area matches Disc_PLA_6m44s.gcode (Lw=0.5, Lh=0.2, flow=0.98 -> E/ds=0.03725)
  const refArea = A1.computeStadiumArea(0.5, 0.2);
  const filArea = Math.PI * (1.75 / 2) ** 2;
  approx((refArea / filArea) * 0.98, 0.03725, 0.0001, 'BambuStudio stadium E/ds match');

  // B2. New default A1 settings check
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.targetLineWidthMm, 2.2);
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.layerHeightMm, 0.40);
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.printSpeedMmS, 3.0);
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.flowRatio, 1.10);
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.approachLengthMm, 0.0);
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.fanPct, 100);
  assert.strictEqual(A1.DEFAULT_A1_SETTINGS.nozzleTempC, 260);

  // C. Test on the current default template from templates/manifest.json in both Spiral and Planar modes
  const tplManifest = JSON.parse(fs.readFileSync(path.join(rootDir, 'templates', 'manifest.json'), 'utf8'));
  const defEntry = tplManifest.templates.find(e => e.isDefault) || tplManifest.templates[0];
  const defTpl = JSON.parse(fs.readFileSync(path.join(rootDir, 'templates', defEntry.file), 'utf8'));
  const st = defTpl.state;
  const pathObj = G.computeFilletedPath(st.nodes, st.rMin, { clampForRender: true });

  // Verify default export (approach=0, Lw=2.2, Lh=0.4, speed=3, flow=1.1, fan=100, temp=260)
  const defRes = A1.generateA1Gcode(pathObj, st);
  assert.strictEqual(defRes.plan.approachPts.length, 0, 'Default approachLengthMm=0 emits no approach tail');
  assert(defRes.gcode.includes('M109 S260') && defRes.gcode.includes('M106 S255'), 'Default uses 260C nozzle and 100% fan');
  approx(defRes.plan.telemetry.lwPrintMm, 2.2, 0.01, 'Default Lw is 2.2 mm');

  for (const zMode of ['spiral', 'planar']) {
    const rec = A1.computeRecommendedScale(pathObj, st, 2.2);
    approx(rec.lineWidthMm, 2.2, 0.01, '9mm nozzle bridge scales cleanly to 2.2 mm Lw on A1');

    const { gcode, plan } = A1.generateA1Gcode(pathObj, st, {
      targetLineWidthMm: rec.lineWidthMm,
      layerHeightMm: 0.40,
      printSpeedMmS: 3.0,
      flowRatio: 1.10,
      zMode,
      approachLengthMm: 40.0,
    });
    const t = plan.telemetry;
    const L = plan.loopLengthMm;

    // Verify gradual pre-start Z layer change clears P0 cleanly with zero dragging & exact boundary continuity!
    const zL1Start = A1.evalLayerZ(0, 0, t.numLayers, L, 0.40, zMode);
    const zL1End = A1.evalLayerZ(0, L, t.numLayers, L, 0.40, zMode);
    const zL2Start = A1.evalLayerZ(1, 0, t.numLayers, L, 0.40, zMode);
    approx(zL1Start, 0.40, 1e-6, `Layer 1 starts flat at Lh (${zMode})`);
    assert(zL1End >= 0.60, `Layer 1 pre-ramps up before P0 to clear start bead (got Z=${zL1End.toFixed(3)}, ${zMode})`);
    approx(zL1End, zL2Start, 1e-6, `Layer 1 -> Layer 2 Z continuity at P0 (${zMode})`);
    for (let li = 1; li < t.numLayers; li++) {
      const prevEnd = A1.evalLayerZ(li - 1, L, t.numLayers, L, 0.40, zMode);
      const currStart = A1.evalLayerZ(li, 0, t.numLayers, L, 0.40, zMode);
      approx(prevEnd, currStart, 1e-6, `Exact Z continuity L${li} -> L${li + 1} (${zMode})`);
      for (let k = 0; k <= 40; k++) {
        const sSample = (k / 40) * L;
        const zCurr = A1.evalLayerZ(li, sSample, t.numLayers, L, 0.40, zMode);
        const zPrev = A1.evalLayerZ(li - 1, sSample, t.numLayers, L, 0.40, zMode);
        const gap = zCurr - zPrev;
        assert(gap >= 0.16, `Nozzle never drags through previous layer (L${li + 1}, s=${sSample.toFixed(1)}, gap=${gap.toFixed(3)}, ${zMode})`);
        if (li >= 2 && li < t.numLayers - 1) {
          approx(gap, 0.40, 1e-5, `Exact constant 1.0*Lh spacing on intermediate layer L${li + 1} (${zMode})`);
        }
      }
    }

    assert(!gcode.includes('NaN') && !gcode.includes('Infinity') && !gcode.includes('undefined'),
      `A1 G-code (${zMode}) must contain zero NaN/Infinity/undefined`);
    assert.strictEqual(t.fitsBed, true, `A1 G-code (${zMode}) fits inside 256x256 bed`);
    assert(t.volumetricFlowMm3S > 1.5 && t.volumetricFlowMm3S < 12,
      `Expected gentle volumetric flow 1.5..12 mm^3/s, got ${t.volumetricFlowMm3S.toFixed(2)}`);
    approx(t.actualZMm, t.bridgeFullZMm * t.scale, 0.41, `Scaled Z matches true scale within 1 layer (${zMode})`);

    // Exterior approach path strictly below bridgeMinY (y < P0.y) except at final connection P0
    const p0 = plan.loopPts[0];
    assert(plan.approachPts.length >= 3, 'Approach priming path has multiple smooth points');
    const appEnd = plan.approachPts[plan.approachPts.length - 1];
    approx(appEnd.x, p0.x, 1e-6, 'Approach ends smoothly at loop start P0.x');
    approx(appEnd.y, p0.y, 1e-6, 'Approach ends smoothly at loop start P0.y');
    for (let i = 0; i < plan.approachPts.length - 1; i++) {
      assert(plan.approachPts[i].y < p0.y - 1e-3,
        `Approach point ${i} must stay strictly outside/below bridge (y=${plan.approachPts[i].y.toFixed(2)} < ${p0.y.toFixed(2)})`);
    }

    // Parse EVERY G1 line between continuous extrusion start (; FEATURE: Skirt) and (; Bridge extrusion complete)
    // Verify: ZERO negative E retractions, ZERO travel jumps, strictly monotonic Z, all XY inside 256x256!
    const lines = gcode.split('\n');
    const startIdx = lines.findIndex(l => l.trim() === '; FEATURE: Skirt');
    const endIdx = lines.findIndex(l => l.startsWith('; Bridge extrusion complete'));
    assert(startIdx > 100 && endIdx > startIdx, 'Valid continuous extrusion section markers');

    let extrudeMoves = 0;
    let prevZ = 0.40;
    let sumE = 0;
    for (let li = startIdx; li < endIdx; li++) {
      const line = lines[li].trim();
      assert(!line.includes('timelapse_record_flag') && !line.includes('g39_3rd_layer_detect_flag'),
        'No timelapse or head-wrap off-part detours inside continuous bridge print');
      if (line.startsWith('G1 ') || line.startsWith('G0 ')) {
        const xm = /X(-?[\d.]+)/.exec(line);
        const ym = /Y(-?[\d.]+)/.exec(line);
        const zm = /Z(-?[\d.]+)/.exec(line);
        const em = /E(-?[\d.]+)/.exec(line);
        if (em) {
          const ev = parseFloat(em[1]);
          assert(ev > 0, `ZERO retractions allowed during bridge print (found E${ev} at line ${li})`);
          sumE += ev;
          extrudeMoves++;
        } else {
          // Only feedrate-only G1 F... lines may omit E during continuous print!
          assert(!xm && !ym && !zm, `No non-extruding XY/Z travel moves allowed during bridge print (line ${li}: ${line})`);
        }
        if (xm) {
          const xv = parseFloat(xm[1]);
          assert(xv >= 4 && xv <= 252, `X=${xv} inside A1 bed`);
        }
        if (ym) {
          const yv = parseFloat(ym[1]);
          assert(yv >= 4 && yv <= 252, `Y=${yv} inside A1 bed`);
        }
        if (zm) {
          const zv = parseFloat(zm[1]);
          assert(zv >= prevZ - 1e-4, `Z must progress monotonically (${zv} >= ${prevZ})`);
          prevZ = zv;
        }
      }
    }
    assert(extrudeMoves > 500, `Expected >500 continuous extrusion moves, got ${extrudeMoves}`);
    approx(prevZ, t.actualZMm, 0.01, `Final Z reached exact scaled height (${zMode})`);
    approx(sumE, t.totalFilamentMm, 0.5, `Summed relative E matches header filament length (${zMode})`);

    // Adaptive G29 bed leveling matches first-layer bbox
    const g29Line = lines.find(l => l.trim().startsWith('G29 A1 '));
    assert(g29Line && g29Line.includes(`X${plan.firstLayerBbox.minX.toFixed(3)}`),
      'G29 A1 adaptive bed leveling uses actual scaled bridge bounding box');
  }

  // D. Auto-scale gracefully fits ALL 5 TPAC nozzles (including 2 mm nozzle where Lw=2.85 clamps to bed!)
  for (const d of [2, 4, 6, 9, 12]) {
    const spec = C.getNozzleSpec(d);
    const bead = C.computeBeadFromNozzle(d, spec.ratio, 0.8, 'rounded');
    const cNodes = G.polygonToCircleNodes(C.TEMPLATES.warrenTruss.build(C.DEFAULT_DESIGN_SPACE, bead.lw, bead.lw, 0.85), bead.lw);
    const p = G.computeFilletedPath(cNodes, bead.lw, { clampForRender: true });
    const mockState = { lw: bead.lw, lh: bead.lh, numLayers: Math.ceil(50 / bead.lh) };
    const rec = A1.computeRecommendedScale(p, mockState, 2.0);
    const { plan } = A1.generateA1Gcode(p, mockState, { targetLineWidthMm: rec.lineWidthMm });
    assert.strictEqual(plan.telemetry.fitsBed, true, `Auto-scaled ${d}mm nozzle bridge fits cleanly on A1 bed`);
  }

  // E. .gcode.3mf archive integrity check
  const pkg = A1.generateA1Gcode3MF(pathObj, st, { name: 'v10_A1_test' });
  assert(pkg.bytes instanceof Uint8Array && pkg.bytes.length > 5000);
  assert.strictEqual(pkg.bytes[0], 0x50);
  assert.strictEqual(pkg.bytes[1], 0x4b);
  const pkgStr = Buffer.from(pkg.bytes).toString('latin1');
  for (const reqEntry of [
    '[Content_Types].xml', '_rels/.rels', '3D/3dmodel.model',
    'Metadata/plate_1.gcode', 'Metadata/plate_1.gcode.md5',
    'Metadata/plate_1.json', 'Metadata/slice_info.config', 'Metadata/model_settings.config',
  ]) {
    assert(pkgStr.includes(reqEntry), `.gcode.3mf missing ${reqEntry}`);
  }
  assert(pkgStr.includes('printer_model_id" value="N2S"'), '.gcode.3mf identifies Bambu Lab A1 (N2S)');
  assert(pkgStr.includes(pkg.md5), '.gcode.3mf embeds exact plate_1.gcode MD5 checksum');
});

console.log(`\nSummary: ${passed} passed, ${failed} failed.\n`);
process.exit(failed > 0 ? 1 : 0);
