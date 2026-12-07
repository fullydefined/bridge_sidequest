/**
 * Automated Engineering Verification Suite for LFAM Bridge CAD.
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
const O = require('../js/optimizer.js');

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
    const predRpm = C.depositionToRpmPct(pt.deposition);
    approx(predRpm, pt.rpm, 1.2, `RPM at Q=${pt.deposition}`);
  }
});

// 3. Non-convex trapezoid design space polygon
test('Non-convex trapezoid design space containment', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  assert.strictEqual(dsPoly.length, 8, 'Trapezoid polygon should have 8 vertices');
  assert(G.polygonSignedArea(dsPoly) > 0, 'Design space polygon must be CCW');
  assert.strictEqual(G.pointInPolygon({ x: 0, y: 75 }, dsPoly), true);
  assert.strictEqual(G.pointInPolygon({ x: 0, y: -25 }, dsPoly), true, 'Inside trapezoid belly');
  assert.strictEqual(G.pointInPolygon({ x: -300, y: -10 }, dsPoly), false, 'Under left shelf outside belly');
  assert.strictEqual(G.pointInPolygon({ x: 300, y: -10 }, dsPoly), false, 'Under right shelf outside belly');
  assert.strictEqual(G.pointInPolygon({ x: 0, y: 151 }, dsPoly), false, 'Above top edge');
});

// 4. All 3 Starter Templates valid & inside design space & manifold STEP
test('All 3 starter templates pass radius, design space, hotspot, and STEP manifold checks', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const spec = C.getNozzleSpec(6);
  const bead = C.computeBeadFromNozzle(6, spec.ratio, 0.8, 'rounded');
  const lw = bead.lw;
  const rMin = lw;

  for (const [key, tpl] of Object.entries(C.TEMPLATES)) {
    const nodes = tpl.build(C.DEFAULT_DESIGN_SPACE, lw, rMin, 0.85);
    const path = G.computeFilletedPath(nodes, rMin, { clampForRender: false });
    assert.strictEqual(path.valid, true, `Template ${key} path must satisfy r_min`);
    assert.strictEqual(G.hasCenterlineSelfIntersection(path), false, `Template ${key} must not self-cross`);

    const box = G.checkPathInsideDesignSpace(path, dsPoly, lw, 0.05);
    assert.strictEqual(box.inside, true, `Template ${key} must fit inside design space (minClearance=${box.minClearance.toFixed(2)})`);

    const adj = K.analyzeBeadAdjacency(path, lw, rMin, 0.85);
    assert.strictEqual(adj.hasHotspotViolation, false, `Template ${key} must have 0 triple-line hotspots`);

    const union = BU.computeSolidUnion(path, lw, { maxArcDeg: 8.0 });
    assert(union.bodies.length >= 1, `Template ${key} union must have >= 1 solid body`);
    assert(union.totalAreaMm2 > 1000, `Template ${key} union area too small: ${union.totalAreaMm2}`);

    const step = E.exportSTEP(path, lw, 51.24, { name: key, union });
    const mf = E.verifyStepManifold(step);
    assert.strictEqual(mf.ok, true, `Template ${key} STEP non-manifold: ${mf.error}`);

    const dxfCl = E.exportCenterlineDXF(path, dsPoly);
    assert(dxfCl.includes('LINE') && dxfCl.includes('ARC') && dxfCl.includes('EOF'), `${key} Centerline DXF valid`);
    assert(!dxfCl.includes('NaN'), `${key} Centerline DXF no NaN`);

    const dxfSol = E.exportSolidOutlineDXF(path, lw, dsPoly, { union });
    assert(dxfSol.includes('POLYLINE') && !dxfSol.includes('NaN'), `${key} Solid DXF valid`);

    const svg = E.exportSVG(path, lw, dsPoly, { union });
    assert(svg.includes('<svg') && svg.includes('fill-rule="evenodd"') && !svg.includes('NaN'), `${key} SVG valid`);
  }
});

// 5. Rounded-Corner Outer-Bead-to-Box Snap (even when sharp vertex sits OUTSIDE box!)
test('Rounded corner outer bead snaps flush to top box edge (virtual sharp vertex extends outside box!)', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0;
  const rMin = 15.0; // Large fillet radius to really test the gap math!

  // Acute V-peak pointing straight up at top edge y = 150
  const nodes = [
    { x: -120, y: 20 },
    { x:  120, y: 20 },
    { x:    0, y: 146 }, // Peak near y = 150
  ];
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: true,
    deadStopRadius: true, deadStopBox: true,
    snapBox: true, snapStepover: false, snapAlign: false, snapGrid: false,
    snapThresholdMm: 30,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };
  const mirrorMap = K.analyzeSymmetry(nodes).mirrorMap;
  const topEdge = dsEdges.find(e => Math.abs(e.outward.y - 1) < 0.01);
  assert(topEdge, 'Found top edge of design space');

  const res = K.solveCornerFlushToWall(nodes, 2, { x: 0, y: 146 }, topEdge, ctx, mirrorMap);
  assert(res, 'solveCornerFlushToWall returned solution');
  assert(res.pos.y > 150, `Virtual sharp vertex MUST sit outside box (y > 150) for rounded bead to kiss y=150! Got y=${res.pos.y.toFixed(2)}`);

  const snappedNodes = K.applyVertexMove(nodes, 2, res.pos, true, mirrorMap);
  const path = G.computeFilletedPath(snappedNodes, rMin, { clampForRender: false });
  const c2 = path.corners[2];
  const outerBeadTopY = c2.center.y + c2.actualR + lw / 2;
  approx(outerBeadTopY, 150.0, 0.02, 'Outer rounded bead top Y flush to 150.0 mm');

  const boxCheck = G.checkPathInsideDesignSpace(path, dsPoly, lw, 0.03);
  assert.strictEqual(boxCheck.inside, true, `Snapped filleted bead must remain 100% inside design space (minClearance=${boxCheck.minClearance.toFixed(3)})`);
});

// 6. Hard Dead-Stop: Min Radius & Design Space Boundary
test('Hard dead-stop blocks dragging past min turning radius AND past design space edge', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0;
  const rMin = 15.0;
  const nodes = [
    { x: -150, y: 120 },
    { x:  150, y: 120 },
    { x:  150, y:  30 },
    { x: -150, y:  30 },
  ];
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: false,
    deadStopRadius: true, deadStopBox: true,
    snapBox: false, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // A. Drag node 1 straight UP far outside box (to y = 260)
  const dragBox = K.solveVertexDrag(nodes, 1, { x: 150, y: 260 }, ctx, null);
  assert.strictEqual(dragBox.hitStop, true, 'Must hit design space dead stop');
  assert.strictEqual(dragBox.stopReason, 'design_space');
  const chkBox = G.checkPathInsideDesignSpace(dragBox.path, dsPoly, lw, 0.04);
  assert.strictEqual(chkBox.inside, true, 'Dead-stopped drag stays strictly inside design space');
  const c1 = dragBox.path.corners[1];
  const outerTopY = c1.center.y + c1.actualR + lw / 2;
  approx(outerTopY, 150.0, 0.08, 'Rounded corner outer bead stopped flush at top wall 150.0 mm');

  // A2. Drag symmetrically (both top nodes stay horizontal -> 90 deg corner) -> stops at y = 145.0
  const symCtx = { ...ctx, symmetry: true };
  const symMap = K.analyzeSymmetry(nodes).mirrorMap;
  const dragSym = K.solveVertexDrag(nodes, 1, { x: 150, y: 260 }, symCtx, symMap);
  assert.strictEqual(dragSym.hitStop, true, 'Symmetric drag hits design space dead stop');
  approx(dragSym.nodes[1].y, 150 - lw / 2, 0.08, 'Symmetric horizontal chord stops at y = 145.0 mm');

  // B. Drag node 1 straight DOWN toward node 2 (y = 30) so edge length < t1 + t2
  const dragRad = K.solveVertexDrag(nodes, 1, { x: 150, y: 35 }, ctx, null);
  assert.strictEqual(dragRad.hitStop, true, 'Must hit min-radius dead stop');
  assert.strictEqual(dragRad.stopReason, 'min_radius');
  assert.strictEqual(dragRad.path.valid, true, 'Resulting path remains strictly valid at r_min');
  assert(dragRad.path.minActualRadius >= rMin - 0.01, `Min radius preserved >= ${rMin}`);
  const tSum = dragRad.path.corners[1].t + dragRad.path.corners[2].t;
  approx(dragRad.path.edgeLengths[1], tSum, 0.05, 'Edge length stopped right at exact tangent sum t1 + t2');

  // B2. Symmetric drag straight DOWN keeps top chord horizontal (90 deg -> t1 = t2 = 15 => y = 60.0)
  const dragRadSym = K.solveVertexDrag(nodes, 1, { x: 150, y: 35 }, symCtx, symMap);
  assert.strictEqual(dragRadSym.hitStop, true, 'Symmetric drag hits min-radius dead stop');
  approx(dragRadSym.nodes[1].y, 30 + 2 * rMin, 0.08, 'Symmetric 90-deg edge stops right at y = 60.0 mm');
});

// 7. Stepover Snapping as exact function of Line Width (SO = factor * Lw)
test('Stepover snap positions rounded corner arc at exact SO = factor * Lw from chord', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0;
  const rMin = 10.0;
  // Closed loop: top chord at y=140, right side down, bottom left, and an internal V-peak approaching y=140!
  const nodes = [
    { x: -200, y: 140 },
    { x:  200, y: 140 },
    { x:  200, y:  20 },
    { x:   80, y:  20 },
    { x:    0, y: 130 }, // Peak approaching top chord at y=140
    { x:  -80, y:  20 },
    { x: -200, y:  20 },
  ];

  for (const factor of [0.85, 0.90]) {
    const ctx = {
      lw, rMin, stepoverFactor: factor, symmetry: true,
      deadStopRadius: true, deadStopBox: true,
      snapBox: false, snapStepover: true, snapAlign: false, snapGrid: false,
      snapThresholdMm: 14,
      designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
    };
    const mirrorMap = K.analyzeSymmetry(nodes).mirrorMap;
    // Target near y = 135 so arc nose is close to y = 140 - SO
    const snapped = K.computeVertexSnap(nodes, 4, { x: 0, y: 135 }, ctx, mirrorMap);
    assert(snapped.snapInfo && snapped.snapInfo.type === 'stepover-arc-seg', `Expected stepover-arc-seg snap for factor=${factor}`);

    const moved = K.applyVertexMove(nodes, 4, snapped.pos, true, mirrorMap);
    const path = G.computeFilletedPath(moved, rMin, { clampForRender: false });
    const c4 = path.corners[4];
    const arcTopY = c4.center.y + c4.actualR;
    const actualGap = 140.0 - arcTopY;
    approx(actualGap, factor * lw, 0.05, `Stepover gap for factor=${factor}`);
  }
});

// 8. 3+ Adjacent Lines Hotspot Detector (2 lines OK, 3 lines FLAGGED!)
test('Adjacency detector permits 2 touching lines (0.85*Lw) and flags 3 touching lines as hotspot', () => {
  const lw = 10.0;
  const rMin = 10.0;
  const so = 0.85 * lw; // 8.5 mm

  // Case A: 2 parallel touching strands along y=100 and y=100-8.5=91.5
  // Outer rectangle with one return strip closely touching top chord
  const twoLines = [
    { x: -200, y: 120 },
    { x:  200, y: 120 },
    { x:  200, y:  30 },
    { x:  120, y:  30 },
    { x:  120, y: 120 - so },
    { x: -120, y: 120 - so },
    { x: -120, y:  30 },
    { x: -200, y:  30 },
  ];
  const path2 = G.computeFilletedPath(twoLines, rMin, { clampForRender: false });
  assert.strictEqual(path2.valid, true, '2-line test loop valid');
  const adj2 = K.analyzeBeadAdjacency(path2, lw, rMin, 0.85);
  assert.strictEqual(adj2.hasHotspotViolation, false, '2 touching lines must NOT trigger hotspot');
  assert.strictEqual(adj2.maxAdjacentCount, 2, 'Max adjacent count should be 2');

  // Verify boolean union cleanly merges the touching double-wall AND produces manifold STEP!
  const union2 = BU.computeSolidUnion(path2, lw, { maxArcDeg: 8.0 });
  assert.strictEqual(union2.hadBooleanMerge, true, '2 touching lines should trigger boolean union merge');
  assert(union2.totalAreaMm2 < path2.totalLength * lw, 'Merged area must be less than unmerged L*Lw due to 15% overlap');
  const step2 = E.exportSTEP(path2, lw, 50, { name: 'double_wall', union: union2 });
  assert.strictEqual(E.verifyStepManifold(step2).ok, true, 'Merged double-wall STEP must be 100% manifold');

  // Case B: 3 parallel touching strands stacked at y=120, y=120-so, y=120-2*so
  const threeLines = [
    { x: -220, y: 120 },
    { x:  220, y: 120 },
    { x:  220, y:  10 },
    { x:  160, y:  10 },
    { x:  160, y: 120 - so },
    { x: -160, y: 120 - so },
    { x: -160, y:  40 },
    { x: -100, y:  40 },
    { x: -100, y: 120 - 2 * so },
    { x:  100, y: 120 - 2 * so },
    { x:  100, y:  10 },
    { x: -220, y:  10 },
  ];
  const path3 = G.computeFilletedPath(threeLines, rMin, { clampForRender: false });
  assert.strictEqual(path3.valid, true, '3-line test loop valid');
  const adj3 = K.analyzeBeadAdjacency(path3, lw, rMin, 0.85);
  assert.strictEqual(adj3.hasHotspotViolation, true, '3 touching lines MUST trigger hotspot violation');
  assert(adj3.maxAdjacentCount >= 3, `Expected >= 3 adjacent strands, got ${adj3.maxAdjacentCount}`);
});

// 9. Weight Optimizers & 5-Nozzle Comparator
test('Weight optimizers (Layers & Line Width) and 5-nozzle comparator', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const spec = C.getNozzleSpec(6);
  const bead = C.computeBeadFromNozzle(6, spec.ratio, 0.8, 'rounded');
  const nodes = C.TEMPLATES.warrenTruss.build(C.DEFAULT_DESIGN_SPACE, bead.lw, bead.lw, 0.85);
  const state = {
    nozzleDiameter: 6,
    crossSectionType: 'rounded',
    lw: bead.lw,
    lh: bead.lh,
    rMin: bead.lw,
    rMinMultiplier: 1.0,
    layerTimeSec: spec.layerTime,
    stepoverFactor: 0.85,
    densityKgM3: 1128,
    maxMassKg: 2.0,
    numLayers: 21,
  };

  const path = G.computeFilletedPath(nodes, state.rMin, { clampForRender: false });
  const optLayers = O.optimizeLayersForWeight(path, state, 2.0);
  assert(optLayers.massKg <= 2.0 && optLayers.massKg > 1.85, `Optimized layers mass should be near 2.0 kg (got ${optLayers.massKg.toFixed(3)})`);
  assert(optLayers.zHeightMm >= 50, `Optimized Z height should exceed 50 mm (got ${optLayers.zHeightMm.toFixed(1)})`);

  const optLw = O.optimizeLineWidthForWeight(nodes, dsPoly, state, { targetMassKg: 2.0, mode: 'keep_lh', massBasis: 'extruded' });
  approx(optLw.massKg, 2.0, 0.02, 'Optimized Lw mass hits 2.0 kg');

  const cmp = O.compareNozzles(nodes, dsPoly, state);
  assert.strictEqual(cmp.length, 5, 'Should compare all 5 allowed nozzles (2, 4, 6, 9, 12 mm)');
  assert(cmp.some(r => r.overallOk), 'At least one nozzle should pass all assignment limits');
});

// 10. DOM ID integrity across index.html, app.js, canvas.js
test('All DOM IDs referenced in app.js & canvas.js exist in index.html', () => {
  const rootDir = path.resolve(__dirname, '..');
  const html = fs.readFileSync(path.join(rootDir, 'index.html'), 'utf8');
  const scripts = [
    fs.readFileSync(path.join(rootDir, 'js', 'app.js'), 'utf8'),
    fs.readFileSync(path.join(rootDir, 'js', 'canvas.js'), 'utf8'),
  ].join('\n');
  const ids = new Set();
  for (const m of scripts.matchAll(/(?:getElementById|on)\(\s*'([a-z0-9\-]+)'/g)) {
    if (!['click', 'change', 'input', 'keydown', 'keyup', 'resize'].includes(m[1])) {
      ids.add(m[1]);
    }
  }
  const missing = [...ids].filter(id => !html.includes(`id="${id}"`));
  assert.strictEqual(missing.length, 0, `Missing DOM IDs in index.html: ${missing.join(', ')}`);
  assert(ids.size >= 40, `Expected >= 40 verified DOM IDs, got ${ids.size}`);
});

// 11. GitHub Pages static asset integrity (all href/src relative paths resolve cleanly)
test('All HTML <link> and <script> relative assets exist for GitHub Pages', () => {
  const rootDir = path.resolve(__dirname, '..');
  const html = fs.readFileSync(path.join(rootDir, 'index.html'), 'utf8');
  const refs = [];
  for (const m of html.matchAll(/(?:href|src)="([^"]+)"/g)) {
    const ref = m[1];
    if (!ref.startsWith('http') && !ref.startsWith('#')) refs.push(ref);
  }
  assert(refs.length >= 9, `Expected >= 9 local assets, found ${refs.length}`);
  for (const rel of refs) {
    assert(!rel.startsWith('/'), `Asset "${rel}" must be relative (no leading slash) for GitHub Pages subpath hosting!`);
    const full = path.join(rootDir, rel);
    assert(fs.existsSync(full), `Missing asset: ${rel}`);
    assert(fs.statSync(full).size > 50, `Asset too small: ${rel}`);
  }
});

// 12. Multi-Cavity Truss Boolean Union (reproducing user's screenshot — NO cavity may fill solid!)
test('DCEL boolean union NEVER fills hollow truss cavities even with multiple touching pinch walls', () => {
  const lw = 9.78;
  const rMin = 9.78;
  const so = 0.85 * lw; // 8.31 mm
  // Multi-bay bridge loop with touching double-walls at top center AND left/right top chords
  // creating 3+ distinct pinched-off hollow cavities (just like the user's screenshot!)
  const nodes = [
    { x: -335, y: 145 },
    { x:  335, y: 145 },
    { x:  335, y:   6 },
    { x:  255, y:   6 },
    { x:  212, y: -44 },
    { x:  175, y: 145 - so },        // right-mid top wall touching top chord at exact SO!
    { x:  135, y: 145 - so },
    { x:  105, y: -44 },
    { x:    0, y: 145 - so + 10.5 }, // sharp center V-peak whose rounded arc kisses top chord at SO!
    { x: -105, y: -44 },
    { x: -135, y: 145 - so },
    { x: -175, y: 145 - so },        // left-mid top wall touching top chord at exact SO!
    { x: -212, y: -44 },
    { x: -255, y:   6 },
    { x: -335, y:   6 },
  ];
  const path = G.computeFilletedPath(nodes, rMin, { clampForRender: true });
  const union = BU.computeSolidUnion(path, lw, { maxArcDeg: 8.0 });

  assert(union.bodies.length >= 1, 'Must produce at least 1 solid body');
  const totalHoles = union.bodies.reduce((s, b) => s + b.holes.length, 0);
  assert(totalHoles >= 3, `Expected >= 3 hollow truss cavities preserved as holes, got ${totalHoles}`);
  const maxPossibleArea = path.totalLength * lw * 1.03;
  assert(union.totalAreaMm2 <= maxPossibleArea,
    `Solid area (${union.totalAreaMm2.toFixed(0)} mm^2) exceeded L*Lw (${maxPossibleArea.toFixed(0)} mm^2) — a hollow cavity was filled!`);

  const step = E.exportSTEP(path, lw, 50, { name: 'multi_cavity_truss', union });
  const mf = E.verifyStepManifold(step);
  assert.strictEqual(mf.ok, true, `Multi-cavity truss STEP must be 100% manifold (${mf.error})`);
});

// 13. On-Curve Sticky Corner Handles (moving a neighbor keeps stationary corner glued on curve!)
test('On-curve corner handles stay ON the centerline curve and stick when neighbor moves', () => {
  const lw = 10.0;
  const rMin = 12.0;
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const nodes = [
    { x: -180, y: 130 },
    { x:  180, y: 130 },
    { x:  180, y:  20 },
    { x:    0, y:  95 },
    { x: -180, y:  20 },
  ];
  const origPath = G.computeFilletedPath(nodes, rMin, { clampForRender: false });
  const origCurvePts = origPath.corners.map(c => c.curvePt);
  // Corner 3 is center peak; drag corner 2 left by 40 mm while keeping corner 3's curvePt sticky!
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: false,
    constraintMode: 'dead_stop', onCurveHandles: true, autoCurveEdges: false,
    deadStopRadius: true, deadStopBox: true,
    snapBox: false, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };
  const target2 = { x: origCurvePts[2].x - 40, y: origCurvePts[2].y + 15 };
  const res = K.solveVertexDrag(nodes, 2, target2, ctx, null);
  const newPath = res.path;
  // Corner 3 (neighbor of dragged corner 2) must stay STUCK to its original on-curve location!
  const drift3 = G.dist(newPath.corners[3].curvePt, origCurvePts[3]);
  assert(drift3 < 0.2, `Stationary neighbor corner 3 drifted ${drift3.toFixed(3)} mm instead of sticking on curve!`);
});

// 14. Auto-Curve Straight Lines (tend to be straight, curve only when required!)
test('Curved-edge arc fillets & Auto-Curve bends edge around reflex corner and stays straight when clear', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 10.0;
  const rMin = 10.0;
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: false,
    constraintMode: 'auto_curve', autoCurveEdges: true,
    deadStopRadius: true, deadStopBox: true, deadStopSelfCross: true,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // Straight edge between (310, 8) and (215, -42) clips the reflex shelf corner (267.5, 0)!
  const clippingNodes = [
    { x: -310, y: 135 },
    { x:  310, y: 135 },
    { x:  310, y:   8 },
    { x:  215, y: -42 },
    { x: -215, y: -42 },
    { x: -265, y:   8 },
    { x: -310, y:   8 },
  ];
  const chkBefore = K.evaluateHardConstraints(clippingNodes, ctx);
  assert.strictEqual(chkBefore.valid, false, 'Straight edge should clip reflex corner (267.5, 0)');

  const ac = K.tryAutoCurveEdges(clippingNodes, [2], ctx, null);
  assert.strictEqual(ac.valid, true, 'Auto-Curve must bow edge 2 smoothly to clear reflex corner!');
  assert.strictEqual(ac.curved, true, 'Auto-Curve must report curved=true');
  assert(Math.abs(ac.nodes[2].bend) > 0.05, 'Edge 2 should acquire non-zero arc bend');

  // Verify exact DXF & manifold STEP export with curved edge arcs!
  const curvedPath = G.computeFilletedPath(ac.nodes, rMin, { clampForRender: false });
  assert.strictEqual(curvedPath.valid, true, 'Curved-edge path must satisfy r_min');
  const dxf = E.exportCenterlineDXF(curvedPath, dsPoly);
  assert(dxf.includes('ARC') && !dxf.includes('NaN'), 'Curved edge exports cleanly as DXF ARC');
  const union = BU.computeSolidUnion(curvedPath, lw, { maxArcDeg: 8.0 });
  const step = E.exportSTEP(curvedPath, lw, 50, { name: 'curved_edge', union });
  assert.strictEqual(E.verifyStepManifold(step).ok, true, 'Curved-edge STEP must be 100% manifold');

  // Now move node 3 well inside where straight works -> Auto-Curve MUST relax back to straight (bend=0)!
  const clearNodes = K.cloneNodes(ac.nodes);
  clearNodes[2] = { x: 260, y: 10 };
  const acClear = K.tryAutoCurveEdges(clearNodes, [2], ctx, null);
  assert.strictEqual(acClear.valid, true);
  assert.strictEqual(acClear.curved, false, 'Should relax back to straight when straight is valid!');
  assert(!acClear.nodes[2].bend, 'Edge bend must reset to 0 (straight)');
});

// 15. Freehand Sketch to Closest Fit & Fit-to-Requirements (adding shorter bevel lines!)
test('Freehand sketch & Fit-to-Requirements repairs out-of-box sharp spikes with shorter bevel lines', () => {
  const dsPoly = G.buildDesignSpacePolygon(C.DEFAULT_DESIGN_SPACE);
  const dsEdges = G.buildDesignSpaceEdges(dsPoly);
  const lw = 9.78;
  const rMin = 9.78;
  const ctx = {
    lw, rMin, stepoverFactor: 0.85, symmetry: true,
    deadStopRadius: true, deadStopBox: true,
    snapBox: true, snapStepover: false, snapAlign: false, snapGrid: false,
    designSpacePoly: dsPoly, designSpaceEdges: dsEdges,
  };

  // Messy hand-drawn half-bridge stroke with points outside box and an acute 30° spike!
  const rawFreehand = [
    { x: 0, y: 168 },      // Outside top of box!
    { x: -80, y: 155 },
    { x: -200, y: 148 },
    { x: -355, y: 142 },   // Outside left of box!
    { x: -350, y: -5 },    // Below left shelf!
    { x: -260, y: 5 },
    { x: -210, y: -62 },   // Below bottom trapezoid!
    { x: -100, y: -42 },
    { x: -30, y: 115 },    // Sharp spike!
    { x: 0, y: -35 },
  ];
  const res = K.fitFreehandToClosestDesign(rawFreehand, ctx);
  assert(res && res.nodes && res.nodes.length >= 4, 'Freehand fit returned closed loop');
  const fittedPath = G.computeFilletedPath(res.nodes, rMin, { clampForRender: false });
  const fittedBox = G.checkPathInsideDesignSpace(fittedPath, dsPoly, lw, 0.08);
  assert.strictEqual(fittedPath.valid, true, 'Fitted freehand loop satisfies r_min');
  assert.strictEqual(fittedBox.inside, true, `Fitted freehand loop fits inside design space (minClearance=${fittedBox.minClearance.toFixed(2)})`);
  const union = BU.computeSolidUnion(fittedPath, lw, { maxArcDeg: 9.0 });
  const step = E.exportSTEP(fittedPath, lw, 50, { name: 'freehand_fit', union });
  assert.strictEqual(E.verifyStepManifold(step).ok, true, 'Fitted freehand STEP is manifold');
});

// 16. Sidebar scroll CSS regression check
test('Right sidebar CSS allows vertical scrolling (flex-shrink: 0 on .panel)', () => {
  const css = fs.readFileSync(path.resolve(__dirname, '..', 'css', 'styles.css'), 'utf8');
  assert(/\.sidebar\s*\{[^}]*overflow-y:\s*auto/.test(css), '.sidebar must have overflow-y: auto');
  assert(/\.sidebar\s*\{[^}]*min-height:\s*0/.test(css), '.sidebar must have min-height: 0');
  assert(/\.panel\s*\{[^}]*flex-shrink:\s*0/.test(css), '.panel must have flex-shrink: 0 so panels do not squish instead of scrolling');
});

console.log(`\nSummary: ${passed} passed, ${failed} failed.\n`);
process.exit(failed > 0 ? 1 : 0);
