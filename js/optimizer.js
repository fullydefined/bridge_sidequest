/**
 * Engineering Telemetry & Weight Optimization Engine for LFAM Bridge Designer:
 * - Full TPAC assignment metrics (Extruded Mass, CAD Solid Mass, RPM %, Robot Speed, k-ratio)
 * - Line Width (Lw) Optimizer to hit Target Mass (e.g. 2.0 kg)
 * - Layer Count (Z thickness) Optimizer to hit Target Mass while keeping standard nozzle
 * - 5-Nozzle Comparison Matrix (2, 4, 6, 9, 12 mm) evaluated on the active bridge geometry
 */
(function (root) {
  'use strict';

  const C = (typeof module !== 'undefined' && module.exports)
    ? require('./constants.js')
    : root.BridgeCAD.Constants;

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  const K = (typeof module !== 'undefined' && module.exports)
    ? require('./constraints.js')
    : root.BridgeCAD.Constraints;

  const BU = (typeof module !== 'undefined' && module.exports)
    ? require('./booleanUnion.js')
    : root.BridgeCAD.BooleanUnion;

  /**
   * Compute all live mechanical, manufacturing, and assignment compliance metrics.
   */
  function computeMetrics(path, union, adjacency, boxCheck, state) {
    const pathLengthMm = path ? path.totalLength : 0;
    const solidAreaMm2 = union ? union.totalAreaMm2 : 0;
    const centroid = union ? union.centroid : { x: 0, y: 0 };

    const aNozzle = Math.PI * (state.nozzleDiameter / 2) * (state.nozzleDiameter / 2);
    const aBead = C.computeBeadArea(state.lw, state.lh, state.crossSectionType);
    const kRatio = aNozzle > 0 ? aBead / aNozzle : 0;

    const numLayers = Math.max(1, Math.round(state.numLayers || (state.exportThicknessMm / Math.max(0.1, state.lh))));
    const actualZHeightMm = numLayers * state.lh;

    // Density in kg/mm^3 = densityKgM3 * 1e-9
    const rhoKgMm3 = state.densityKgM3 * 1e-9;

    // 1. Extruded print mass = PathLength * A_bead * numLayers * rho
    const extrudedVolMm3 = pathLengthMm * aBead * numLayers;
    const extrudedMassKg = extrudedVolMm3 * rhoKgMm3;

    // 2. CAD Solid mass = Merged 2D Union Area * Export Thickness Z * rho
    const solidVolMm3 = solidAreaMm2 * actualZHeightMm;
    const solidMassKg = solidVolMm3 * rhoKgMm3;

    // 3. Machine settings (TPAC hand-in)
    const layerTimeSec = Math.max(1, state.layerTimeSec || C.getNozzleSpec(state.nozzleDiameter).layerTime);
    const robotSpeedMmS = pathLengthMm / layerTimeSec;
    const depositionMm3S = aBead * robotSpeedMmS;
    const extruderRpmPct = C.depositionToRpmPct(depositionMm3S);

    const minActualRadiusMm = path ? path.minActualRadius : 0;
    const stepoverMm = state.stepoverFactor * state.lw;
    const overlapMm = (1 - state.stepoverFactor) * state.lw;

    // Compliance checks
    const checks = {
      closedLoop: !!(path && path.primitives && path.primitives.length >= 3),
      insideDesignSpace: !!(boxCheck && boxCheck.inside),
      minRadiusOk: !!(path && path.valid && minActualRadiusMm >= state.rMin - 0.05),
      adjacencyOk: !(adjacency && (adjacency.hasHotspotViolation || adjacency.hasExcessiveOverlap)),
      widthOk: actualZHeightMm >= C.ASSIGNMENT_LIMITS.minWidthMm - 0.05,
      massOk: extrudedMassKg <= state.maxMassKg + 1e-4,
      rpmOk: extruderRpmPct <= C.ASSIGNMENT_LIMITS.maxExtruderRpmPct + 0.05,
    };

    return {
      pathLengthMm,
      solidAreaMm2,
      centroid,
      aNozzle,
      aBead,
      kRatio,
      numLayers,
      actualZHeightMm,
      extrudedVolMm3,
      extrudedMassKg,
      solidVolMm3,
      solidMassKg,
      layerTimeSec,
      robotSpeedMmS,
      depositionMm3S,
      extruderRpmPct,
      minActualRadiusMm,
      stepoverMm,
      overlapMm,
      checks,
      allPassed: Object.values(checks).every(Boolean),
    };
  }

  /**
   * Optimize Line Width (Lw) & coupled Layer Height (Lh) with k = A_bead / A_nozzle FIXED AT 0.800!
   *
   * Physics at fixed k = 0.8 for a given nozzle D:
   *   A_bead = 0.8 * A_nozzle (constant!)
   *   Z_target = max(50 mm, current Z)
   *   Increasing Lw -> decreases Lh -> increases N_layers = ceil(Z_target / Lh) -> increases Mass!
   *   Decreasing Lw -> increases Lh -> decreases N_layers -> decreases Mass!
   *
   * Searches Lw strictly within the physically printable fixed-k domain for nozzle D,
   * keeping k = 0.800 exact and Z >= 50 mm!
   */
  function optimizeLineWidthForWeight(nodes, designSpacePoly, state, opts) {
    const options = opts || {};
    const targetMassKg = options.targetMassKg || state.maxMassKg * 0.995;
    const massBasis = options.massBasis || 'extruded'; // 'extruded' or 'solid'
    const rhoKgMm3 = state.densityKgM3 * 1e-9;
    const rMinMult = state.rMinMultiplier || 1.0;
    const nozzleD = state.nozzleDiameter;
    const aBead = C.targetBeadAreaFixedK(nozzleD);
    const targetZ = Math.max(C.ASSIGNMENT_LIMITS.minWidthMm, options.targetZMm || state.exportThicknessMm || 50.0);

    // Physical Lw bounds for fixed k=0.8 (aspect ratio Lw/Lh from ~1.5:1 up to ~10:1)
    const minCircD = Math.sqrt((4 * aBead) / Math.PI);
    const loLw = Math.max(minCircD * 1.15, 1.5);
    const hiLw = Math.max(loLw + 1.0, nozzleD * 4.5);

    const evalForLw = (lwTest) => {
      const solved = C.solveLhFromLwFixedK(nozzleD, lwTest, state.crossSectionType);
      const lw = solved.lw;
      const lh = solved.lh;
      const numLayers = Math.max(1, Math.round(targetZ / Math.max(0.1, lh)));
      const zHeightMm = numLayers * lh;
      const rMin = lw * rMinMult;
      const path = G.computeFilletedPath(nodes, rMin, { clampForRender: true });

      let massKg;
      if (massBasis === 'solid') {
        const union = BU.computeSolidUnion(path, lw, { maxArcDeg: 10 });
        massKg = union.totalAreaMm2 * zHeightMm * rhoKgMm3;
      } else {
        massKg = path.totalLength * aBead * numLayers * rhoKgMm3;
      }

      const boxCheck = G.checkPathInsideDesignSpace(path, designSpacePoly, lw, 0.05);
      return {
        lw, lh, numLayers, zHeightMm, rMin, massKg,
        aspectRatio: lw / Math.max(0.05, lh),
        pathValid: path.valid,
        insideBox: boxCheck.inside,
        pathLengthMm: path.totalLength,
        aBead,
        kRatio: aBead / (Math.PI * (nozzleD / 2) * (nozzleD / 2)),
      };
    };

    // Binary search Lw in [loLw, hiLw] (mass increases monotonically with Lw because Lh drops -> more layers for targetZ!)
    let lo = loLw, hi = hiLw;
    let best = evalForLw(state.lw);
    let bestErr = Math.abs(best.massKg - targetMassKg);

    for (let iter = 0; iter < 26; iter++) {
      const mid = (lo + hi) * 0.5;
      const res = evalForLw(mid);
      const err = Math.abs(res.massKg - targetMassKg);
      if (err < bestErr) { best = res; bestErr = err; }
      if (res.massKg < targetMassKg) lo = mid;
      else hi = mid;
    }

    // Also check exact integer-layer candidates around best.numLayers so mass <= targetMassKg cleanly!
    const candidates = [best];
    for (let dn = -2; dn <= 2; dn++) {
      const nTry = Math.max(1, best.numLayers + dn);
      const lhTry = targetZ / nTry;
      const solved = C.solveLwFromLhFixedK(nozzleD, lhTry, state.crossSectionType);
      if (solved.lw >= loLw && solved.lw <= hiLw) {
        const res = evalForLw(solved.lw);
        candidates.push(res);
      }
    }
    // Prefer closest feasible candidate with mass <= maxMassKg and Z >= 50 mm
    const validUnder = candidates.filter(c => c.massKg <= state.maxMassKg + 1e-4 && c.zHeightMm >= C.ASSIGNMENT_LIMITS.minWidthMm - 0.1);
    if (validUnder.length > 0) {
      validUnder.sort((a, b) => Math.abs(a.massKg - targetMassKg) - Math.abs(b.massKg - targetMassKg));
      best = validUnder[0];
    }

    const hitBound = (Math.abs(best.lw - loLw) < 0.05 || Math.abs(best.lw - hiLw) < 0.05);
    return {
      ...best,
      targetMassKg,
      nozzleDiameter: nozzleD,
      hitBound,
      fitsConstraints: best.pathValid && best.insideBox,
    };
  }

  /**
   * Optimize integer number of layers (Z height) for the current nozzle & path
   * to get as close as possible to <= targetMassKg (maximizing stiffness E*I ~ Z!).
   */
  function optimizeLayersForWeight(path, state, targetMassKg) {
    const target = targetMassKg || state.maxMassKg;
    const rhoKgMm3 = state.densityKgM3 * 1e-9;
    const aBead = C.computeBeadArea(state.lw, state.lh, state.crossSectionType);
    const massPerLayerKg = path.totalLength * aBead * rhoKgMm3;
    if (massPerLayerKg <= 1e-9) {
      return { numLayers: state.numLayers, zHeightMm: state.numLayers * state.lh, massKg: 0, feasible: false };
    }
    const maxLayers = Math.max(1, Math.floor(target / massPerLayerKg));
    const zHeightMm = maxLayers * state.lh;
    const massKg = maxLayers * massPerLayerKg;
    return {
      numLayers: maxLayers,
      zHeightMm,
      massKg,
      meetsMinWidth: zHeightMm >= C.ASSIGNMENT_LIMITS.minWidthMm - 0.05,
      feasible: zHeightMm >= C.ASSIGNMENT_LIMITS.minWidthMm - 0.05 && massKg <= target + 1e-6,
    };
  }

  /**
   * Evaluate all 5 allowed TPAC nozzles (2, 4, 6, 9, 12 mm) on the current bridge path!
   */
  function compareNozzles(nodes, designSpacePoly, state) {
    const allowed = C.NOZZLE_TABLE.filter(n => n.allowed);
    const rhoKgMm3 = state.densityKgM3 * 1e-9;
    const rMinMult = state.rMinMultiplier || 1.0;

    return allowed.map(spec => {
      const bead = C.computeBeadFromNozzle(spec.diameter, spec.ratio, 0.8, state.crossSectionType);
      const rMin = bead.lw * rMinMult;
      const path = G.computeFilletedPath(nodes, rMin, { clampForRender: true });
      const boxCheck = G.checkPathInsideDesignSpace(path, designSpacePoly, bead.lw, 0.05);
      const massPerLayer = path.totalLength * bead.aBead * rhoKgMm3;
      const maxLayers = massPerLayer > 1e-9 ? Math.max(1, Math.floor(state.maxMassKg / massPerLayer)) : 1;
      const zHeightMm = maxLayers * bead.lh;
      const massKg = maxLayers * massPerLayer;
      const speedMmS = path.totalLength / spec.layerTime;
      const depMm3S = bead.aBead * speedMmS;
      const rpmPct = C.depositionToRpmPct(depMm3S);

      const widthOk = zHeightMm >= C.ASSIGNMENT_LIMITS.minWidthMm - 0.05;
      const rpmOk = rpmPct <= C.ASSIGNMENT_LIMITS.maxExtruderRpmPct + 0.05;
      const geomOk = path.valid && boxCheck.inside;
      const overallOk = widthOk && rpmOk && geomOk;

      return {
        diameter: spec.diameter,
        ratio: spec.ratio,
        layerTime: spec.layerTime,
        lw: bead.lw,
        lh: bead.lh,
        aBead: bead.aBead,
        rMin,
        pathLengthMm: path.totalLength,
        maxLayers,
        zHeightMm,
        massKg,
        speedMmS,
        rpmPct,
        geomOk,
        pathValid: path.valid,
        insideBox: boxCheck.inside,
        widthOk,
        rpmOk,
        overallOk,
      };
    });
  }

  const exportsObj = {
    computeMetrics,
    optimizeLineWidthForWeight,
    optimizeLayersForWeight,
    compareNozzles,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.Optimizer = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
