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
   * Optimize Line Width (Lw) so that the bridge hits targetMassKg (default state.maxMassKg * 0.99).
   *
   * Two modes:
   * - mode = 'keep_ratio': scales Lw and Lh together at the current bead ratio (Lw/Lh), adjusting
   *   numLayers to keep Z height >= targetZ (default max(50, current Z)).
   * - mode = 'keep_lh': keeps current Lh & Z fixed and solves exact Lw directly!
   *
   * Uses 1D binary search on Lw so it accounts for exact path length changes (since r_min scales with Lw!)
   * AND exact CAD union area when targeting solid mass, or exact extruded mass!
   */
  function optimizeLineWidthForWeight(nodes, designSpacePoly, state, opts) {
    const options = opts || {};
    const targetMassKg = options.targetMassKg || state.maxMassKg * 0.99;
    const mode = options.mode || 'keep_lh'; // 'keep_lh' or 'keep_ratio'
    const massBasis = options.massBasis || 'extruded'; // 'extruded' or 'solid'
    const rhoKgMm3 = state.densityKgM3 * 1e-9;
    const beadRatio = state.lw / Math.max(0.1, state.lh);
    const currentZ = Math.max(C.ASSIGNMENT_LIMITS.minWidthMm, state.numLayers * state.lh);
    const rMinMult = state.rMinMultiplier || 1.0;

    const evalForLw = (lwTest) => {
      const lhTest = mode === 'keep_ratio' ? (lwTest / beadRatio) : state.lh;
      const nLayers = mode === 'keep_ratio'
        ? Math.max(1, Math.ceil(currentZ / Math.max(0.1, lhTest)))
        : state.numLayers;
      const zTest = nLayers * lhTest;
      const rMinTest = lwTest * rMinMult;
      const path = G.computeFilletedPath(nodes, rMinTest, { clampForRender: true });
      const aBead = C.computeBeadArea(lwTest, lhTest, state.crossSectionType);

      let massKg;
      if (massBasis === 'solid') {
        const union = BU.computeSolidUnion(path, lwTest, { maxArcDeg: 10 });
        massKg = union.totalAreaMm2 * zTest * rhoKgMm3;
      } else {
        massKg = path.totalLength * aBead * nLayers * rhoKgMm3;
      }

      const boxCheck = G.checkPathInsideDesignSpace(path, designSpacePoly, lwTest, 0.05);
      return {
        lw: lwTest,
        lh: lhTest,
        numLayers: nLayers,
        zHeightMm: zTest,
        rMin: rMinTest,
        massKg,
        pathValid: path.valid,
        insideBox: boxCheck.inside,
        pathLengthMm: path.totalLength,
        aBead,
      };
    };

    // Binary search Lw in [1.5 mm, 45 mm]
    let lo = 1.5, hi = 45.0;
    let best = evalForLw(state.lw);
    for (let iter = 0; iter < 26; iter++) {
      const mid = (lo + hi) * 0.5;
      const res = evalForLw(mid);
      best = res;
      if (res.massKg < targetMassKg) {
        lo = mid;
      } else {
        hi = mid;
      }
    }

    // Find closest allowed TPAC nozzle for this A_bead (k = 0.8 => D_ideal = sqrt(4 * A_bead / (0.8 * pi)))
    const idealNozzleD = Math.sqrt((4 * best.aBead) / (0.8 * Math.PI));
    const allowedNozzles = C.NOZZLE_TABLE.filter(n => n.allowed);
    let closestNozzle = allowedNozzles[0];
    let minDiff = Infinity;
    for (const n of allowedNozzles) {
      const diff = Math.abs(n.diameter - idealNozzleD);
      if (diff < minDiff) { minDiff = diff; closestNozzle = n; }
    }
    const kClosest = best.aBead / (Math.PI * (closestNozzle.diameter / 2) ** 2);

    return {
      ...best,
      targetMassKg,
      idealNozzleDiameter: idealNozzleD,
      closestNozzleDiameter: closestNozzle.diameter,
      kAtClosestNozzle: kClosest,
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
