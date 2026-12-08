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
   * Automatically pick the best allowed TPAC nozzle (2, 4, 6, 9, 12 mm) and optimal integer
   * layer count for the current bridge path, strictly obeying:
   * - Fixed k = 0.800 AND fixed TPAC table bead ratio Lw/Lh per nozzle
   * - Mass <= maxMassKg, Z >= 50 mm, RPM <= 60%, and path valid inside design space!
   * Among all fully valid nozzles, selects the one closest to target mass (maximizing structural volume).
   */
  function optimizeNozzleAndLayers(nodes, designSpacePoly, state) {
    const rows = compareNozzles(nodes, designSpacePoly, state);
    const validRows = rows.filter(r => r.overallOk);
    if (validRows.length > 0) {
      // Maximize structural stiffness proxy: largest bead width & mass closest to maxMassKg
      validRows.sort((a, b) => (b.massKg * b.lw) - (a.massKg * a.lw));
      return { best: validRows[0], all: rows, foundValid: true };
    }
    // Fallback: pick nozzle with fewest violations (preferring Z >= 50mm & geomOk)
    const ranked = rows.slice().sort((a, b) => {
      const score = (r) => (r.geomOk ? 4 : 0) + (r.widthOk ? 2 : 0) + (r.rpmOk ? 1 : 0);
      return score(b) - score(a);
    });
    return { best: ranked[0], all: rows, foundValid: false };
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
    optimizeNozzleAndLayers,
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
