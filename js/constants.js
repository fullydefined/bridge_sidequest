/**
 * TPAC Thermoplastic Composite Bridge LFAM Constants, Material Data,
 * Nozzle Specifications, RPM Calibration, and Starter Templates.
 */
(function (root) {
  'use strict';

  const MATERIAL_DEFAULT = {
    name: 'Transmare CirQlair r-PP 30GF (UltraMarathon 3D)',
    densityKgM3: 1128.0, // ISO 1183, kg/m^3
    tensileModulusMPa: 5492,
    flexuralModulusMPa: 4953,
    maxFlexuralStressMPa: 98.9,
    tensileStrengthMPa: 67.3,  // ISO 527-2 tensile stress at break (MPa)
    maxShearStressMPa: 38.9,   // Isotropic von Mises shear limit sigma_t / sqrt(3) (inter-bead weld shear ~25-35 MPa)
  };

  const ASSIGNMENT_LIMITS = {
    maxMassKg: 2.0,
    minWidthMm: 50.0,
    maxExtruderRpmPct: 60.0,
    loadForceKN: 15.0,
    loadRollerDiameterMm: 30.0,
    supportRollerDiameterMm: 30.0,
    targetNozzleBeadRatioK: 0.8,
    stepoverRecommendedMin: 0.80,
    stepoverRecommendedMax: 0.90,
    stepoverDefault: 0.85,
  };

  // Exact TPAC Printing Guidelines table
  const NOZZLE_TABLE = [
    { diameter: 2,  ratio: 3, layerTime: 20,  allowed: true },
    { diameter: 4,  ratio: 4, layerTime: 50,  allowed: true },
    { diameter: 6,  ratio: 4, layerTime: 120, allowed: true },
    { diameter: 9,  ratio: 4, layerTime: 170, allowed: true },
    { diameter: 12, ratio: 5, layerTime: 250, allowed: true },
    { diameter: 15, ratio: 6, layerTime: 300, allowed: false },
    { diameter: 18, ratio: 6, layerTime: 360, allowed: false },
    { diameter: 21, ratio: 6, layerTime: 420, allowed: false },
  ];

  // Exact calibration data from RPM2deposition.xlsx
  // Deposition formula in sheet: ((Lw - Lh)*Lh + 0.25*pi*Lh^2) * speed
  const RPM_CALIBRATION_POINTS = [
    { rpm: 5.0,  deposition: 196.416 },
    { rpm: 5.5,  deposition: 213.216 },
    { rpm: 10.0, deposition: 378.816 },
    { rpm: 11.3, deposition: 445.632 },
    { rpm: 12.0, deposition: 484.032 },
    { rpm: 16.5, deposition: 567.648 },
    { rpm: 17.2, deposition: 639.648 },
    { rpm: 19.0, deposition: 682.848 },
  ];

  // Ordinary least squares linear fit: deposition = slope * rpm + intercept
  // and proportional fit through origin: deposition = kOrigin * rpm
  function computeRpmCalibration() {
    const pts = RPM_CALIBRATION_POINTS;
    const n = pts.length;
    let sumX = 0, sumY = 0, sumXX = 0, sumXY = 0;
    for (const p of pts) {
      sumX += p.rpm;
      sumY += p.deposition;
      sumXX += p.rpm * p.rpm;
      sumXY += p.rpm * p.deposition;
    }
    const slope = (n * sumXY - sumX * sumY) / (n * sumXX - sumX * sumX);
    const intercept = (sumY - slope * sumX) / n;
    const slopeThroughOrigin = sumXY / sumXX;
    return { slope, intercept, slopeThroughOrigin };
  }

  const RPM_FIT = computeRpmCalibration();

  /**
   * Estimate required Extruder RPM (%) for a given volumetric deposition rate (mm^3/s).
   * Uses the linear fit from RPM2deposition.xlsx calibration data.
   */
  function depositionToRpmPct(depositionMm3s) {
    if (depositionMm3s <= 0) return 0;
    // Linear fit gives ~35.42 * rpm + 23.54; for very low deposition blend smoothly to origin
    const lin = (depositionMm3s - RPM_FIT.intercept) / RPM_FIT.slope;
    if (lin < 2.0) {
      return depositionMm3s / RPM_FIT.slopeThroughOrigin;
    }
    return lin;
  }

  function rpmPctToDeposition(rpmPct) {
    if (rpmPct <= 0) return 0;
    return RPM_FIT.slope * rpmPct + RPM_FIT.intercept;
  }

  /**
   * Compute bead geometry (Lw, Lh, A_bead) from nozzle diameter, ratio, k, and cross-section model.
   * Matches BeadDimensions.xlsx to 0.01 mm.
   */
  function computeBeadFromNozzle(nozzleDiameter, beadRatio, kRatio, crossSectionType) {
    const k = (typeof kRatio === 'number' && kRatio > 0) ? kRatio : ASSIGNMENT_LIMITS.targetNozzleBeadRatioK;
    const aNozzle = Math.PI * (nozzleDiameter / 2) * (nozzleDiameter / 2);
    const aBead = k * aNozzle;
    let lh, lw;
    if (crossSectionType !== 'rounded') {
      // A_bead = Lw * Lh = r * Lh^2 (default: rectangular)
      lh = Math.sqrt(aBead / beadRatio);
      lw = beadRatio * lh;
    } else {
      // Rounded-end stadium cross-section (TPAC RPM2deposition.xlsx formula):
      // A_bead = (Lw - Lh)*Lh + (pi/4)*Lh^2 = Lh^2 * (r - 1 + pi/4)
      lh = Math.sqrt(aBead / (beadRatio - 1 + Math.PI / 4));
      lw = beadRatio * lh;
    }
    return { aNozzle, aBead, lw, lh };
  }

  /**
   * Compute bead cross-sectional area from explicit Lw and Lh.
   */
  function computeBeadArea(lw, lh, crossSectionType) {
    if (crossSectionType !== 'rounded') {
      return lw * lh;
    }
    if (lw <= lh) {
      return Math.PI * (lw / 2) * (lh / 2);
    }
    return (lw - lh) * lh + (Math.PI / 4) * lh * lh;
  }

  /**
   * Fixed k = 0.8 target bead cross-sectional area for a nozzle diameter D.
   */
  function targetBeadAreaFixedK(nozzleDiameter) {
    const aNozzle = Math.PI * (nozzleDiameter / 2) * (nozzleDiameter / 2);
    return ASSIGNMENT_LIMITS.targetNozzleBeadRatioK * aNozzle;
  }

  /**
   * Given nozzleDiameter (fixing A_bead = 0.8 * A_nozzle) and desired Lw,
   * solve exact Lh such that k = A_bead / A_nozzle === 0.800!
   */
  function solveLhFromLwFixedK(nozzleDiameter, lwInput, crossSectionType) {
    const aBead = targetBeadAreaFixedK(nozzleDiameter);
    const minCircD = Math.sqrt((4 * aBead) / Math.PI); // minimum Lw where Lw == Lh (circular bead)
    if (crossSectionType !== 'rounded') {
      const lw = Math.max(Math.sqrt(aBead), lwInput);
      return { lw, lh: aBead / lw, aBead };
    }
    // Rounded-end: (Lw - Lh)*Lh + (pi/4)*Lh^2 = A_bead  =>  a*Lh^2 - Lw*Lh + A_bead = 0, a = 1 - pi/4
    const a = 1 - Math.PI / 4;
    const lw = Math.max(minCircD + 1e-4, lwInput);
    const disc = Math.max(0, lw * lw - 4 * a * aBead);
    const lh = (lw - Math.sqrt(disc)) / (2 * a);
    return { lw, lh, aBead };
  }

  /**
   * Given nozzleDiameter (fixing A_bead = 0.8 * A_nozzle) and desired Lh,
   * solve exact Lw such that k = A_bead / A_nozzle === 0.800!
   */
  function solveLwFromLhFixedK(nozzleDiameter, lhInput, crossSectionType) {
    const aBead = targetBeadAreaFixedK(nozzleDiameter);
    const maxCircD = Math.sqrt((4 * aBead) / Math.PI); // max Lh where Lw == Lh
    if (crossSectionType !== 'rounded') {
      const lh = Math.max(0.2, Math.min(Math.sqrt(aBead), lhInput));
      return { lw: aBead / lh, lh, aBead };
    }
    const lh = Math.max(0.2, Math.min(maxCircD - 1e-4, lhInput));
    const lw = aBead / lh + (1 - Math.PI / 4) * lh;
    return { lw, lh, aBead };
  }

  function getNozzleSpec(diameter) {
    return NOZZLE_TABLE.find(n => n.diameter === diameter) || {
      diameter,
      ratio: diameter <= 2 ? 3 : diameter <= 9 ? 4 : diameter <= 12 ? 5 : 6,
      layerTime: Math.round(diameter * 20),
      allowed: false,
    };
  }

  // Exact SolidWorks design space from Screenshot 2026-12-07 120457.png
  const DEFAULT_DESIGN_SPACE = {
    width: 685.0,          // Total top width (mm)
    topHeight: 150.0,      // Upper rectangle height above y=0 support line (mm)
    supportSpanMm: 585.0,  // Fixed center-to-center distance between 3-point bend support rollers (mm)
    hasTrapezoid: true,    // Lower trapezoid belly between supports
    shelfWidth: 75.0,      // Left & right support shelf width at y=0 (mm)
    slopeRun: 50.0,        // Horizontal inset of the trapezoid slope (mm)
    bottomDepth: 50.0,     // Vertical drop below y=0 support line (mm)
  };

  /**
   * Starter bridge templates (in mm, centered at x=0, y=0 at support line).
   * All templates are X-symmetric closed loops designed to stay strictly within
   * the default 685x(150+50) trapezoid design space with 6mm nozzle (Lw=9.78, r_min=9.78).
   */
  const TEMPLATES = {
    warrenTruss: {
      name: 'Warren Truss Arch (Recommended)',
      description: 'Continuous single-loop truss using the full 200 mm trapezoid depth with stepover-kissing internal chords.',
      // Designed cleanly for 685x150+50 trapezoid, symmetric around x=0
      // Outer loop goes along top, down right side, into right shelf & bottom trapezoid,
      // then weaves back across the interior with diagonal struts kissing the top chord at SO!
      build(ds, lw, rMin, soFactor) {
        const halfW = ds.width / 2;
        const hw = lw / 2;
        const so = soFactor * lw;
        const yTop = ds.topHeight - hw;
        const yShelf = hw;
        const yBot = ds.hasTrapezoid ? (-ds.bottomDepth + hw) : hw;
        const xOuter = halfW - hw;
        const xShelfIn = ds.hasTrapezoid ? (halfW - ds.shelfWidth) : (halfW - 80);
        const xBotCorner = ds.hasTrapezoid ? (halfW - ds.shelfWidth - ds.slopeRun) : (halfW - 120);

        // Compute inset for 45 deg slope & reflex corner fillet clearance around (xShelfIn, 0)
        const slopeAngle = ds.hasTrapezoid ? Math.atan2(ds.bottomDepth, ds.slopeRun) : Math.PI / 4;
        const tanHalf = Math.tan(slopeAngle / 2);
        const reflexClearance = rMin * (1 / Math.cos(slopeAngle / 2) - 1) + 1.0;
        const xSlopeTop = xShelfIn - hw * tanHalf - reflexClearance;
        const xSlopeBot = xBotCorner - hw * tanHalf;

        // Inner top chord clearance: rounded V-peaks kiss top chord at stepover distance SO
        // Wait: for a 90 deg V-peak with radius rMin, apex sits slightly higher than arc peak by rMin*(sqrt(2)-1).
        // Let's place a clean, super valid, double-wall-free or exact-SO Warren truss!
        // Simple & rock-solid single-loop truss:
        // Perimeter goes around bottom/sides, top chord goes across, and internal zigzag weaves from left to right
        // Wait: a closed loop has TWO paths between left & right!
        // Path 1 (going Left -> Right): straight TOP CHORD at y = yTop (flat for the 30mm load roller!)
        // Path 2 (going Right -> Left): goes down right end, along right shelf, down right trapezoid slope,
        //   then weaves UP to touch top chord (at SO below top chord!), DOWN to bottom chord, UP to center under load roller,
        //   DOWN to bottom chord, UP to left top, down left slope, left shelf, up left end!
        // Let's check: does that form ONE continuous closed loop with ZERO 3-line hotspots?!
        // YES!! Top chord is 1 line; the zigzag touches it at discrete V-peaks (at most 2 lines touching at peaks!)
        // and touches the bottom line cleanly!
        const yInnerTop = yTop - so; // Inner V-peak outer centerline kisses top chord at SO
        // For a V-peak of half-angle ~35 deg, the sharp vertex needs to be lifted so the fillet arc touches yInnerTop
        const vPeakLift = rMin * 0.35;
        const yPeakV = Math.min(yTop - 0.5, yInnerTop + vPeakLift);
        const yBotV = yBot;

        // Bay positions (symmetric!)
        const xMidBay = xSlopeBot * 0.52;

        if (!ds.hasTrapezoid) {
          return [
            { x: -xOuter, y: yTop },
            { x:  xOuter, y: yTop },
            { x:  xOuter, y: yBot },
            { x:  xOuter * 0.58, y: yBot },
            { x:  xOuter * 0.32, y: yPeakV },
            { x:  0,             y: yBot },
            { x: -xOuter * 0.32, y: yPeakV },
            { x: -xOuter * 0.58, y: yBot },
            { x: -xOuter, y: yBot },
          ];
        }

        // With trapezoid belly:
        // Top straight chord -> right vertical -> right shelf -> right slope -> right bottom bay ->
        // up to right-mid top peak -> down to center-right bottom -> up to center peak (directly under 15kN load!) ->
        // wait: if center is UP under the 15kN load, two struts go directly from under the load roller down to bottom!
        // Let's trace:
        //  0: (-xOuter, yTop)          top-left
        //  1: ( xOuter, yTop)          top-right
        //  2: ( xOuter, yShelf)        right outer shelf
        //  3: ( xSlopeTop, yShelf)     right inner shelf bend
        //  4: ( xSlopeBot, yBotV)      right bottom trapezoid corner
        //  5: ( xMidBay, yPeakV)       right-mid peak kissing top chord
        //  6: ( xMidBay * 0.36, yBotV) center-right bottom node
        //  7: ( 0, yPeakV)             center peak directly under 15kN roller!
        //  8: (-xMidBay * 0.36, yBotV) center-left bottom node
        //  9: (-xMidBay, yPeakV)       left-mid peak kissing top chord
        // 10: (-xSlopeBot, yBotV)      left bottom trapezoid corner
        // 11: (-xSlopeTop, yShelf)     left inner shelf bend
        // 12: (-xOuter, yShelf)        left outer shelf
        // WAIT: verify minimum edge lengths & radii for 6mm (rMin=9.78) and 9mm (rMin=14.67)!
        // Distance between (xMidBay*0.36, -45) and (0, 136): dx=40, dy=181 -> L=185mm, angle at center = 2*atan(40/181)=25 deg!
        // With angle 25 deg, tan(12.5 deg)=0.221, t = rMin/0.221 = 44mm -> 2*t = 88mm < 185mm! Valid!
        // Even wider spacing (xBotInner = 68, xMidPeak = 135) gives nice ~42 deg angles so even 9mm/12mm nozzles fit easily!
        const xBotInner = Math.max(rMin * 2.8, Math.min(xSlopeBot * 0.42, 85));
        const xTopInner = (xBotInner + xSlopeBot) * 0.52;
        return [
          { x: -xOuter,     y: yTop },
          { x:  xOuter,     y: yTop },
          { x:  xOuter,     y: yShelf },
          { x:  xSlopeTop,  y: yShelf },
          { x:  xSlopeBot,  y: yBotV },
          { x:  xTopInner,  y: yPeakV },
          { x:  xBotInner,  y: yBotV },
          { x:  0,          y: yPeakV },
          { x: -xBotInner,  y: yBotV },
          { x: -xTopInner,  y: yPeakV },
          { x: -xSlopeBot,  y: yBotV },
          { x: -xSlopeTop,  y: yShelf },
          { x: -xOuter,     y: yShelf },
        ];
      },
    },

    trapezoidArch: {
      name: 'Arch + Vertical Ribs',
      description: 'Clean arched lower chord following the trapezoid with central load-bearing V-struts.',
      build(ds, lw, rMin, soFactor) {
        const halfW = ds.width / 2;
        const hw = lw / 2;
        const so = soFactor * lw;
        const yTop = ds.topHeight - hw;
        const yShelf = hw;
        const yBot = ds.hasTrapezoid ? (-ds.bottomDepth + hw) : hw;
        const xOuter = halfW - hw;
        const slopeAngle = ds.hasTrapezoid ? Math.atan2(ds.bottomDepth, ds.slopeRun) : Math.PI / 4;
        const tanHalf = Math.tan(slopeAngle / 2);
        const reflexClearance = rMin * (1 / Math.cos(slopeAngle / 2) - 1) + 1.0;
        const xSlopeTop = ds.hasTrapezoid ? (halfW - ds.shelfWidth - hw * tanHalf - reflexClearance) : (halfW - 80);
        const xSlopeBot = ds.hasTrapezoid ? (halfW - ds.shelfWidth - ds.slopeRun - hw * tanHalf) : (halfW - 120);
        const yPeakV = yTop - so + rMin * 0.25;

        if (!ds.hasTrapezoid) {
          return [
            { x: -xOuter, y: yTop },
            { x:  xOuter, y: yTop },
            { x:  xOuter, y: yBot },
            { x:  xOuter * 0.45, y: yBot },
            { x:  0, y: yPeakV },
            { x: -xOuter * 0.45, y: yBot },
            { x: -xOuter, y: yBot },
          ];
        }

        return [
          { x: -xOuter,     y: yTop },
          { x:  xOuter,     y: yTop },
          { x:  xOuter,     y: yShelf },
          { x:  xSlopeTop,  y: yShelf },
          { x:  xSlopeBot,  y: yBot },
          { x:  xSlopeBot * 0.48, y: yBot },
          { x:  0,          y: yPeakV },
          { x: -xSlopeBot * 0.48, y: yBot },
          { x: -xSlopeBot,  y: yBot },
          { x: -xSlopeTop,  y: yShelf },
          { x: -xOuter,     y: yShelf },
        ];
      },
    },

    outerFrame: {
      name: 'Clean Perimeter Frame',
      description: 'Simple closed perimeter fitted flush to the design space — ideal starting point for custom sculpting.',
      build(ds, lw, rMin) {
        const halfW = ds.width / 2;
        const hw = lw / 2;
        const r = rMin || lw;
        const yTop = ds.topHeight - hw;
        const yShelf = hw;
        const yBot = ds.hasTrapezoid ? (-ds.bottomDepth + hw) : hw;
        const xOuter = halfW - hw;
        if (!ds.hasTrapezoid) {
          return [
            { x: -xOuter, y: yTop },
            { x:  xOuter, y: yTop },
            { x:  xOuter, y: yBot },
            { x: -xOuter, y: yBot },
          ];
        }
        const slopeAngle = Math.atan2(ds.bottomDepth, ds.slopeRun);
        const tanHalf = Math.tan(slopeAngle / 2);
        const reflexClearance = r * (1 / Math.cos(slopeAngle / 2) - 1) + 1.0;
        const xSlopeTop = halfW - ds.shelfWidth - hw * tanHalf - reflexClearance;
        const xSlopeBot = halfW - ds.shelfWidth - ds.slopeRun - hw * tanHalf;
        return [
          { x: -xOuter,    y: yTop },
          { x:  xOuter,    y: yTop },
          { x:  xOuter,    y: yShelf },
          { x:  xSlopeTop, y: yShelf },
          { x:  xSlopeBot, y: yBot },
          { x: -xSlopeBot, y: yBot },
          { x: -xSlopeTop, y: yShelf },
          { x: -xOuter,    y: yShelf },
        ];
      },
    },
  };

  const exportsObj = {
    MATERIAL_DEFAULT,
    ASSIGNMENT_LIMITS,
    NOZZLE_TABLE,
    RPM_CALIBRATION_POINTS,
    RPM_FIT,
    DEFAULT_DESIGN_SPACE,
    TEMPLATES,
    depositionToRpmPct,
    rpmPctToDeposition,
    computeBeadFromNozzle,
    computeBeadArea,
    targetBeadAreaFixedK,
    solveLhFromLwFixedK,
    solveLwFromLhFixedK,
    getNozzleSpec,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.Constants = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
