/**
 * Bambu Lab A1 FullControl-Style Single-Line G-code & .gcode.3mf Generator
 *
 * Generates directly printable Bambu Lab A1 G-code (based on an authentic A1 0.4 mm PLA
 * BambuStudio profile) for printing a scaled single-line LFAM bridge continuously with:
 *   - Slow, thick over-extrusion (e.g. ~2.0 mm line width, 0.30-0.50 mm layer height)
 *   - True-to-scale XY and Z dimensions (auto-coupled Lw_print = Scale * Lw_bridge)
 *   - First-layer exterior approach/priming tail on the front side (easy to snip off)
 *   - ZERO retractions across all printed layers (Continuous Spiral Z or Planar No-Retract)
 *   - Exact A1 start/end sequences with adaptive G29 bed leveling over the actual bridge bbox
 *   - Optional .gcode.3mf Bambu Studio / A1 plate package with MD5 checksum & thumbnail
 */
(function (root) {
  'use strict';

  const E = (typeof module !== 'undefined' && module.exports)
    ? require('./exporters.js')
    : root.BridgeCAD.Exporters;

  const A1_BED = {
    widthMm: 256.0,
    depthMm: 256.0,
    heightMm: 256.0,
    marginXMm: 14.0,
    marginFrontYMm: 16.0, // Keep clear of front calibration line at Y=-0.5..1.0
    marginBackYMm: 14.0,
    filamentDiameterMm: 1.75,
    filamentDensityGCm3: 1.26, // Bambu PLA Basic (matches Disc_PLA_6m44s.gcode)
    nozzleDiameterMm: 0.4,
    maxVolumetricFlowMm3S: 21.0, // Bambu PLA Basic @BBL A1
    startupTimeSec: 375, // ~6m 15s A1 heat + wipe + ABL + cali prep
  };

  const FILAMENT_AREA_MM2 = Math.PI * (A1_BED.filamentDiameterMm / 2) * (A1_BED.filamentDiameterMm / 2);

  const DEFAULT_A1_SETTINGS = {
    targetLineWidthMm: 2.2,
    layerHeightMm: 0.40,
    printSpeedMmS: 3.0,
    flowRatio: 1.10,
    zMode: 'spiral',           // 'spiral' | 'planar'
    autoZScale: true,
    numLayersOverride: 19,
    approachLengthMm: 0.0,
    nozzleTempC: 260,
    bedTempC: 65,
    fanPct: 100,
    bedType: 'Textured PEI Plate', // 'Textured PEI Plate' | 'Smooth PEI Plate'
  };

  function clamp(v, lo, hi) {
    return Math.max(lo, Math.min(hi, v));
  }

  function smoothstep(t) {
    const c = clamp(t, 0, 1);
    return c * c * (3 - 2 * c);
  }

  function fmt(n, dec) {
    const d = dec !== undefined ? dec : 3;
    const v = Math.abs(n) < 1e-9 ? 0 : n;
    return v.toFixed(d);
  }

  function fmtTrim(n, dec) {
    const s = fmt(n, dec);
    return s.includes('.') ? s.replace(/\.?0+$/, '') : s;
  }

  function formatDuration(totalSec) {
    const sec = Math.max(0, Math.round(totalSec));
    const h = Math.floor(sec / 3600);
    const m = Math.floor((sec % 3600) / 60);
    const s = sec % 60;
    if (h > 0) return `${h}h ${m}m ${s}s`;
    if (m > 0) return `${m}m ${s}s`;
    return `${s}s`;
  }

  /**
   * Stadium (rounded-rectangle) bead cross-sectional area matching BambuStudio / FullControl.
   */
  function computeStadiumArea(lw, lh) {
    if (lw <= lh) {
      return Math.PI * (lw / 2) * (lh / 2);
    }
    return (lw - lh) * lh + (Math.PI / 4) * lh * lh;
  }

  /**
   * Measure unscaled centerline bounding box & total length of path.primitives.
   */
  function measurePathBounds(path) {
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    let totalLen = 0;

    const addPt = (x, y) => {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    };

    for (const prim of path.primitives) {
      totalLen += prim.length || 0;
      if (prim.type === 'line') {
        addPt(prim.a.x, prim.a.y);
        addPt(prim.b.x, prim.b.y);
      } else {
        const steps = Math.max(8, Math.ceil(Math.abs(prim.sweep) / (Math.PI / 16)));
        for (let i = 0; i <= steps; i++) {
          const ang = prim.startAngle + (i / steps) * prim.sweep;
          addPt(prim.center.x + prim.radius * Math.cos(ang), prim.center.y + prim.radius * Math.sin(ang));
        }
      }
    }

    if (!Number.isFinite(minX)) {
      return { minX: 0, maxX: 0, minY: 0, maxY: 0, width: 0, height: 0, centerX: 0, centerY: 0, totalLen: 0 };
    }
    return {
      minX, maxX, minY, maxY,
      width: maxX - minX,
      height: maxY - minY,
      centerX: (minX + maxX) * 0.5,
      centerY: (minY + maxY) * 0.5,
      totalLen,
    };
  }

  /**
   * Compute recommended scale factor & line width that fits the A1 bed comfortably
   * while targeting ~targetLineWidthMm (default 2.0 mm).
   */
  function computeRecommendedScale(path, state, targetLwMm) {
    const desiredLw = (typeof targetLwMm === 'number' && targetLwMm > 0) ? targetLwMm : DEFAULT_A1_SETTINGS.targetLineWidthMm;
    const bridgeLw = Math.max(0.5, (state && state.lw) ? state.lw : 10.0);
    const bounds = measurePathBounds(path);
    const fullW = Math.max(1, bounds.width + bridgeLw);
    const fullH = Math.max(1, bounds.height + bridgeLw);

    const safeW = A1_BED.widthMm - 2 * A1_BED.marginXMm;
    const approachReserveY = 14.0;
    const safeH = A1_BED.depthMm - A1_BED.marginFrontYMm - A1_BED.marginBackYMm - approachReserveY;

    const maxScaleFit = Math.min(safeW / fullW, safeH / fullH);
    const rawScale = desiredLw / bridgeLw;
    const scale = Math.min(rawScale, maxScaleFit);
    const clampedToBed = rawScale > maxScaleFit + 1e-6;

    return {
      scale,
      maxScaleFit,
      lineWidthMm: scale * bridgeLw,
      clampedToBed,
      bounds,
    };
  }

  /**
   * Discretize path.primitives into a dense scaled closed polyline on the A1 bed,
   * rotated to start and end at the optimal exterior front-bottom point P0.
   */
  function buildScaledLoopAndApproach(path, state, opts) {
    const bridgeLw = Math.max(0.5, (state && state.lw) ? state.lw : 10.0);
    const bridgeZ = Math.max(1.0, (state && state.numLayers && state.lh) ? (state.numLayers * state.lh) : 50.0);

    const settings = { ...DEFAULT_A1_SETTINGS, ...(opts || {}) };
    const lwPrint = clamp(Number(settings.targetLineWidthMm) || DEFAULT_A1_SETTINGS.targetLineWidthMm, 0.5, 5.0);
    const scale = (typeof settings.scale === 'number' && settings.scale > 0)
      ? settings.scale
      : (lwPrint / bridgeLw);
    const effectiveLw = scale * bridgeLw;
    const lh = clamp(Number(settings.layerHeightMm) || DEFAULT_A1_SETTINGS.layerHeightMm, 0.12, 0.80);
    const printSpeed = clamp(Number(settings.printSpeedMmS) || DEFAULT_A1_SETTINGS.printSpeedMmS, 1.0, 60.0);
    const firstLayerSpeed = Math.max(1.5, Math.min(printSpeed, Math.round(printSpeed * 0.8 * 2) / 2));
    const flowRatio = clamp(Number(settings.flowRatio) || DEFAULT_A1_SETTINGS.flowRatio, 0.5, 1.6);
    const approachLen = clamp(Number(settings.approachLengthMm) >= 0 ? Number(settings.approachLengthMm) : DEFAULT_A1_SETTINGS.approachLengthMm, 0, 100);
    const zMode = settings.zMode === 'planar' ? 'planar' : 'spiral';
    const nozzleTempC = clamp(Math.round(Number(settings.nozzleTempC) || DEFAULT_A1_SETTINGS.nozzleTempC), 170, 300);
    const bedTempC = clamp(Math.round(Number(settings.bedTempC) !== undefined && !Number.isNaN(Number(settings.bedTempC)) ? Number(settings.bedTempC) : DEFAULT_A1_SETTINGS.bedTempC), 0, 100);
    const fanPct = clamp(Math.round(Number(settings.fanPct) !== undefined && !Number.isNaN(Number(settings.fanPct)) ? Number(settings.fanPct) : DEFAULT_A1_SETTINGS.fanPct), 0, 100);
    const bedType = settings.bedType || 'Textured PEI Plate';

    const targetZMm = bridgeZ * scale;
    const autoLayers = Math.max(2, Math.round(targetZMm / lh));
    const numLayers = (settings.autoZScale !== false)
      ? autoLayers
      : clamp(Math.round(Number(settings.numLayersOverride) || autoLayers), 1, 500);
    const actualZMm = numLayers * lh;

    const rawBounds = measurePathBounds(path);
    const scaledSpanX = (rawBounds.width + bridgeLw) * scale;
    const scaledSpanY = (rawBounds.height + bridgeLw) * scale;

    // Position centered on the 256x256 A1 bed; shift +Y slightly if needed for front approach room
    const bedCenterX = A1_BED.widthMm * 0.5;
    let bedCenterY = A1_BED.depthMm * 0.5;

    const approachDropY = approachLen > 0 ? clamp(effectiveLw * 3.5, 7.5, 13.0) : 0;
    const preliminaryMinY = bedCenterY - (rawBounds.height * scale) * 0.5 - effectiveLw * 0.5 - approachDropY;
    if (preliminaryMinY < A1_BED.marginFrontYMm) {
      const shiftY = A1_BED.marginFrontYMm - preliminaryMinY;
      const maxAllowShift = (A1_BED.depthMm - A1_BED.marginBackYMm) - (bedCenterY + scaledSpanY * 0.5);
      bedCenterY += Math.max(0, Math.min(shiftY, maxAllowShift));
    }

    const toBed = (p) => ({
      x: bedCenterX + (p.x - rawBounds.centerX) * scale,
      y: bedCenterY + (p.y - rawBounds.centerY) * scale,
    });

    // 1. Discretize closed centerline loop in bed coordinates
    const rawPts = [];
    const pushPt = (pt) => {
      if (rawPts.length === 0) {
        rawPts.push(pt);
      } else {
        const prev = rawPts[rawPts.length - 1];
        if (Math.hypot(pt.x - prev.x, pt.y - prev.y) > 1e-3) {
          rawPts.push(pt);
        }
      }
    };

    const maxArcRad = (4.0 * Math.PI) / 180;
    const maxChordMm = 0.45;
    const maxLineStepMm = 2.5;

    for (const prim of path.primitives) {
      if (prim.type === 'line') {
        const a = toBed(prim.a);
        const b = toBed(prim.b);
        const segLen = Math.hypot(b.x - a.x, b.y - a.y);
        const nSub = Math.max(1, Math.ceil(segLen / maxLineStepMm));
        for (let k = 0; k < nSub; k++) {
          const t = k / nSub;
          pushPt({ x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) });
        }
      } else {
        const rScaled = prim.radius * scale;
        const arcLenScaled = prim.length * scale;
        const nSub = Math.max(
          2,
          Math.ceil(Math.abs(prim.sweep) / maxArcRad),
          Math.ceil(arcLenScaled / maxChordMm)
        );
        const cBed = toBed(prim.center);
        for (let k = 0; k < nSub; k++) {
          const ang = prim.startAngle + (k / nSub) * prim.sweep;
          pushPt({
            x: cBed.x + rScaled * Math.cos(ang),
            y: cBed.y + rScaled * Math.sin(ang),
          });
        }
      }
    }

    // Remove duplicate closing point if close to rawPts[0]
    while (rawPts.length > 2 && Math.hypot(rawPts[rawPts.length - 1].x - rawPts[0].x, rawPts[rawPts.length - 1].y - rawPts[0].y) < 1e-3) {
      rawPts.pop();
    }

    if (rawPts.length < 3) {
      throw new Error('Bridge path is empty or has too few points for G-code export.');
    }

    // 2. Find optimal exterior seam point P0 at global minY (front-most point on the bridge!)
    //    Because y <= P0.y is mathematically outside the entire bridge, an approach path in y < P0.y
    //    is guaranteed never to cross or collide with any bridge strut!
    let loopMinY = Infinity;
    for (const p of rawPts) {
      if (p.y < loopMinY) loopMinY = p.y;
    }

    const bottomTol = 0.15;
    const nPts = rawPts.length;
    const isBottom = rawPts.map(p => p.y <= loopMinY + bottomTol);

    // Find the longest contiguous bottom run (handling wrap-around)
    let bestStartIdx = -1;
    let bestRunLen = -1;
    let bestMidIdx = 0;

    // Find an index that is NOT bottom to avoid splitting a wrap-around run
    let scanOffset = isBottom.indexOf(false);
    if (scanOffset < 0) scanOffset = 0;

    let runStart = -1;
    let runArc = 0;
    for (let step = 0; step <= nPts; step++) {
      const idx = (scanOffset + step) % nPts;
      const prevIdx = (idx - 1 + nPts) % nPts;
      if (step < nPts && isBottom[idx]) {
        if (runStart < 0) {
          runStart = step;
          runArc = 0;
        } else {
          runArc += Math.hypot(rawPts[idx].x - rawPts[prevIdx].x, rawPts[idx].y - rawPts[prevIdx].y);
        }
      } else if (runStart >= 0) {
        const runEnd = step - 1;
        if (runArc > bestRunLen) {
          bestRunLen = runArc;
          bestStartIdx = runStart;
          // Pick midpoint by arc length inside [runStart .. runEnd]
          const halfArc = runArc * 0.5;
          let acc = 0;
          let midStep = Math.floor((runStart + runEnd) * 0.5);
          for (let k = runStart + 1; k <= runEnd; k++) {
            const a = rawPts[(scanOffset + k - 1) % nPts];
            const b = rawPts[(scanOffset + k) % nPts];
            acc += Math.hypot(b.x - a.x, b.y - a.y);
            if (acc >= halfArc) {
              midStep = k;
              break;
            }
          }
          bestMidIdx = (scanOffset + midStep) % nPts;
        }
        runStart = -1;
        runArc = 0;
      }
    }

    // Fallback to exact minimum-Y vertex if no multi-point flat run exists
    if (bestStartIdx < 0) {
      let minVal = Infinity;
      for (let i = 0; i < nPts; i++) {
        if (rawPts[i].y < minVal) {
          minVal = rawPts[i].y;
          bestMidIdx = i;
        }
      }
    }

    // Rotate closed loop so loopPts[0] === P0 and loopPts[loopPts.length - 1] === P0
    const loopPts = [];
    for (let k = 0; k < nPts; k++) {
      loopPts.push(rawPts[(bestMidIdx + k) % nPts]);
    }
    loopPts.push({ x: loopPts[0].x, y: loopPts[0].y });

    // Compute exact loop arc length and cumulative distances
    const cumS = [0];
    let loopLengthMm = 0;
    for (let i = 1; i < loopPts.length; i++) {
      loopLengthMm += Math.hypot(loopPts[i].x - loopPts[i - 1].x, loopPts[i].y - loopPts[i - 1].y);
      cumS.push(loopLengthMm);
    }

    // Determine local outgoing tangent at P0
    const p0 = loopPts[0];
    let tx = 1, ty = 0;
    for (let i = 1; i < loopPts.length; i++) {
      const dx = loopPts[i].x - p0.x;
      const dy = loopPts[i].y - p0.y;
      const d = Math.hypot(dx, dy);
      if (d > 0.2) {
        tx = dx / d;
        ty = dy / d;
        break;
      }
    }

    // 3. Build exterior priming / approach path on Layer 1 entering P0 cleanly at 45° from below
    const approachPts = [];
    let actualApproachLenMm = 0;
    if (approachLen > 0.5) {
      let signX = Math.abs(tx) > 0.15 ? (tx >= 0 ? 1 : -1) : 1;
      const dropY = clamp(effectiveLw * 3.5, 7.5, 13.0);
      const diagLen = dropY * Math.SQRT2;
      const horizLen = Math.max(8.0, approachLen - diagLen);
      const yLine = p0.y - dropY;

      // Check horizontal bed clearance; if upstream exceeds bed edge, try opposite side
      const elbowCandX = p0.x - signX * dropY;
      const startCandX = elbowCandX - signX * horizLen;
      if (startCandX < 10.0 || startCandX > A1_BED.widthMm - 10.0) {
        const altSignX = -signX;
        const altStartX = (p0.x - altSignX * dropY) - altSignX * horizLen;
        if (altStartX >= 10.0 && altStartX <= A1_BED.widthMm - 10.0) {
          signX = altSignX;
        }
      }

      const elbowX = clamp(p0.x - signX * dropY, 10.0, A1_BED.widthMm - 10.0);
      const startX = clamp(elbowX - signX * horizLen, 10.0, A1_BED.widthMm - 10.0);
      const safeYLine = clamp(yLine, 8.0, p0.y - 4.0);

      // Gentle fillet at elbow between horizontal prime run and 45° ramp into P0
      const pStart = { x: startX, y: safeYLine };
      const pElbow = { x: elbowX, y: safeYLine };
      const v1x = pElbow.x - pStart.x;
      const v1y = pElbow.y - pStart.y;
      const l1 = Math.hypot(v1x, v1y);
      const v2x = p0.x - pElbow.x;
      const v2y = p0.y - pElbow.y;
      const l2 = Math.hypot(v2x, v2y);

      const pushApp = (pt) => {
        if (approachPts.length === 0 || Math.hypot(pt.x - approachPts[approachPts.length - 1].x, pt.y - approachPts[approachPts.length - 1].y) > 1e-3) {
          approachPts.push(pt);
        }
      };

      pushApp(pStart);
      if (l1 > 4.0 && l2 > 4.0) {
        const setback = Math.min(3.0, l1 * 0.35, l2 * 0.35);
        const fA = { x: pElbow.x - (v1x / l1) * setback, y: pElbow.y - (v1y / l1) * setback };
        const fB = { x: pElbow.x + (v2x / l2) * setback, y: pElbow.y + (v2y / l2) * setback };
        pushApp(fA);
        // Smooth quadratic Bezier corner at elbow (4 subdivisions)
        for (let k = 1; k <= 4; k++) {
          const t = k / 4;
          const u = 1 - t;
          pushApp({
            x: u * u * fA.x + 2 * u * t * pElbow.x + t * t * fB.x,
            y: u * u * fA.y + 2 * u * t * pElbow.y + t * t * fB.y,
          });
        }
      } else {
        pushApp(pElbow);
      }
      pushApp({ x: p0.x, y: p0.y });

      for (let i = 1; i < approachPts.length; i++) {
        actualApproachLenMm += Math.hypot(approachPts[i].x - approachPts[i - 1].x, approachPts[i].y - approachPts[i - 1].y);
      }
    }

    // 4. Compute exact bed bounding boxes (bridge-only and full first-layer including approach)
    const halfW = effectiveLw * 0.5;
    let bridgeMinX = Infinity, bridgeMaxX = -Infinity, bridgeMinY = Infinity, bridgeMaxY = -Infinity;
    for (const p of loopPts) {
      if (p.x - halfW < bridgeMinX) bridgeMinX = p.x - halfW;
      if (p.x + halfW > bridgeMaxX) bridgeMaxX = p.x + halfW;
      if (p.y - halfW < bridgeMinY) bridgeMinY = p.y - halfW;
      if (p.y + halfW > bridgeMaxY) bridgeMaxY = p.y + halfW;
    }

    let firstMinX = bridgeMinX, firstMaxX = bridgeMaxX, firstMinY = bridgeMinY, firstMaxY = bridgeMaxY;
    for (const p of approachPts) {
      if (p.x - halfW < firstMinX) firstMinX = p.x - halfW;
      if (p.x + halfW > firstMaxX) firstMaxX = p.x + halfW;
      if (p.y - halfW < firstMinY) firstMinY = p.y - halfW;
      if (p.y + halfW > firstMaxY) firstMaxY = p.y + halfW;
    }

    const fitsBed =
      firstMinX >= 4.0 &&
      firstMaxX <= A1_BED.widthMm - 4.0 &&
      firstMinY >= 4.0 &&
      firstMaxY <= A1_BED.depthMm - 4.0 &&
      actualZMm <= A1_BED.heightMm - 2.0;

    // 5. Extrusion & timing telemetry
    const beadAreaMm2 = computeStadiumArea(effectiveLw, lh);
    const ePerMm = (beadAreaMm2 / FILAMENT_AREA_MM2) * flowRatio;
    const volumetricFlowMm3S = beadAreaMm2 * flowRatio * printSpeed;
    const firstLayerFlowMm3S = beadAreaMm2 * flowRatio * firstLayerSpeed;
    const extruderSpeedMmS = ePerMm * printSpeed;

    const totalExtrudePathMm = actualApproachLenMm + numLayers * loopLengthMm;
    const totalFilamentMm = totalExtrudePathMm * ePerMm;
    const totalVolCm3 = (totalFilamentMm * FILAMENT_AREA_MM2) / 1000.0;
    const totalWeightG = totalVolCm3 * A1_BED.filamentDensityGCm3;

    const firstLayerTimeSec = (actualApproachLenMm + loopLengthMm) / firstLayerSpeed;
    const upperLayersTimeSec = Math.max(0, numLayers - 1) * (loopLengthMm / printSpeed);
    const modelPrintTimeSec = firstLayerTimeSec + upperLayersTimeSec;
    const totalEstimatedTimeSec = modelPrintTimeSec + A1_BED.startupTimeSec;

    return {
      settings: {
        targetLineWidthMm: effectiveLw,
        scale,
        layerHeightMm: lh,
        printSpeedMmS: printSpeed,
        firstLayerSpeedMmS: firstLayerSpeed,
        flowRatio,
        zMode,
        autoZScale: settings.autoZScale !== false,
        numLayers,
        approachLengthMm: approachLen,
        nozzleTempC,
        bedTempC,
        fanPct,
        bedType,
      },
      loopPts,
      cumS,
      loopLengthMm,
      approachPts,
      actualApproachLenMm,
      bridgeBbox: {
        minX: bridgeMinX,
        maxX: bridgeMaxX,
        minY: bridgeMinY,
        maxY: bridgeMaxY,
        width: bridgeMaxX - bridgeMinX,
        height: bridgeMaxY - bridgeMinY,
      },
      firstLayerBbox: {
        minX: clamp(firstMinX, 2.0, A1_BED.widthMm - 2.0),
        maxX: clamp(firstMaxX, 2.0, A1_BED.widthMm - 2.0),
        minY: clamp(firstMinY, 2.0, A1_BED.depthMm - 2.0),
        maxY: clamp(firstMaxY, 2.0, A1_BED.depthMm - 2.0),
        sizeX: clamp(firstMaxX - firstMinX, 5.0, A1_BED.widthMm - 4.0),
        sizeY: clamp(firstMaxY - firstMinY, 5.0, A1_BED.depthMm - 4.0),
      },
      telemetry: {
        scale,
        scaleDenom: scale > 1e-6 ? (1 / scale) : 0,
        bridgeFullSpanMm: rawBounds.width + bridgeLw,
        bridgeFullHeightMm: rawBounds.height + bridgeLw,
        bridgeFullZMm: bridgeZ,
        scaledSpanMm: bridgeMaxX - bridgeMinX,
        scaledHeightMm: bridgeMaxY - bridgeMinY,
        targetZMm,
        actualZMm,
        numLayers,
        lwPrintMm: effectiveLw,
        lhPrintMm: lh,
        printSpeedMmS: printSpeed,
        firstLayerSpeedMmS: firstLayerSpeed,
        beadAreaMm2,
        ePerMm,
        volumetricFlowMm3S,
        firstLayerFlowMm3S,
        extruderSpeedMmS,
        loopLengthMm,
        approachLengthMm: actualApproachLenMm,
        totalExtrudePathMm,
        totalFilamentMm,
        totalVolCm3,
        totalWeightG,
        firstLayerTimeSec,
        modelPrintTimeSec,
        totalEstimatedTimeSec,
        fitsBed,
      },
    };
  }

  /**
   * Build authentic Bambu Lab A1 MACHINE_START_GCODE matching Disc_PLA_6m44s.gcode,
   * parameterized by temperatures, adaptive G29 first-layer bbox, bed type, and safe travel Z.
   */
  function buildA1StartGcode(plan) {
    const s = plan.settings;
    const t = plan.telemetry;
    const bbox = plan.firstLayerBbox;
    const totalMin = Math.max(1, Math.round(t.totalEstimatedTimeSec / 60));
    const wipeTemp = Math.max(140, Math.min(210, s.nozzleTempC - 50));
    const safeClearZ = fmt(s.layerHeightMm + 2.0, 2);
    const texturedOffsetLine = s.bedType === 'Textured PEI Plate'
      ? 'G29.1 Z-0.02 ; for Textured PEI Plate'
      : '; Smooth / Cool Plate (Z offset 0.00)';
    const chamberFanLine = s.bedTempC > 55
      ? 'M106 P3 S200'
      : (s.bedTempC > 50 ? 'M106 P3 S150' : (s.bedTempC > 45 ? 'M106 P3 S50' : '; chamber fan off'));

    return [
      '; EXECUTABLE_BLOCK_START',
      `M73 P0 R${totalMin}`,
      'M201 X12000 Y12000 Z1500 E5000',
      'M203 X500 Y500 Z30 E30',
      'M204 P12000 R5000 T12000',
      'M205 X9.00 Y9.00 Z3.00 E3.00',
      'M106 S0',
      '; FEATURE: Custom',
      ';===== machine: A1 =========================',
      ';===== FullControl Single-Line Bridge ======',
      'G392 S0',
      'M9833.2',
      '',
      ';===== start to heat heatbed&hotend==========',
      'M1002 gcode_claim_action : 2',
      'M1002 set_filament_type:PLA',
      'M104 S140',
      `M140 S${s.bedTempC}`,
      '',
      ';=====start printer sound ===================',
      'M17',
      'M400 S1',
      'M1006 S1',
      'M1006 A0 B10 L100 C37 D10 M60 E37 F10 N60',
      'M1006 A0 B10 L100 C41 D10 M60 E41 F10 N60',
      'M1006 A0 B10 L100 C44 D10 M60 E44 F10 N60',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N60',
      'M1006 A43 B10 L100 C46 D10 M70 E39 F10 N80',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N80',
      'M1006 A0 B10 L100 C43 D10 M60 E39 F10 N80',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N80',
      'M1006 A0 B10 L100 C41 D10 M80 E41 F10 N80',
      'M1006 A0 B10 L100 C44 D10 M80 E44 F10 N80',
      'M1006 A0 B10 L100 C49 D10 M80 E49 F10 N80',
      'M1006 A0 B10 L100 C0 D10 M80 E0 F10 N80',
      'M1006 A44 B10 L100 C48 D10 M60 E39 F10 N80',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N80',
      'M1006 A0 B10 L100 C44 D10 M80 E39 F10 N80',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N80',
      'M1006 A43 B10 L100 C46 D10 M60 E39 F10 N80',
      'M1006 W',
      'M18',
      ';=====start printer sound ===================',
      '',
      ';=====avoid end stop =================',
      'G91',
      'G380 S2 Z40 F1200',
      'G380 S3 Z-15 F1200',
      'G90',
      '',
      ';===== reset machine status =================',
      'M204 S6000',
      'M630 S0 P0',
      'G91',
      'M17 Z0.3 ; lower the z-motor current',
      'G90',
      'M17 X0.65 Y1.2 Z0.6 ; reset motor current to default',
      'M960 S5 P1 ; turn on logo lamp',
      'G90',
      'M220 S100 ;Reset Feedrate',
      'M221 S100 ;Reset Flowrate',
      'M73.2   R1.0 ;Reset left time magnitude',
      '',
      ';====== cog noise reduction=================',
      'M982.2 S1 ; turn on cog noise reduction',
      'M1002 gcode_claim_action : 13',
      'G28 X',
      'G91',
      'G1 Z5 F1200',
      'G90',
      'G0 X128 F30000',
      'G0 Y254 F3000',
      'G91',
      'G1 Z-5 F1200',
      'M109 S25 H140',
      'M17 E0.3',
      'M83',
      'G1 E10 F1200',
      'G1 E-0.5 F30',
      'M17 D',
      'G28 Z P0 T140; home z with low precision,permit 300deg temperature',
      `M104 S${s.nozzleTempC}`,
      'M1002 judge_flag build_plate_detect_flag',
      'M622 S1',
      '  G39.4',
      '  G90',
      '  G1 Z5 F1200',
      'M623',
      '',
      ';===== prepare print temperature and material ==========',
      'M1002 gcode_claim_action : 24',
      'M400',
      'M211 X0 Y0 Z0 ;turn off soft endstop',
      'M975 S1 ; turn on',
      'G90',
      'G1 X-28.5 F30000',
      'G1 X-48.2 F3000',
      'M620 M ;enable remap',
      'M620 S0A   ; switch material if AMS exist',
      '    M1002 gcode_claim_action : 4',
      '    M400',
      '    M1002 set_filament_type:UNKNOWN',
      `    M109 S${s.nozzleTempC}`,
      `    M104 S${s.nozzleTempC}`,
      '    M400',
      '    T0',
      '    G1 X-48.2 F3000',
      '    M400',
      `    M620.1 E F523.843 T${s.nozzleTempC}`,
      `    M109 S${s.nozzleTempC} ;set nozzle to common flush temp`,
      '    M106 P1 S0',
      '    G92 E0',
      '    G1 E50 F200',
      '    M400',
      '    M1002 set_filament_type:PLA',
      'M621 S0A',
      `M109 S${s.nozzleTempC} H300`,
      'G92 E0',
      'G1 E50 F200 ; lower extrusion speed to avoid clog',
      'M400',
      'M106 P1 S178',
      'G92 E0',
      'G1 E5 F200',
      `M104 S${s.nozzleTempC}`,
      'G92 E0',
      'G1 E-0.5 F300',
      'G1 X-28.5 F30000',
      'G1 X-48.2 F3000',
      'G1 X-28.5 F30000 ;wipe and shake',
      'G1 X-48.2 F3000',
      'G1 X-28.5 F30000 ;wipe and shake',
      'G1 X-48.2 F3000',
      'M400',
      'M106 P1 S0',
      ';===== prepare print temperature and material end =====',
      '',
      ';===== auto extrude cali start =========================',
      'M975 S1',
      'G90',
      'M83',
      'T1000',
      'G1 X-48.2 Y0 Z10 F10000',
      'M400',
      'M1002 set_filament_type:UNKNOWN',
      'M412 S1 ;  ===turn on  filament runout detection===',
      'M400 P10',
      'M620.3 W1; === turn on filament tangle detection===',
      'M400 S2',
      'M1002 set_filament_type:PLA',
      'M1002 judge_flag extrude_cali_flag',
      'M622 J1',
      '    M1002 gcode_claim_action : 8',
      `    M109 S${s.nozzleTempC}`,
      '    G1 E10 F377.08',
      '    M983 F6.28466 A0.3 H0.4; cali dynamic extrusion compensation',
      '    M106 P1 S255',
      '    M400 S5',
      '    G1 X-28.5 F18000',
      '    G1 X-48.2 F3000',
      '    G1 X-28.5 F18000 ;wipe and shake',
      '    G1 X-48.2 F3000',
      '    G1 X-28.5 F12000 ;wipe and shake',
      '    G1 X-48.2 F3000',
      '    M400',
      '    M106 P1 S0',
      '    M1002 judge_last_extrude_cali_success',
      '    M622 J0',
      '        M983 F6.28466 A0.3 H0.4; cali dynamic extrusion compensation',
      '        M106 P1 S255',
      '        M400 S5',
      '        G1 X-28.5 F18000',
      '        G1 X-48.2 F3000',
      '        G1 X-28.5 F18000 ;wipe and shake',
      '        G1 X-48.2 F3000',
      '        G1 X-28.5 F12000 ;wipe and shake',
      '        M400',
      '        M106 P1 S0',
      '    M623',
      '    G1 X-48.2 F3000',
      '    M400',
      '    M984 A0.1 E1 S1 F6.28466 H0.4',
      '    M106 P1 S178',
      '    M400 S7',
      '    G1 X-28.5 F18000',
      '    G1 X-48.2 F3000',
      '    G1 X-28.5 F18000 ;wipe and shake',
      '    G1 X-48.2 F3000',
      '    G1 X-28.5 F12000 ;wipe and shake',
      '    G1 X-48.2 F3000',
      '    M400',
      '    M106 P1 S0',
      'M623 ; end of "draw extrinsic para cali paint"',
      ';===== auto extrude cali end ========================',
      '',
      'M104 S170 ; prepare to wipe nozzle',
      'M106 S255 ; turn on fan',
      '',
      ';===== mech mode fast check start =====================',
      'M1002 gcode_claim_action : 3',
      'G1 X128 Y128 F20000',
      'G1 Z5 F1200',
      'M400 P200',
      'M970.3 Q1 A5 K0 O3',
      'M974 Q1 S2 P0',
      'M970.2 Q1 K1 W58 Z0.1',
      'M974 S2',
      'G1 X128 Y128 F20000',
      'G1 Z5 F1200',
      'M400 P200',
      'M970.3 Q0 A10 K0 O1',
      'M974 Q0 S2 P0',
      'M970.2 Q0 K1 W78 Z0.1',
      'M974 S2',
      'M975 S1',
      'G1 F30000',
      'G1 X0 Y5',
      'G28 X ; re-home XY',
      'G1 Z4 F1200',
      ';===== mech mode fast check end =======================',
      '',
      ';===== wipe nozzle ===============================',
      'M1002 gcode_claim_action : 14',
      'M975 S1',
      'M106 S255 ; turn on fan (G28 has turn off fan)',
      'M211 S; push soft endstop status',
      'M211 X0 Y0 Z0 ;turn off Z axis endstop',
      ';===== remove waste by touching start =====',
      'M104 S170 ; set temp down to heatbed acceptable',
      'M83',
      'G1 E-1 F500',
      'G90',
      'M83',
      'M109 S170',
      'G0 X108 Y-0.5 F30000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X110 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X112 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X114 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X116 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X118 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X120 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X122 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X124 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X126 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X128 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X130 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X132 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X134 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X136 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X138 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X140 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X142 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X144 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X146 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z2 F1200',
      'G1 X148 F10000',
      'G380 S3 Z-5 F1200',
      'G1 Z5 F30000',
      ';===== remove waste by touching end =====',
      'G1 Z10 F1200',
      'G0 X118 Y261 F30000',
      'G1 Z5 F1200',
      `M109 S${wipeTemp}`,
      'G28 Z P0 T300; home z with low precision,permit 300deg temperature',
      'G29.2 S0 ; turn off ABL',
      'M104 S140 ; prepare to abl',
      'G0 Z5 F20000',
      'G0 X128 Y261 F20000  ; move to exposed steel surface',
      'G0 Z-1.01 F1200      ; stop the nozzle',
      'G91',
      'G2 I1 J0 X2 Y0 F2000.1',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G90',
      'G1 Z10 F1200',
      ';===== brush material wipe nozzle =====',
      'G90',
      'G1 Y250 F30000',
      'G1 X55',
      'G1 Z1.300 F1200',
      'G1 Y262.5 F6000',
      'G91',
      'G1 X-35 F30000',
      'G1 Y-0.5',
      'G1 X45',
      'G1 Y-0.5',
      'G1 X-45',
      'G1 Y-0.5',
      'G1 X45',
      'G1 Y-0.5',
      'G1 X-45',
      'G1 Y-0.5',
      'G1 X45',
      'G1 Z5.000 F1200',
      'G90',
      'G1 X30 Y250.000 F30000',
      'G1 Z1.300 F1200',
      'G1 Y262.5 F6000',
      'G91',
      'G1 X35 F30000',
      'G1 Y-0.5',
      'G1 X-45',
      'G1 Y-0.5',
      'G1 X45',
      'G1 Y-0.5',
      'G1 X-45',
      'G1 Y-0.5',
      'G1 X45',
      'G1 Y-0.5',
      'G1 X-45',
      'G1 Z10.000 F1200',
      ';===== brush material wipe nozzle end =====',
      'G90',
      'G1 Y250 F30000',
      'G1 X138',
      'G1 Y261',
      'G0 Z-1.01 F1200      ; stop the nozzle',
      'G91',
      'G2 I1 J0 X2 Y0 F2000.1',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'G2 I1 J0 X2',
      'G2 I-0.75 J0 X-1.5',
      'M109 S140',
      'M106 S255 ; turn on fan (G28 has turn off fan)',
      'M211 R; pop softend status',
      ';===== wipe nozzle end ================================',
      '',
      ';===== bed leveling ==================================',
      'M1002 judge_flag g29_before_print_flag',
      'G90',
      'G1 Z5 F1200',
      'G1 X0 Y0 F30000',
      'G29.2 S1 ; turn on ABL',
      `M190 S${s.bedTempC}; ensure bed temp`,
      'M109 S140',
      'M106 S0 ; turn off fan , too noisy',
      'M622 J1',
      '    M1002 gcode_claim_action : 1',
      `    G29 A1 X${fmt(bbox.minX, 3)} Y${fmt(bbox.minY, 3)} I${fmt(bbox.sizeX, 3)} J${fmt(bbox.sizeY, 3)}`,
      '    M400',
      '    M500 ; save cali data',
      'M623',
      ';===== bed leveling end ================================',
      '',
      ';===== home after wipe mouth============================',
      'M1002 judge_flag g29_before_print_flag',
      'M622 J0',
      '    M1002 gcode_claim_action : 13',
      '    G28',
      'M623',
      ';===== home after wipe mouth end =======================',
      '',
      'G1 X108.000 Y-0.500 F30000',
      'G1 Z0.300 F1200',
      'M400',
      'G2814 Z0.32',
      `M104 S${s.nozzleTempC} ; prepare to print`,
      '',
      ';===== extrude cali test ===============================',
      'M400',
      '    M900 S',
      '    M900 C',
      '    G90',
      '    M83',
      `    M109 S${s.nozzleTempC}`,
      '    G0 X128 E8  F904.991',
      '    G0 X133 E.3742  F1508.32',
      '    G0 X138 E.3742  F6033.27',
      '    G0 X143 E.3742  F1508.32',
      '    G0 X148 E.3742  F6033.27',
      '    G0 X153 E.3742  F1508.32',
      '    G91',
      '    G1 X1 Z-0.300',
      '    G1 X4',
      '    G1 Z1 F1200',
      '    G90',
      '    M400',
      'M900 R',
      'M1002 judge_flag extrude_cali_flag',
      'M622 J1',
      '    G90',
      '    G1 X108.000 Y1.000 F30000',
      '    G91',
      '    G1 Z-0.700 F1200',
      '    G90',
      '    M83',
      '    G0 X128 E10  F904.991',
      '    G0 X133 E.3742  F1508.32',
      '    G0 X138 E.3742  F6033.27',
      '    G0 X143 E.3742  F1508.32',
      '    G0 X148 E.3742  F6033.27',
      '    G0 X153 E.3742  F1508.32',
      '    G91',
      '    G1 X1 Z-0.300',
      '    G1 X4',
      '    G1 Z1 F1200',
      '    G90',
      '    M400',
      'M623',
      `G1 Z${safeClearZ} F1200`,
      '',
      ';========turn off light and wait extrude temperature =============',
      'M1002 gcode_claim_action : 0',
      'M400',
      `;curr_bed_type=${s.bedType}`,
      texturedOffsetLine,
      'M960 S1 P0 ; turn off laser',
      'M960 S2 P0 ; turn off laser',
      'M106 S0 ; turn off fan',
      'M106 P2 S0 ; turn off big fan',
      'M106 P3 S0 ; turn off chamber fan',
      'M975 S1 ; turn on mech mode supression',
      'G90',
      'M83',
      'T1000',
      'M211 X0 Y0 Z0 ;turn off soft endstop',
      'M1007 S1 ; turn on mass estimation',
      'G29.4',
      '; MACHINE_START_GCODE_END',
      '; filament start gcode',
      chamberFanLine,
      ';VT0 H-1',
      'G90',
      'G21',
      'M83 ; use relative distances for extrusion',
      'M981 S1 P20000 ;open spaghetti detector',
    ];
  }

  /**
   * Build authentic Bambu Lab A1 MACHINE_END_GCODE matching Disc_PLA_6m44s.gcode,
   * parameterized by actual maxZ and bridge center Y.
   */
  function buildA1EndGcode(plan) {
    const maxZ = plan.telemetry.actualZMm;
    const safeZLift = Math.min(A1_BED.heightMm, maxZ + 2.0);
    const centerY = clamp((plan.bridgeBbox.minY + plan.bridgeBbox.maxY) * 0.5, 10, A1_BED.depthMm - 10);
    const parkZ1 = (maxZ + 100.0) < 256.0 ? (maxZ + 100.0) : 256.0;
    const parkZ2 = (maxZ + 100.0) < 256.0 ? (maxZ + 98.0) : 256.0;

    return [
      '; close powerlost recovery',
      'M1003 S0',
      'M106 S0',
      'M981 S0 P20000 ; close spaghetti detector',
      '; FEATURE: Custom',
      '; MACHINE_END_GCODE_START',
      '; filament end gcode',
      'G392 S0 ;turn off nozzle clog detect',
      'M400 ; wait for buffer to clear',
      'G92 E0 ; zero the extruder',
      'G90',
      `G1 Z${fmt(safeZLift, 2)} F900 ; clear finished bridge`,
      `G1 X0 Y${fmt(centerY, 1)} F18000 ; move to safe pos`,
      'G1 X-13.0 F3000 ; move to safe pos',
      'M140 S0 ; turn off bed',
      'M106 S0 ; turn off fan',
      'M106 P2 S0 ; turn off remote part cooling fan',
      'M106 P3 S0 ; turn off chamber cooling fan',
      '; pull back filament to AMS',
      'M620 S255',
      'G1 X267 F15000',
      'T255',
      'G1 X-28.5 F18000',
      'G1 X-48.2 F3000',
      'G1 X-28.5 F18000',
      'G1 X-48.2 F3000',
      'M621 S255',
      'M104 S0 ; turn off hotend',
      'M400 ; wait all motion done',
      'M17 S',
      'M17 Z0.4 ; lower z motor current to reduce impact if there is something in the bottom',
      `    G1 Z${fmt(parkZ1, 1)} F600`,
      `    G1 Z${fmt(parkZ2, 1)}`,
      'M400 P100',
      'M17 R ; restore z current',
      'G90',
      'G1 X-48 Y180 F3600',
      'M220 S100  ; Reset feedrate magnitude',
      'M201.2 K1.0 ; Reset acc magnitude',
      'M73.2   R1.0 ;Reset left time magnitude',
      'M1002 set_gcode_claim_speed_level : 0',
      ';=====printer finish  sound=========',
      'M17',
      'M400 S1',
      'M1006 S1',
      'M1006 A0 B20 L100 C37 D20 M40 E42 F20 N60',
      'M1006 A0 B10 L100 C44 D10 M60 E44 F10 N60',
      'M1006 A0 B10 L100 C46 D10 M80 E46 F10 N80',
      'M1006 A44 B20 L100 C39 D20 M60 E48 F20 N60',
      'M1006 A0 B10 L100 C44 D10 M60 E44 F10 N60',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N60',
      'M1006 A0 B10 L100 C39 D10 M60 E39 F10 N60',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N60',
      'M1006 A0 B10 L100 C44 D10 M60 E44 F10 N60',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N60',
      'M1006 A0 B10 L100 C39 D10 M60 E39 F10 N60',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10 N60',
      'M1006 A0 B10 L100 C48 D10 M60 E44 F10 N80',
      'M1006 A0 B10 L100 C0 D10 M60 E0 F10  N80',
      'M1006 A44 B20 L100 C49 D20 M80 E41 F20 N80',
      'M1006 A0 B20 L100 C0 D20 M60 E0 F20 N80',
      'M1006 A0 B20 L100 C37 D20 M30 E37 F20 N60',
      'M1006 W',
      ';=====printer finish  sound=========',
      'M400',
      'M18 X Y Z',
      'M73 P100 R0',
      '; EXECUTABLE_BLOCK_END',
    ];
  }

  /**
   * Evaluate exact nozzle height Z(layerIdx, s) with a gradual S-curve layer transition
   * that starts BEFORE the seam/starting point P0 (dPre) and completes gradually AFTER P0 (dPost),
   * so the nozzle clears the previous layer's bead at P0 instead of dragging through it!
   *
   * - layerIdx = 0 (Layer 1): flat at 1*lh on the bed for s in [0, L - dPre], then smoothly
   *   ramps up over [L - dPre, L] so it arrives at P0 already ~58% lifted above Layer 1!
   * - layerIdx = 1 .. N-2: continuous transition across P0 with identical vertical spacing
   *   (Z_k - Z_{k-1} = 1.00 * lh everywhere for k >= 2, and >= 0.57 * lh right over P0 on Layer 2).
   * - layerIdx = N-1 (Final Layer): smoothly levels off to a flat top at N * lh.
   */
  function evalLayerZ(layerIdx, s, numLayers, L, lh, zMode) {
    if (numLayers <= 1) return lh;
    const dPre = Math.min(22.0, L * 0.14);
    const dPost = Math.min(18.0, L * 0.12);
    const rampW = Math.max(1e-4, dPre + dPost);
    const f0 = smoothstep(dPre / rampW); // ~0.575 at P0 -> +0.23 mm clearance for Lh=0.40 mm

    if (layerIdx === 0) {
      if (s <= L - dPre) return lh;
      const t = (s - (L - dPre)) / rampW;
      return (1.0 + smoothstep(t)) * lh;
    }

    // Periodic smooth ramp gRamp(s) going from f0 at s=0 to (1 + f0) at s=L
    let gRamp;
    if (s < dPost) {
      gRamp = smoothstep((dPre + s) / rampW);
    } else if (s <= L - dPre) {
      gRamp = 1.0;
    } else {
      gRamp = 1.0 + smoothstep((s - (L - dPre)) / rampW);
    }

    // In 'spiral' mode, blend 30% continuous linear helix + 70% pre/post seam ramp
    // so Z climbs continuously all loop AND still clears P0 cleanly by f0*lh!
    let gVal = gRamp;
    if (zMode === 'spiral') {
      const alpha = 0.30;
      const gHelix = f0 + (s / L);
      gVal = (1.0 - alpha) * gRamp + alpha * gHelix;
    }

    const rawZ = (layerIdx + gVal) * lh;
    if (layerIdx === numLayers - 1) {
      return Math.min(numLayers * lh, rawZ);
    }
    return rawZ;
  }

  /**
   * Generate complete Bambu Lab A1 FullControl G-code string + plan metadata.
   */
  function generateA1Gcode(path, state, opts) {
    const plan = buildScaledLoopAndApproach(path, state, opts);
    const s = plan.settings;
    const t = plan.telemetry;
    const lh = s.layerHeightMm;
    const lwStr = fmtTrim(t.lwPrintMm, 3);
    const lhStr = fmtTrim(lh, 3);
    const firstFeed = Math.round(s.firstLayerSpeedMmS * 60);
    const printFeed = Math.round(s.printSpeedMmS * 60);
    const fanPwm = Math.round((s.fanPct / 100) * 255);

    const bodyLines = [];
    let actualTotalE = 0;

    const startPt = plan.approachPts.length > 0 ? plan.approachPts[0] : plan.loopPts[0];
    const safeClearZ = lh + 2.0;
    const L = plan.loopLengthMm;

    // --- LAYER 1 (Flat on bed, optional approach priming path + bridge loop with pre-start ramp into Layer 2) ---
    bodyLines.push('; CHANGE_LAYER');
    bodyLines.push(`; Z_HEIGHT: ${lhStr}`);
    bodyLines.push(`; LAYER_HEIGHT: ${lhStr}`);
    bodyLines.push(`; layer num/total_layer_count: 1/${t.numLayers}`);
    bodyLines.push('M73 L1');
    bodyLines.push('M991 S0 P0 ;notify layer change');
    bodyLines.push('M106 S0 ; part cooling fan off for Layer 1 adhesion');
    bodyLines.push('; OBJECT_ID: 1');
    bodyLines.push('G1 E-0.6 F1800 ; pre-travel anti-ooze from calibration line');
    bodyLines.push('M204 S6000');
    bodyLines.push(`G1 Z${fmt(safeClearZ, 2)} F1200`);
    bodyLines.push(`G1 X${fmt(startPt.x, 3)} Y${fmt(startPt.y, 3)} F18000 ; travel to start`);
    bodyLines.push(`G1 Z${fmt(lh, 3)} F1200`);
    bodyLines.push('G1 E0.6 F600 ; restore pressure before continuous extrusion (zero retractions from here on)');

    // 1A. Optional first-layer exterior approach priming path (snip off after printing)
    if (plan.approachPts.length >= 2) {
      bodyLines.push('; FEATURE: Skirt');
      bodyLines.push(`; LINE_WIDTH: ${lwStr}`);
      bodyLines.push('; FullControl pressure-priming approach path (snip off after print)');
      bodyLines.push('M204 S500');
      bodyLines.push(`G1 F${firstFeed}`);
      for (let i = 1; i < plan.approachPts.length; i++) {
        const a = plan.approachPts[i - 1];
        const b = plan.approachPts[i];
        const ds = Math.hypot(b.x - a.x, b.y - a.y);
        if (ds < 1e-5) continue;
        const dE = ds * t.ePerMm;
        actualTotalE += dE;
        bodyLines.push(`G1 X${fmt(b.x, 3)} Y${fmt(b.y, 3)} E${fmt(dE, 5)}`);
      }
    }

    // 1B. Layer 1 bridge loop (flat at Z = lh, then begins gradual pre-start Z ramp before P0)
    bodyLines.push('; FEATURE: Outer wall');
    bodyLines.push(`; LINE_WIDTH: ${lwStr}`);
    bodyLines.push('M204 S500');
    bodyLines.push(`G1 F${firstFeed}`);
    let lastEmittedZ = lh;
    for (let i = 1; i < plan.loopPts.length; i++) {
      const a = plan.loopPts[i - 1];
      const b = plan.loopPts[i];
      const ds = Math.hypot(b.x - a.x, b.y - a.y);
      if (ds < 1e-5) continue;
      const zA = evalLayerZ(0, plan.cumS[i - 1], t.numLayers, L, lh, s.zMode);
      const zB = evalLayerZ(0, plan.cumS[i], t.numLayers, L, lh, s.zMode);
      // Local vertical height above bed (Z_prev = 0) so the gentle pre-ramp stays bonded solidly to the bed
      const hSeg = clamp(0.5 * (zA + zB), 0.25 * lh, 1.8 * lh);
      const segArea = computeStadiumArea(t.lwPrintMm, hSeg);
      const dE = ds * (segArea / FILAMENT_AREA_MM2) * s.flowRatio;
      actualTotalE += dE;

      if (Math.abs(zB - lastEmittedZ) > 1e-4) {
        bodyLines.push(`G1 X${fmt(b.x, 3)} Y${fmt(b.y, 3)} Z${fmt(zB, 3)} E${fmt(dE, 5)}`);
        lastEmittedZ = zB;
      } else {
        bodyLines.push(`G1 X${fmt(b.x, 3)} Y${fmt(b.y, 3)} E${fmt(dE, 5)}`);
      }
    }

    // --- LAYERS 2 .. N (Continuous single-path extrusion, gradual pre/post seam ramp, ZERO retractions!) ---
    let elapsedModelSec = t.firstLayerTimeSec;

    for (let layerIdx = 1; layerIdx < t.numLayers; layerIdx++) {
      const layerNum = layerIdx + 1;
      const zNominal = layerNum * lh;
      const pct = Math.min(99, Math.max(5, Math.round(((A1_BED.startupTimeSec + elapsedModelSec) / t.totalEstimatedTimeSec) * 100)));
      const remMin = Math.max(0, Math.round((t.modelPrintTimeSec - elapsedModelSec) / 60));

      bodyLines.push('; CHANGE_LAYER');
      bodyLines.push(`; Z_HEIGHT: ${fmtTrim(zNominal, 3)}`);
      bodyLines.push(`; LAYER_HEIGHT: ${lhStr}`);
      bodyLines.push(`; layer num/total_layer_count: ${layerNum}/${t.numLayers}`);
      bodyLines.push(`M73 L${layerNum}`);
      bodyLines.push(`M73 P${pct} R${remMin}`);
      bodyLines.push(`M991 S0 P${layerIdx} ;notify layer change`);

      if (layerIdx === 1) {
        bodyLines.push(`M106 S${fanPwm} ; part cooling fan ${s.fanPct}%`);
        bodyLines.push('; open powerlost recovery');
        bodyLines.push('M1003 S1');
        bodyLines.push('M204 S1000');
        bodyLines.push(`G1 F${printFeed}`);
      }

      bodyLines.push('; FEATURE: Outer wall');
      bodyLines.push(`; LINE_WIDTH: ${lwStr}`);

      for (let i = 1; i < plan.loopPts.length; i++) {
        const a = plan.loopPts[i - 1];
        const b = plan.loopPts[i];
        const ds = Math.hypot(b.x - a.x, b.y - a.y);
        if (ds < 1e-5) continue;
        const sA = plan.cumS[i - 1];
        const sB = plan.cumS[i];
        const zA = evalLayerZ(layerIdx, sA, t.numLayers, L, lh, s.zMode);
        const zB = evalLayerZ(layerIdx, sB, t.numLayers, L, lh, s.zMode);
        const zPrevA = evalLayerZ(layerIdx - 1, sA, t.numLayers, L, lh, s.zMode);
        const zPrevB = evalLayerZ(layerIdx - 1, sB, t.numLayers, L, lh, s.zMode);

        // Exact local vertical bead height above the previous layer (prevents over-extrusion & drag!)
        const hSeg = clamp(0.5 * ((zA - zPrevA) + (zB - zPrevB)), 0.25 * lh, 1.8 * lh);
        const segArea = computeStadiumArea(t.lwPrintMm, hSeg);
        const dE = ds * (segArea / FILAMENT_AREA_MM2) * s.flowRatio;
        actualTotalE += dE;

        if (Math.abs(zB - lastEmittedZ) > 1e-4) {
          bodyLines.push(`G1 X${fmt(b.x, 3)} Y${fmt(b.y, 3)} Z${fmt(zB, 3)} E${fmt(dE, 5)}`);
          lastEmittedZ = zB;
        } else {
          bodyLines.push(`G1 X${fmt(b.x, 3)} Y${fmt(b.y, 3)} E${fmt(dE, 5)}`);
        }
      }

      elapsedModelSec += L / s.printSpeedMmS;
    }

    // Update telemetry totals from exact summed relative E
    t.totalFilamentMm = actualTotalE;
    t.totalVolCm3 = (actualTotalE * FILAMENT_AREA_MM2) / 1000.0;
    t.totalWeightG = t.totalVolCm3 * A1_BED.filamentDensityGCm3;

    // Post-print clean finish retract (only AFTER all bridge layers are 100% done)
    bodyLines.push('; Bridge extrusion complete — clean end lift');
    bodyLines.push('G1 E-1.0 F1800');
    bodyLines.push(`G1 Z${fmt(Math.min(A1_BED.heightMm, t.actualZMm + 2.0), 2)} F1200`);

    const headerLines = [
      '; HEADER_BLOCK_START',
      '; BambuStudio 02.09.01.70',
      `; Generated by TPAC Bridge Sidequest (FullControl Single-Line A1 Exporter)`,
      `; Scale: ${(t.scale * 100).toFixed(2)}% (1:${t.scaleDenom.toFixed(2)}) | Print Lw=${fmt(t.lwPrintMm, 2)} mm, Lh=${fmt(lh, 2)} mm, Speed=${fmt(s.printSpeedMmS, 1)} mm/s`,
      `; Z-Mode: ${s.zMode === 'spiral' ? 'Continuous Spiral Z (Gradual Seam Transition, No Retract)' : 'Planar Layers (Gradual Seam Transition, No Retract)'} | Approach Prime: ${fmt(t.approachLengthMm, 1)} mm`,
      `; model printing time: ${formatDuration(t.modelPrintTimeSec)}; total estimated time: ${formatDuration(t.totalEstimatedTimeSec)}`,
      `; total layer number: ${t.numLayers}`,
      `; total filament length [mm] : ${fmt(t.totalFilamentMm, 2)}`,
      `; total filament volume [cm^3] : ${fmt(t.totalVolCm3, 2)}`,
      `; total filament weight [g] : ${fmt(t.totalWeightG, 2)}`,
      `; filament_density: ${A1_BED.filamentDensityGCm3}`,
      `; filament_diameter: ${A1_BED.filamentDiameterMm}`,
      `; max_z_height: ${fmt(t.actualZMm, 2)}`,
      '; filament: 1',
      '; support_material_on_wipe_tower: 0',
      '; HEADER_BLOCK_END',
      '',
      '; CONFIG_BLOCK_START',
      `; curr_bed_type = ${s.bedType}`,
      '; default_filament_profile = "Bambu PLA Basic @BBL A1"',
      '; default_print_profile = 0.20mm Standard @BBL A1',
      '; extruder_nozzle_diameter = 0.4',
      `; filament_density = ${A1_BED.filamentDensityGCm3}`,
      `; filament_diameter = ${A1_BED.filamentDiameterMm}`,
      `; filament_flow_ratio = ${fmt(s.flowRatio, 2)}`,
      '; filament_type = PLA',
      '; gcode_flavor = marlin',
      `; initial_layer_line_width = ${lwStr}`,
      `; initial_layer_print_height = ${lhStr}`,
      `; initial_layer_speed = ${fmtTrim(s.firstLayerSpeedMmS, 1)}`,
      `; layer_height = ${lhStr}`,
      `; line_width = ${lwStr}`,
      '; nozzle_diameter = 0.4',
      `; nozzle_temperature = ${s.nozzleTempC}`,
      `; nozzle_temperature_initial_layer = ${s.nozzleTempC}`,
      `; outer_wall_line_width = ${lwStr}`,
      `; outer_wall_speed = ${fmtTrim(s.printSpeedMmS, 1)}`,
      '; print_compatible_printers = "Bambu Lab A1 0.4 nozzle"',
      '; printable_area = 0x0,256x0,256x256,0x256',
      '; printable_height = 256',
      '; printer_model = Bambu Lab A1',
      '; printer_settings_id = Bambu Lab A1 0.4 nozzle',
      '; printer_structure = i3',
      '; printer_technology = FFF',
      '; printer_variant = 0.4',
      `; spiral_mode = ${s.zMode === 'spiral' ? 1 : 0}`,
      `; textured_plate_temp = ${s.bedTempC}`,
      `; textured_plate_temp_initial_layer = ${s.bedTempC}`,
      '; use_relative_e_distances = 1',
      '; wall_loops = 1',
      '; CONFIG_BLOCK_END',
      '',
    ];

    const startLines = buildA1StartGcode(plan);
    const endLines = buildA1EndGcode(plan);
    const gcode = headerLines.concat(startLines, bodyLines, endLines).join('\n') + '\n';

    return { gcode, plan };
  }

  // =========================================================================
  // PURE-JS RFC 1321 MD5 (for Bambu Studio .gcode.3mf Metadata/plate_1.gcode.md5)
  // =========================================================================

  function md5HexUpper(inputBytes) {
    const bytes = (inputBytes instanceof Uint8Array) ? inputBytes : E.encodeUtf8 ? E.encodeUtf8(String(inputBytes)) : new TextEncoder().encode(String(inputBytes));
    const len = bytes.length;
    const bitLenLo = (len << 3) >>> 0;
    const bitLenHi = (len >>> 29) >>> 0;
    const padLen = ((56 - ((len + 1) % 64)) + 64) % 64;
    const buf = new Uint8Array(len + 1 + padLen + 8);
    buf.set(bytes, 0);
    buf[len] = 0x80;
    const dv = new DataView(buf.buffer);
    dv.setUint32(buf.length - 8, bitLenLo, true);
    dv.setUint32(buf.length - 4, bitLenHi, true);

    const S = [
      7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22,
      5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20, 5,  9, 14, 20,
      4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23,
      6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    ];
    const K = new Uint32Array(64);
    for (let i = 0; i < 64; i++) {
      K[i] = Math.floor(Math.abs(Math.sin(i + 1)) * 0x100000000) >>> 0;
    }

    let a0 = 0x67452301;
    let b0 = 0xefcdab89;
    let c0 = 0x98badcfe;
    let d0 = 0x10325476;
    const M = new Uint32Array(16);

    for (let offset = 0; offset < buf.length; offset += 64) {
      for (let j = 0; j < 16; j++) M[j] = dv.getUint32(offset + j * 4, true);
      let A = a0, B = b0, C = c0, D = d0;
      for (let i = 0; i < 64; i++) {
        let F, g;
        if (i < 16) { F = (B & C) | (~B & D); g = i; }
        else if (i < 32) { F = (D & B) | (~D & C); g = (5 * i + 1) % 16; }
        else if (i < 48) { F = B ^ C ^ D; g = (3 * i + 5) % 16; }
        else { F = C ^ (B | ~D); g = (7 * i) % 16; }
        F = (F + A + K[i] + M[g]) >>> 0;
        A = D;
        D = C;
        C = B;
        const s = S[i];
        B = (B + ((F << s) | (F >>> (32 - s)))) >>> 0;
      }
      a0 = (a0 + A) >>> 0;
      b0 = (b0 + B) >>> 0;
      c0 = (c0 + C) >>> 0;
      d0 = (d0 + D) >>> 0;
    }

    const out = new Uint8Array(16);
    const outDv = new DataView(out.buffer);
    outDv.setUint32(0, a0, true);
    outDv.setUint32(4, b0, true);
    outDv.setUint32(8, c0, true);
    outDv.setUint32(12, d0, true);

    let hex = '';
    for (let i = 0; i < 16; i++) {
      hex += out[i].toString(16).padStart(2, '0');
    }
    return hex.toUpperCase();
  }

  /**
   * Minimal 1x1 transparent PNG fallback for headless/Node environments where Canvas isn't present.
   */
  const FALLBACK_PNG_BYTES = new Uint8Array([
    137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82,
    0, 0, 0, 1, 0, 0, 0, 1, 8, 6, 0, 0, 0, 31, 21, 196, 137,
    0, 0, 0, 11, 73, 68, 65, 84, 120, 156, 99, 96, 0, 2, 0, 0, 5, 0, 1,
    122, 94, 171, 63, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130,
  ]);

  /**
   * Render a crisp 256x256 top-down Bambu Lab A1 build plate preview onto a 2D canvas context.
   * Used both for the live dropdown mini-preview AND for the .gcode.3mf thumbnail PNG!
   */
  function drawBedPreview(ctx, widthPx, heightPx, plan) {
    ctx.save();
    ctx.clearRect(0, 0, widthPx, heightPx);

    const pad = 10;
    const plateSide = Math.min(widthPx - 2 * pad, heightPx - 2 * pad);
    const ox = (widthPx - plateSide) * 0.5;
    const oy = (heightPx - plateSide) * 0.5;
    const pxPerMm = plateSide / A1_BED.widthMm;

    const toPx = (xMm, yMm) => ({
      x: ox + xMm * pxPerMm,
      y: oy + plateSide - yMm * pxPerMm,
    });

    // Dark build plate background
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, widthPx, heightPx);
    ctx.fillStyle = '#182230';
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 1.2;
    ctx.fillRect(ox, oy, plateSide, plateSide);
    ctx.strokeRect(ox, oy, plateSide, plateSide);

    // 32 mm grid lines (8x8 squares across 256x256 A1 bed)
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.12)';
    ctx.lineWidth = 0.75;
    ctx.beginPath();
    for (let g = 32; g < A1_BED.widthMm; g += 32) {
      const pV = toPx(g, 0);
      ctx.moveTo(pV.x, oy);
      ctx.lineTo(pV.x, oy + plateSide);
      const pH = toPx(0, g);
      ctx.moveTo(ox, pH.y);
      ctx.lineTo(ox + plateSide, pH.y);
    }
    ctx.stroke();

    // Front A1 extrude calibration line indicator (X=108..153, Y=1)
    const calA = toPx(108, 2);
    const calB = toPx(153, 2);
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.45)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(calA.x, calA.y);
    ctx.lineTo(calB.x, calB.y);
    ctx.stroke();

    if (plan && plan.loopPts && plan.loopPts.length >= 3) {
      const lwPx = Math.max(1.5, plan.telemetry.lwPrintMm * pxPerMm);

      // Draw bridge thick bead path
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.strokeStyle = plan.telemetry.fitsBed ? 'rgba(56, 189, 248, 0.85)' : 'rgba(239, 68, 68, 0.85)';
      ctx.lineWidth = lwPx;
      ctx.beginPath();
      for (let i = 0; i < plan.loopPts.length; i++) {
        const pt = toPx(plan.loopPts[i].x, plan.loopPts[i].y);
        if (i === 0) ctx.moveTo(pt.x, pt.y);
        else ctx.lineTo(pt.x, pt.y);
      }
      ctx.stroke();

      // Subtle bright centerline
      ctx.strokeStyle = '#e0f2fe';
      ctx.lineWidth = 0.75;
      ctx.stroke();

      // Draw approach priming path in amber/orange (snip off)
      if (plan.approachPts && plan.approachPts.length >= 2) {
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = Math.max(1.5, lwPx * 0.9);
        ctx.beginPath();
        for (let i = 0; i < plan.approachPts.length; i++) {
          const pt = toPx(plan.approachPts[i].x, plan.approachPts[i].y);
          if (i === 0) ctx.moveTo(pt.x, pt.y);
          else ctx.lineTo(pt.x, pt.y);
        }
        ctx.stroke();

        // Start dot (green)
        const sPt = toPx(plan.approachPts[0].x, plan.approachPts[0].y);
        ctx.fillStyle = '#22c55e';
        ctx.beginPath();
        ctx.arc(sPt.x, sPt.y, 2.8, 0, Math.PI * 2);
        ctx.fill();
      }

      // Seam / entry point P0 dot (white ring)
      const p0Px = toPx(plan.loopPts[0].x, plan.loopPts[0].y);
      ctx.fillStyle = '#ffffff';
      ctx.beginPath();
      ctx.arc(p0Px.x, p0Px.y, 2.2, 0, Math.PI * 2);
      ctx.fill();
    }

    // Corner label
    ctx.fillStyle = 'rgba(148, 163, 184, 0.75)';
    ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillText('A1 256×256', ox + 4, oy + 12);
    ctx.fillText('FRONT', ox + plateSide - 35, oy + plateSide - 4);

    ctx.restore();
  }

  function renderThumbnailPngBytes(plan, sizePx) {
    if (typeof document === 'undefined' || !document.createElement) {
      return FALLBACK_PNG_BYTES;
    }
    try {
      const c = document.createElement('canvas');
      c.width = sizePx;
      c.height = sizePx;
      const ctx = c.getContext('2d');
      drawBedPreview(ctx, sizePx, sizePx, plan);
      const dataUrl = c.toDataURL('image/png');
      return E.dataUrlToUint8Array(dataUrl);
    } catch (err) {
      return FALLBACK_PNG_BYTES;
    }
  }

  /**
   * Package the generated A1 G-code as a Bambu Studio / Bambu Lab A1 .gcode.3mf ZIP archive,
   * mirroring the exact structure of Disc.gcode.3mf (printer_model_id=N2S, plate_1.gcode, MD5,
   * plate_1.json, slice_info.config, model_settings.config, thumbnails).
   */
  function generateA1Gcode3MF(path, state, opts) {
    const options = opts || {};
    const { gcode, plan } = generateA1Gcode(path, state, options);
    const t = plan.telemetry;
    const s = plan.settings;
    const bbox = plan.firstLayerBbox;
    const partName = (options.name || 'LFAM_Bridge_A1').replace(/[<>&"']/g, '_');

    const gcodeBytes = typeof TextEncoder !== 'undefined'
      ? new TextEncoder().encode(gcode)
      : new Uint8Array(Buffer.from(gcode, 'utf8'));
    const md5 = md5HexUpper(gcodeBytes);
    const dateIso = new Date().toISOString().slice(0, 10);
    const bedTypeKey = s.bedType === 'Textured PEI Plate' ? 'textured_plate' : 'hot_plate';
    const bboxArr = [bbox.minX, bbox.minY, bbox.maxX, bbox.maxY];

    const contentTypesXml = [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">',
      ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>',
      ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>',
      ' <Default Extension="png" ContentType="image/png"/>',
      ' <Default Extension="gcode" ContentType="text/x.gcode"/>',
      '</Types>',
      '',
    ].join('\n');

    const relsXml = [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
      ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>',
      ' <Relationship Target="/Metadata/plate_1.png" Id="rel-2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/thumbnail"/>',
      ' <Relationship Target="/Metadata/plate_1.png" Id="rel-4" Type="http://schemas.bambulab.com/package/2021/cover-thumbnail-middle"/>',
      ' <Relationship Target="/Metadata/plate_1_small.png" Id="rel-5" Type="http://schemas.bambulab.com/package/2021/cover-thumbnail-small"/>',
      '</Relationships>',
      '',
    ].join('\n');

    const modelRelsXml = [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">',
      ' <Relationship Target="/Metadata/plate_1.gcode" Id="rel-1" Type="http://schemas.bambulab.com/package/2021/gcode"/>',
      '</Relationships>',
      '',
    ].join('\n');

    const model3dXml = [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">',
      ' <metadata name="Application">BambuStudio-02.09.01.70</metadata>',
      ' <metadata name="BambuStudio:3mfVersion">1</metadata>',
      ` <metadata name="CreationDate">${dateIso}</metadata>`,
      ` <metadata name="ModificationDate">${dateIso}</metadata>`,
      ` <metadata name="Title">${partName}</metadata>`,
      ' <resources>',
      ' </resources>',
      ' <build/>',
      '</model>',
      '',
    ].join('\n');

    const modelSettingsXml = [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<config>',
      '  <plate>',
      '    <metadata key="plater_id" value="1"/>',
      '    <metadata key="plater_name" value=""/>',
      '    <metadata key="locked" value="false"/>',
      '    <metadata key="filament_map_mode" value="Auto For Flush"/>',
      '    <metadata key="filament_maps" value="1 1 1 1 1"/>',
      '    <metadata key="filament_volume_maps" value="0 0 0 0 0"/>',
      '    <metadata key="gcode_file" value="Metadata/plate_1.gcode"/>',
      '    <metadata key="thumbnail_file" value="Metadata/plate_1.png"/>',
      '    <metadata key="thumbnail_no_light_file" value="Metadata/plate_no_light_1.png"/>',
      '    <metadata key="top_file" value="Metadata/top_1.png"/>',
      '    <metadata key="pick_file" value="Metadata/pick_1.png"/>',
      '    <metadata key="pattern_bbox_file" value="Metadata/plate_1.json"/>',
      '  </plate>',
      '</config>',
      '',
    ].join('\n');

    const sliceInfoXml = [
      '<?xml version="1.0" encoding="UTF-8"?>',
      '<config>',
      '  <header>',
      '    <header_item key="X-BBL-Client-Type" value="slicer"/>',
      '    <header_item key="X-BBL-Client-Version" value="02.09.01.70"/>',
      '  </header>',
      '  <plate>',
      '    <metadata key="index" value="1"/>',
      '    <metadata key="extruder_type" value="0"/>',
      '    <metadata key="nozzle_volume_type" value="0"/>',
      '    <metadata key="printer_model_id" value="N2S"/>',
      '    <metadata key="nozzle_diameters" value="0.4"/>',
      '    <metadata key="timelapse_type" value="0"/>',
      `    <metadata key="prediction" value="${Math.round(t.totalEstimatedTimeSec)}"/>`,
      `    <metadata key="weight" value="${fmt(t.totalWeightG, 2)}"/>`,
      '    <metadata key="pause_count" value="0"/>',
      `    <metadata key="first_layer_time" value="${fmt(t.firstLayerTimeSec, 4)}"/>`,
      '    <metadata key="outside" value="false"/>',
      '    <metadata key="support_used" value="false"/>',
      '    <metadata key="label_object_enabled" value="false"/>',
      '    <metadata key="support_material_on_wipe_tower" value="false"/>',
      '    <metadata key="enable_filament_dynamic_map" value="false"/>',
      '    <metadata key="has_filament_switcher" value="false"/>',
      '    <metadata key="multi_nozzle_diameter_mode" value="0"/>',
      '    <metadata key="filament_maps" value="1 1 1 1 1"/>',
      '    <metadata key="limit_filament_maps" value="0 0 0 0 0"/>',
      `    <object identify_id="1" name="${partName}" skipped="false" />`,
      `    <filament id="1" tray_info_idx="GFA00" type="PLA" color="#38BDF8" used_m="${fmt(t.totalFilamentMm / 1000, 2)}" used_g="${fmt(t.totalWeightG, 2)}" group_id="0" nozzle_diameter="0.40" volume_type="Standard" used_for_object="true" used_for_support="false" directly_used="true" total_load_time="25.00" total_unload_time="0.00"/>`,
      '    <nozzle id="0" extruder_id="1" nozzle_diameter="0.4" volume_type="Standard"/>',
      '    <layer_filament_lists>',
      `      <layer_filament_list filament_list="0" layer_ranges="0 ${Math.max(0, t.numLayers - 1)}" />`,
      '    </layer_filament_lists>',
      '  </plate>',
      '</config>',
      '',
    ].join('\n');

    const plateJson = JSON.stringify({
      bbox_all: bboxArr,
      bbox_objects: [{
        area: Number((t.scaledSpanMm * t.scaledHeightMm).toFixed(2)),
        bbox: bboxArr,
        id: 1,
        layer_height: s.layerHeightMm,
        name: partName,
      }],
      bed_type: bedTypeKey,
      filament_colors: ['#38BDF8'],
      filament_ids: [0],
      first_extruder: 0,
      first_layer_time: Number(t.firstLayerTimeSec.toFixed(4)),
      is_seq_print: false,
      nozzle_diameter: 0.4,
      version: 2,
    });

    const filamentSeqJson = JSON.stringify({
      plate_1: {
        nozzle_sequence: [0],
        optimal_assignment: [0, 0, 0, 0, 0],
        sequence: [1],
      },
    });

    const cutInfoXml = [
      '<?xml version="1.0" encoding="utf-8"?>',
      '<objects>',
      ' <object id="1">',
      '  <cut_id id="0" check_sum="1" connectors_cnt="0"/>',
      ' </object>',
      '</objects>',
      '',
    ].join('\n');

    const thumbBig = renderThumbnailPngBytes(plan, 256);
    const thumbSmall = renderThumbnailPngBytes(plan, 128);

    const entries = [
      { name: '[Content_Types].xml', data: contentTypesXml },
      { name: '_rels/.rels', data: relsXml },
      { name: '3D/3dmodel.model', data: model3dXml },
      { name: 'Metadata/plate_1.gcode', data: gcodeBytes },
      { name: 'Metadata/plate_1.gcode.md5', data: md5 },
      { name: 'Metadata/plate_1.json', data: plateJson },
      { name: 'Metadata/slice_info.config', data: sliceInfoXml },
      { name: 'Metadata/model_settings.config', data: modelSettingsXml },
      { name: 'Metadata/_rels/model_settings.config.rels', data: modelRelsXml },
      { name: 'Metadata/filament_sequence.json', data: filamentSeqJson },
      { name: 'Metadata/cut_information.xml', data: cutInfoXml },
      { name: 'Metadata/plate_1.png', data: thumbBig },
      { name: 'Metadata/plate_1_small.png', data: thumbSmall },
      { name: 'Metadata/plate_no_light_1.png', data: thumbBig },
      { name: 'Metadata/top_1.png', data: thumbBig },
      { name: 'Metadata/pick_1.png', data: thumbSmall },
    ];

    const bytes = E.buildZipBytes(entries);
    return { bytes, gcode, md5, plan };
  }

  const exportsObj = {
    A1_BED,
    DEFAULT_A1_SETTINGS,
    computeStadiumArea,
    measurePathBounds,
    computeRecommendedScale,
    buildScaledLoopAndApproach,
    evalLayerZ,
    generateA1Gcode,
    generateA1Gcode3MF,
    drawBedPreview,
    md5HexUpper,
    formatDuration,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.GcodeA1 = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
