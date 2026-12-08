/**
 * CAD & Engineering Exporters for LFAM Bridge Designer:
 * 1. 3D Solid STEP (.step, ISO-10303-21 AP214 MANIFOLD_SOLID_BREP, watertight extruded solid)
 * 2. 2D Centerline DXF (.dxf, exact LINE + ARC entities for TPAC SolidWorks hand-in)
 * 3. 2D Solid Outline DXF (.dxf, merged outer + hole contours for direct CAD extrude)
 * 4. 2D SVG (.svg, exact 1:1 mm units with separate layers)
 * 5. Printing Settings CSV (.csv, matching TPAC Settings For Printing Hand-in.xlsx)
 * 6. Project JSON (.json)
 */
(function (root) {
  'use strict';

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  const BU = (typeof module !== 'undefined' && module.exports)
    ? require('./booleanUnion.js')
    : root.BridgeCAD.BooleanUnion;

  function fmt(num, dec) {
    const v = Math.abs(num) < 1e-9 ? 0 : num;
    return v.toFixed(dec !== undefined ? dec : 6);
  }

  // =========================================================================
  // 1. ISO-10303-21 AP214 3D SOLID STEP EXPORTER (MANIFOLD_SOLID_BREP)
  // =========================================================================

  /**
   * Generate a 100% standards-compliant ISO-10303-21 AP214 STEP file for the
   * 2.5D mid-plane extruded solid bridge (symmetric from z = -thicknessMm/2 to z = +thicknessMm/2,
   * so the Front Plane z = 0 sits directly in the middle).
   */
  function exportSTEP(path, lw, thicknessMm, opts) {
    const options = opts || {};
    const partName = (options.name || 'LFAM_Bridge').replace(/[^A-Za-z0-9_\-]/g, '_');
    const H = Math.max(0.5, thicknessMm || 50.0);
    const zMin = -H * 0.5;
    const zMax =  H * 0.5;

    const union = options.union || BU.computeSolidUnion(path, lw, { maxArcDeg: options.maxArcDeg || 9.0 });
    if (!union.bodies || union.bodies.length === 0) {
      throw new Error('Cannot export STEP: solid footprint is empty.');
    }

    let nextId = 1;
    const lines = [];
    const add = (body) => {
      const id = nextId++;
      lines.push(`#${id}=${body};`);
      return id;
    };

    // --- AP214 Boilerplate & Units (Millimeters, Radians) ---
    const appCtx = add(`APPLICATION_CONTEXT('automotive_design')`);
    add(`APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#${appCtx})`);
    const prodCtx = add(`PRODUCT_CONTEXT('',#${appCtx},'mechanical')`);
    const prod = add(`PRODUCT('${partName}','${partName}','LFAM 2.5D Composite Bridge',(#${prodCtx}))`);
    const prodDefForm = add(`PRODUCT_DEFINITION_FORMATION('1','',#${prod})`);
    const prodDefCtx = add(`PRODUCT_DEFINITION_CONTEXT('part definition',#${appCtx},'design')`);
    const prodDef = add(`PRODUCT_DEFINITION('design','',#${prodDefForm},#${prodDefCtx})`);
    const prodDefShape = add(`PRODUCT_DEFINITION_SHAPE('','',#${prodDef})`);

    const lenUnit = add(`(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))`);
    const angUnit = add(`(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))`);
    const solidAngUnit = add(`(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())`);
    const uncert = add(`UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-05),#${lenUnit},'distance_accuracy_value','confusion accuracy')`);
    const geomCtx = add(`(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#${uncert}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#${lenUnit},#${angUnit},#${solidAngUnit}))REPRESENTATION_CONTEXT('Context3D','3D Context with UNIT and UNCERTAINTY'))`);

    const originPt = add(`CARTESIAN_POINT('',(0.,0.,0.))`);
    const dirZPos  = add(`DIRECTION('',(0.,0.,1.))`);
    const dirZNeg  = add(`DIRECTION('',(0.,0.,-1.))`);
    const dirXPos  = add(`DIRECTION('',(1.,0.,0.))`);
    const worldAxis = add(`AXIS2_PLACEMENT_3D('',#${originPt},#${dirZPos},#${dirXPos})`);

    const topOrigin = add(`CARTESIAN_POINT('',(0.,0.,${fmt(zMax)}))`);
    const botOrigin = add(`CARTESIAN_POINT('',(0.,0.,${fmt(zMin)}))`);
    const topAxis = add(`AXIS2_PLACEMENT_3D('',#${topOrigin},#${dirZPos},#${dirXPos})`);
    const botAxis = add(`AXIS2_PLACEMENT_3D('',#${botOrigin},#${dirZNeg},#${dirXPos})`);
    const topPlane = add(`PLANE('',#${topAxis})`);
    const botPlane = add(`PLANE('',#${botAxis})`);

    const solidIds = [];

    for (let bi = 0; bi < union.bodies.length; bi++) {
      const body = union.bodies[bi];
      // All loops for this solid: loop 0 is outer (CCW), loops 1..k are holes (CW)
      const allLoops = [body.outer].concat(body.holes);
      const topBounds = [];
      const botBounds = [];
      const allFaces = [];

      for (let li = 0; li < allLoops.length; li++) {
        const pts = allLoops[li];
        const m = pts.length;
        if (m < 3) continue;

        const isOuter = (li === 0);
        const vBot = new Array(m);
        const vTop = new Array(m);
        const pBot = new Array(m);
        const pTop = new Array(m);

        // 1. Vertices (symmetric mid-plane extrude: -H/2 .. +H/2)
        for (let i = 0; i < m; i++) {
          pBot[i] = add(`CARTESIAN_POINT('',(${fmt(pts[i].x)},${fmt(pts[i].y)},${fmt(zMin)}))`);
          vBot[i] = add(`VERTEX_POINT('',#${pBot[i]})`);
          pTop[i] = add(`CARTESIAN_POINT('',(${fmt(pts[i].x)},${fmt(pts[i].y)},${fmt(zMax)}))`);
          vTop[i] = add(`VERTEX_POINT('',#${pTop[i]})`);
        }

        // 2. Edges (Bottom loop, Top loop, Vertical pillars)
        const eBot = new Array(m);
        const eTop = new Array(m);
        const eVert = new Array(m);
        const edgeDirs = new Array(m);

        for (let i = 0; i < m; i++) {
          const j = (i + 1) % m;
          const dx = pts[j].x - pts[i].x;
          const dy = pts[j].y - pts[i].y;
          const L = Math.hypot(dx, dy);
          const ux = dx / L, uy = dy / L;
          edgeDirs[i] = { ux, uy, L };

          const dEdge = add(`DIRECTION('',(${fmt(ux)},${fmt(uy)},0.))`);
          const vecEdge = add(`VECTOR('',#${dEdge},1.)`);

          const lineBot = add(`LINE('',#${pBot[i]},#${vecEdge})`);
          eBot[i] = add(`EDGE_CURVE('',#${vBot[i]},#${vBot[j]},#${lineBot},.T.)`);

          const lineTop = add(`LINE('',#${pTop[i]},#${vecEdge})`);
          eTop[i] = add(`EDGE_CURVE('',#${vTop[i]},#${vTop[j]},#${lineTop},.T.)`);

          const vecZ = add(`VECTOR('',#${dirZPos},1.)`);
          const lineVert = add(`LINE('',#${pBot[i]},#${vecZ})`);
          eVert[i] = add(`EDGE_CURVE('',#${vBot[i]},#${vTop[i]},#${lineVert},.T.)`);
        }

        // 3. Top Face Bound (traverse eTop forward with .T.)
        const topOE = [];
        for (let i = 0; i < m; i++) {
          topOE.push(`#${add(`ORIENTED_EDGE('',*,*,#${eTop[i]},.T.)`)}`);
        }
        const topLoop = add(`EDGE_LOOP('',(${topOE.join(',')}))`);
        topBounds.push(`#${add(`${isOuter ? 'FACE_OUTER_BOUND' : 'FACE_BOUND'}('',#${topLoop},.T.)`)}`);

        // 4. Bottom Face Bound (traverse eBot in REVERSE with .F. so CCW viewed from -Z!)
        const botOE = [];
        for (let i = m - 1; i >= 0; i--) {
          botOE.push(`#${add(`ORIENTED_EDGE('',*,*,#${eBot[i]},.F.)`)}`);
        }
        const botLoop = add(`EDGE_LOOP('',(${botOE.join(',')}))`);
        botBounds.push(`#${add(`${isOuter ? 'FACE_OUTER_BOUND' : 'FACE_BOUND'}('',#${botLoop},.T.)`)}`);

        // 5. Vertical Side Faces (outward normal = (uy, -ux, 0), ref dir = (ux, uy, 0))
        for (let i = 0; i < m; i++) {
          const j = (i + 1) % m;
          const { ux, uy } = edgeDirs[i];
          const nx = uy, ny = -ux;

          const sideNorm = add(`DIRECTION('',(${fmt(nx)},${fmt(ny)},0.))`);
          const sideRef  = add(`DIRECTION('',(${fmt(ux)},${fmt(uy)},0.))`);
          const sideAxis = add(`AXIS2_PLACEMENT_3D('',#${pBot[i]},#${sideNorm},#${sideRef})`);
          const sidePlane = add(`PLANE('',#${sideAxis})`);

          const oe1 = add(`ORIENTED_EDGE('',*,*,#${eBot[i]},.T.)`);
          const oe2 = add(`ORIENTED_EDGE('',*,*,#${eVert[j]},.T.)`);
          const oe3 = add(`ORIENTED_EDGE('',*,*,#${eTop[i]},.F.)`);
          const oe4 = add(`ORIENTED_EDGE('',*,*,#${eVert[i]},.F.)`);

          const sideLoop = add(`EDGE_LOOP('',(#${oe1},#${oe2},#${oe3},#${oe4}))`);
          const sideBound = add(`FACE_OUTER_BOUND('',#${sideLoop},.T.)`);
          const sideFace = add(`ADVANCED_FACE('',(#${sideBound}),#${sidePlane},.T.)`);
          allFaces.push(`#${sideFace}`);
        }
      }

      const topFace = add(`ADVANCED_FACE('',(${topBounds.join(',')}),#${topPlane},.T.)`);
      const botFace = add(`ADVANCED_FACE('',(${botBounds.join(',')}),#${botPlane},.T.)`);
      allFaces.push(`#${topFace}`, `#${botFace}`);

      const shell = add(`CLOSED_SHELL('',(${allFaces.join(',')}))`);
      const solid = add(`MANIFOLD_SOLID_BREP('${partName}_${bi + 1}',#${shell})`);
      solidIds.push(`#${solid}`);
    }

    const shapeRep = add(`ADVANCED_BREP_SHAPE_REPRESENTATION('${partName}',(${solidIds.join(',')},#${worldAxis}),#${geomCtx})`);
    add(`SHAPE_DEFINITION_REPRESENTATION(#${prodDefShape},#${shapeRep})`);

    const isoTime = new Date().toISOString().replace(/\.\d+Z$/, '');
    const header = [
      'ISO-10303-21;',
      'HEADER;',
      `FILE_DESCRIPTION(('LFAM 2.5D Thermoplastic Composite Bridge Solid'),'2;1');`,
      `FILE_NAME('${partName}.step','${isoTime}',('BridgeCAD'),('TPAC LFAM Bridge Designer'),'BridgeCAD STEP AP214 Writer','BridgeCAD','');`,
      `FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));`,
      'ENDSEC;',
      'DATA;',
    ].join('\n');

    const footer = '\nENDSEC;\nEND-ISO-10303-21;\n';
    return header + '\n' + lines.join('\n') + footer;
  }

  /**
   * Verify topological manifoldness of a generated STEP string:
   * - Every EDGE_CURVE is referenced by ORIENTED_EDGE exactly twice: once .T. and once .F.
   * - No NaN / Infinity values.
   */
  function verifyStepManifold(stepText) {
    if (stepText.includes('NaN') || stepText.includes('Infinity')) {
      return { ok: false, error: 'STEP contains NaN or Infinity' };
    }
    const edgeUse = new Map();
    const ecRegex = /#(\d+)=EDGE_CURVE\(/g;
    let m;
    while ((m = ecRegex.exec(stepText)) !== null) {
      edgeUse.set(m[1], { T: 0, F: 0 });
    }
    const oeRegex = /ORIENTED_EDGE\('',\*,\*,#(\d+),\.(T|F)\.\)/g;
    while ((m = oeRegex.exec(stepText)) !== null) {
      const rec = edgeUse.get(m[1]);
      if (!rec) return { ok: false, error: `ORIENTED_EDGE references unknown EDGE_CURVE #${m[1]}` };
      rec[m[2]]++;
    }
    let totalEdges = 0;
    for (const [id, rec] of edgeUse.entries()) {
      totalEdges++;
      if (rec.T !== 1 || rec.F !== 1) {
        return { ok: false, error: `EDGE_CURVE #${id} non-manifold usage: T=${rec.T}, F=${rec.F}` };
      }
    }
    const faceCount = (stepText.match(/=ADVANCED_FACE\(/g) || []).length;
    const solidCount = (stepText.match(/=MANIFOLD_SOLID_BREP\(/g) || []).length;
    return { ok: totalEdges > 0 && faceCount > 0 && solidCount > 0, totalEdges, faceCount, solidCount };
  }

  // =========================================================================
  // 2. 2D DXF EXPORTERS (R12 / AC1009 — EXACT LINE & ARC ENTITIES IN MM)
  // =========================================================================

  function dxfHeader(layers) {
    const out = [
      '0', 'SECTION',
      '2', 'HEADER',
      '9', '$ACADVER', '1', 'AC1009',
      '9', '$MEASUREMENT', '70', '1',
      '9', '$INSUNITS', '70', '4',
      '0', 'ENDSEC',
      '0', 'SECTION',
      '2', 'TABLES',
      '0', 'TABLE',
      '2', 'LAYER',
      '70', String(layers.length),
    ];
    for (const l of layers) {
      out.push(
        '0', 'LAYER',
        '2', l.name,
        '70', '0',
        '62', String(l.color),
        '6', l.lineType || 'CONTINUOUS'
      );
    }
    out.push('0', 'ENDTAB', '0', 'ENDSEC', '0', 'SECTION', '2', 'ENTITIES');
    return out;
  }

  function dxfLine(out, layer, a, b) {
    out.push(
      '0', 'LINE',
      '8', layer,
      '10', fmt(a.x, 4),
      '20', fmt(a.y, 4),
      '30', '0.0',
      '11', fmt(b.x, 4),
      '21', fmt(b.y, 4),
      '31', '0.0'
    );
  }

  function dxfArc(out, layer, center, radius, startRad, sweepRad) {
    // DXF ARC is ALWAYS counter-clockwise from startDeg (50) to endDeg (51)!
    let a0 = startRad;
    let a1 = startRad + sweepRad;
    if (sweepRad < 0) {
      const tmp = a0; a0 = a1; a1 = tmp;
    }
    let deg0 = ((a0 * 180 / Math.PI) % 360 + 360) % 360;
    let deg1 = ((a1 * 180 / Math.PI) % 360 + 360) % 360;
    out.push(
      '0', 'ARC',
      '8', layer,
      '10', fmt(center.x, 4),
      '20', fmt(center.y, 4),
      '30', '0.0',
      '40', fmt(radius, 4),
      '50', fmt(deg0, 4),
      '51', fmt(deg1, 4)
    );
  }

  function dxfClosedPolyline(out, layer, pts) {
    if (!pts || pts.length < 3) return;
    out.push(
      '0', 'POLYLINE',
      '8', layer,
      '66', '1',
      '70', '1' // closed polyline flag
    );
    for (const p of pts) {
      out.push(
        '0', 'VERTEX',
        '8', layer,
        '10', fmt(p.x, 4),
        '20', fmt(p.y, 4),
        '30', '0.0'
      );
    }
    out.push('0', 'SEQEND', '8', layer);
  }

  /**
   * Export 2D Centerline DXF (exact LINE + ARC entities, ready for TPAC SolidWorks sketch hand-in!).
   */
  function exportCenterlineDXF(path, designSpacePoly, opts) {
    const includeDS = !opts || opts.includeDesignSpace !== false;
    const layers = [
      { name: 'CENTERLINE', color: 3 },
      ...(includeDS ? [{ name: 'DESIGN_SPACE', color: 1 }] : []),
    ];
    const out = dxfHeader(layers);

    for (const prim of path.primitives) {
      if (prim.type === 'line') {
        dxfLine(out, 'CENTERLINE', prim.a, prim.b);
      } else {
        dxfArc(out, 'CENTERLINE', prim.center, prim.radius, prim.startAngle, prim.sweep);
      }
    }

    if (includeDS && designSpacePoly && designSpacePoly.length >= 3) {
      for (let i = 0; i < designSpacePoly.length; i++) {
        dxfLine(out, 'DESIGN_SPACE', designSpacePoly[i], designSpacePoly[(i + 1) % designSpacePoly.length]);
      }
    }

    out.push('0', 'ENDSEC', '0', 'EOF', '');
    return out.join('\n');
  }

  /**
   * Export 2D Solid Outline DXF (merged outer + hole contours, ready to extrude directly in SolidWorks/CAD!).
   */
  function exportSolidOutlineDXF(path, lw, designSpacePoly, opts) {
    const options = opts || {};
    const union = options.union || BU.computeSolidUnion(path, lw, { maxArcDeg: 6.0 });
    const includeCenterline = options.includeCenterline !== false;
    const includeDS = options.includeDesignSpace !== false;

    const layers = [
      { name: 'SOLID_OUTLINE', color: 5 },
      ...(includeCenterline ? [{ name: 'CENTERLINE', color: 3 }] : []),
      ...(includeDS ? [{ name: 'DESIGN_SPACE', color: 1 }] : []),
    ];
    const out = dxfHeader(layers);

    for (const body of union.bodies) {
      dxfClosedPolyline(out, 'SOLID_OUTLINE', body.outer);
      for (const hole of body.holes) {
        dxfClosedPolyline(out, 'SOLID_OUTLINE', hole);
      }
    }

    if (includeCenterline) {
      for (const prim of path.primitives) {
        if (prim.type === 'line') dxfLine(out, 'CENTERLINE', prim.a, prim.b);
        else dxfArc(out, 'CENTERLINE', prim.center, prim.radius, prim.startAngle, prim.sweep);
      }
    }

    if (includeDS && designSpacePoly && designSpacePoly.length >= 3) {
      for (let i = 0; i < designSpacePoly.length; i++) {
        dxfLine(out, 'DESIGN_SPACE', designSpacePoly[i], designSpacePoly[(i + 1) % designSpacePoly.length]);
      }
    }

    out.push('0', 'ENDSEC', '0', 'EOF', '');
    return out.join('\n');
  }

  // =========================================================================
  // 3. 2D SVG EXPORTER (TRUE 1:1 MILLIMETER SCALE)
  // =========================================================================

  function exportSVG(path, lw, designSpacePoly, opts) {
    const options = opts || {};
    const union = options.union || BU.computeSolidUnion(path, lw, { maxArcDeg: 6.0 });
    const bounds = G.getDesignSpaceBounds(designSpacePoly);
    const pad = 20;
    const vx = bounds.minX - pad;
    const vy = -(bounds.maxY + pad); // Y flipped for SVG
    const vw = bounds.width + pad * 2;
    const vh = bounds.height + pad * 2;

    const polyToSvgD = (pts) => {
      if (!pts || pts.length < 3) return '';
      let d = `M ${fmt(pts[0].x, 3)} ${fmt(-pts[0].y, 3)}`;
      for (let i = 1; i < pts.length; i++) {
        d += ` L ${fmt(pts[i].x, 3)} ${fmt(-pts[i].y, 3)}`;
      }
      return d + ' Z';
    };

    // Exact SVG centerline path using L and A commands
    let clD = '';
    for (let i = 0; i < path.primitives.length; i++) {
      const p = path.primitives[i];
      if (p.type === 'line') {
        if (i === 0) clD += `M ${fmt(p.a.x, 3)} ${fmt(-p.a.y, 3)} `;
        clD += `L ${fmt(p.b.x, 3)} ${fmt(-p.b.y, 3)} `;
      } else {
        if (i === 0) clD += `M ${fmt(p.startPt.x, 3)} ${fmt(-p.startPt.y, 3)} `;
        const largeArc = Math.abs(p.sweep) > Math.PI ? 1 : 0;
        // Because SVG Y is flipped, CCW in math (sweep > 0) is CW in SVG (sweepFlag = 0)
        const sweepFlag = p.sweep > 0 ? 0 : 1;
        clD += `A ${fmt(p.radius, 3)} ${fmt(p.radius, 3)} 0 ${largeArc} ${sweepFlag} ${fmt(p.endPt.x, 3)} ${fmt(-p.endPt.y, 3)} `;
      }
    }
    clD += 'Z';

    const solidPaths = [];
    for (const body of union.bodies) {
      let d = polyToSvgD(body.outer);
      for (const h of body.holes) d += ' ' + polyToSvgD(h);
      solidPaths.push(`<path d="${d}" fill="#38bdf8" fill-opacity="0.35" stroke="#0284c7" stroke-width="0.6" fill-rule="evenodd"/>`);
    }

    const dsD = polyToSvgD(designSpacePoly);

    return [
      `<?xml version="1.0" encoding="UTF-8"?>`,
      `<svg xmlns="http://www.w3.org/2000/svg" width="${fmt(vw, 2)}mm" height="${fmt(vh, 2)}mm" viewBox="${fmt(vx, 2)} ${fmt(vy, 2)} ${fmt(vw, 2)} ${fmt(vh, 2)}">`,
      `  <title>LFAM Bridge 2D Design (1:1 mm)</title>`,
      `  <g id="design-space">`,
      `    <path d="${dsD}" fill="none" stroke="#ef4444" stroke-width="0.8" stroke-dasharray="4 3"/>`,
      `  </g>`,
      `  <g id="solid-bead">`,
      ...solidPaths.map(s => '    ' + s),
      `  </g>`,
      `  <g id="centerline">`,
      `    <path d="${clD.trim()}" fill="none" stroke="#10b981" stroke-width="0.5"/>`,
      `  </g>`,
      `</svg>`,
      '',
    ].join('\n');
  }

  // =========================================================================
  // 4. TPAC PRINTING SETTINGS CSV
  // =========================================================================

  function exportPrintingSettingsCSV(metrics, state) {
    const rows = [
      ['Parameter', 'Value', 'Unit', 'Notes'],
      ['Nozzle Diameter', state.nozzleDiameter, 'mm', 'Allowed: 2, 4, 6, 9, 12 mm'],
      ['Bead Width (Lw)', fmt(state.lw, 2), 'mm', `k = ${fmt(metrics.kRatio, 3)} (target 0.80)`],
      ['Layer Height (Lh)', fmt(state.lh, 2), 'mm', `Cross-section: ${state.crossSectionType}`],
      ['Number of Layers', metrics.numLayers, 'layers', `Total height Z = ${fmt(metrics.actualZHeightMm, 2)} mm (min 50 mm)`],
      ['Layer Time', state.layerTimeSec, 's', 'Per TPAC Printing Guidelines'],
      ['Path Length per Layer', fmt(metrics.pathLengthMm, 2), 'mm', 'Closed centerline loop'],
      ['Robot Movement Speed', fmt(metrics.robotSpeedMmS, 2), 'mm/s', 'Path Length / Layer Time'],
      ['Volumetric Deposition Rate', fmt(metrics.depositionMm3S, 2), 'mm^3/s', 'A_bead * Speed'],
      ['Extruder RPM', fmt(metrics.extruderRpmPct, 2), '%', 'Max 60% allowed'],
      ['Stepover Factor (SO/Lw)', fmt(state.stepoverFactor, 2), 'ratio', `Spacing = ${fmt(state.stepoverFactor * state.lw, 2)} mm`],
      ['Min Centerline Radius (r_min)', fmt(state.rMin, 2), 'mm', `Smallest corner = ${fmt(metrics.minActualRadiusMm, 2)} mm`],
      ['Material Density', state.densityKgM3, 'kg/m^3', 'Transmare CirQlair r-PP 30GF'],
      ['Extruded Print Mass', fmt(metrics.extrudedMassKg, 4), 'kg', `Max ${state.maxMassKg} kg`],
      ['CAD Solid Mass (2D Union x Z)', fmt(metrics.solidMassKg, 4), 'kg', `2D Solid Area = ${fmt(metrics.solidAreaMm2, 1)} mm^2`],
    ];
    return rows.map(r => r.map(v => `"${String(v).replace(/"/g, '""')}"`).join(',')).join('\n') + '\n';
  }

  // =========================================================================
  // 5. SOLIDWORKS MATERIAL DATABASE (.sldmat XML)
  // =========================================================================

  /**
   * Generate a SolidWorks Custom Material Library (.sldmat) XML file pre-filled with
   * Transmare CirQlair r-PP 30GF (UltraMarathon 3D) datasheet properties for SW Simulation.
   * Includes both Tensile Modulus (5492 MPa, ISO 527-2) and Flexural Modulus (4953 MPa, ISO 178)
   * variants so the user can pick either directly in SolidWorks Simulation!
   */
  function exportSLDMAT(state) {
    const dens = (state && state.densityKgM3) ? state.densityKgM3 : 1128.0;
    const nu = 0.35;
    const eTensile = 5492e6;  // 5,492 MPa (ISO 527-2)
    const eFlexural = 4953e6; // 4,953 MPa (ISO 178 3-point bending)
    const gTensile = eTensile / (2 * (1 + nu));
    const gFlexural = eFlexural / (2 * (1 + nu));
    const sigBreak = 67.3e6;  // 67.3 MPa tensile stress at break
    const sigFlex = 98.9e6;   // 98.9 MPa max flexural stress

    const makeMaterialXml = (name, desc, E, Gmod, sigYld) => `    <material name="${name}" description="${desc}" propertysource="Transmare CirQlair Datasheet (Mar 2022)" appdata="">
      <xhatch name="ANSI31 (Iron BrickStone)" angle="0.000000" scale="1.000000"/>
      <shaders>
        <pwshader2 name="matte plastic" path="plastic\\matte\\gray matte plastic.p2m" isNewShader="1"/>
      </shaders>
      <swatchcolor RGB="7A8694">
        <sldcolorswatch:Optical Ambient="0.7" Transparency="0.0" Diffuse="0.8" Specularity="0.2" Shininess="0.3" Emission="0.0"/>
      </swatchcolor>
      <physicalproperties>
        <EX displayname="Elastic Modulus" value="${E.toFixed(1)}"/>
        <NUXY displayname="Poisson's Ratio" value="${nu.toFixed(3)}"/>
        <GXY displayname="Shear Modulus" value="${Gmod.toFixed(1)}"/>
        <DENS displayname="Mass Density" value="${dens.toFixed(2)}"/>
        <SIGXT displayname="Tensile Strength" value="${sigBreak.toFixed(1)}"/>
        <SIGYLD displayname="Yield Strength" value="${sigYld.toFixed(1)}"/>
        <ALPX displayname="Thermal Expansion Coefficient" value="0.00004"/>
        <KX displayname="Thermal Conductivity" value="0.25"/>
        <C displayname="Specific Heat" value="1500"/>
      </physicalproperties>
    </material>`;

    return [
      `<?xml version="1.0" encoding="UTF-16"?>`,
      `<mstns:materials xmlns:mstns="http://www.solidworks.com/sldmaterials" xmlns:msdata="urn:schemas-microsoft-com:xml-msdata" xmlns:sldcolorswatch="http://www.solidworks.com/sldcolorswatch" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" version="2008.03">`,
      `  <classification name="TPAC LFAM Composites">`,
      makeMaterialXml(
        'Transmare r-PP 30GF (Tensile E=5492 MPa)',
        'Short glass-fiber reinforced r-PP 30GF UltraMarathon 3D. ISO 527-2 Tensile Modulus 5492 MPa, Density ' + dens + ' kg/m^3, Tensile Break 67.3 MPa, Max Flexural 98.9 MPa.',
        eTensile, gTensile, sigBreak
      ),
      makeMaterialXml(
        'Transmare r-PP 30GF (Flexural E=4953 MPa)',
        'Short glass-fiber reinforced r-PP 30GF UltraMarathon 3D. ISO 178 3-Point Bending Flexural Modulus 4953 MPa, Density ' + dens + ' kg/m^3, Max Flexural Stress 98.9 MPa.',
        eFlexural, gFlexural, sigFlex
      ),
      `  </classification>`,
      `</mstns:materials>`,
      '',
    ].join('\n');
  }

  // =========================================================================
  // 7. PURE-JS ZIP ARCHIVE PACKAGER (PKZIP 2.0 STORE, IEEE CRC-32, UTF-8)
  // =========================================================================

  const CRC32_TABLE = (() => {
    const tbl = new Uint32Array(256);
    for (let n = 0; n < 256; n++) {
      let c = n;
      for (let k = 0; k < 8; k++) {
        c = (c & 1) ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
      }
      tbl[n] = c >>> 0;
    }
    return tbl;
  })();

  function crc32(bytes) {
    let c = 0xffffffff;
    for (let i = 0; i < bytes.length; i++) {
      c = CRC32_TABLE[(c ^ bytes[i]) & 0xff] ^ (c >>> 8);
    }
    return (c ^ 0xffffffff) >>> 0;
  }

  function encodeUtf8(str) {
    if (typeof TextEncoder !== 'undefined') {
      return new TextEncoder().encode(str);
    }
    if (typeof Buffer !== 'undefined') {
      return new Uint8Array(Buffer.from(str, 'utf8'));
    }
    const out = [];
    for (let i = 0; i < str.length; i++) {
      const code = str.charCodeAt(i);
      if (code < 0x80) out.push(code);
      else if (code < 0x800) out.push(0xc0 | (code >> 6), 0x80 | (code & 0x3f));
      else out.push(0xe0 | (code >> 12), 0x80 | ((code >> 6) & 0x3f), 0x80 | (code & 0x3f));
    }
    return new Uint8Array(out);
  }

  function dataUrlToUint8Array(dataUrl) {
    const comma = dataUrl.indexOf(',');
    const b64 = comma >= 0 ? dataUrl.slice(comma + 1) : dataUrl;
    if (typeof atob === 'function') {
      const bin = atob(b64);
      const out = new Uint8Array(bin.length);
      for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
      return out;
    }
    return new Uint8Array(Buffer.from(b64, 'base64'));
  }

  /**
   * Build a standard uncompressed (STORE) ZIP archive Uint8Array from
   * `entries: Array<{ name: string, data: string | Uint8Array }>`.
   * Compatible with Windows Explorer, macOS Archive Utility, 7-Zip, Python zipfile, etc.
   */
  function buildZipBytes(entries, nowDate) {
    const dt = nowDate instanceof Date ? nowDate : new Date();
    const dosTime = ((dt.getHours() & 0x1f) << 11) | ((dt.getMinutes() & 0x3f) << 5) | ((dt.getSeconds() >> 1) & 0x1f);
    const dosDate = (((Math.max(1980, dt.getFullYear()) - 1980) & 0x7f) << 9) | (((dt.getMonth() + 1) & 0x0f) << 5) | (dt.getDate() & 0x1f);

    const prepared = entries.map(e => {
      const nameBytes = encodeUtf8(e.name);
      const dataBytes = (e.data instanceof Uint8Array) ? e.data : encodeUtf8(String(e.data || ''));
      return {
        nameBytes,
        dataBytes,
        crc: crc32(dataBytes),
        offset: 0,
      };
    });

    let localTotal = 0;
    let cdTotal = 0;
    for (const p of prepared) {
      p.offset = localTotal;
      localTotal += 30 + p.nameBytes.length + p.dataBytes.length;
      cdTotal += 46 + p.nameBytes.length;
    }

    const totalSize = localTotal + cdTotal + 22;
    const out = new Uint8Array(totalSize);
    const dv = new DataView(out.buffer);
    let pos = 0;

    // 1. Local file headers + file data
    for (const p of prepared) {
      dv.setUint32(pos, 0x04034b50, true);      // Local file header signature
      dv.setUint16(pos + 4, 20, true);          // Version needed (2.0)
      dv.setUint16(pos + 6, 0x0800, true);      // UTF-8 filename flag
      dv.setUint16(pos + 8, 0, true);           // Compression method: 0 (STORE)
      dv.setUint16(pos + 10, dosTime, true);    // Mod time
      dv.setUint16(pos + 12, dosDate, true);    // Mod date
      dv.setUint32(pos + 14, p.crc, true);      // CRC-32
      dv.setUint32(pos + 18, p.dataBytes.length, true); // Compressed size
      dv.setUint32(pos + 22, p.dataBytes.length, true); // Uncompressed size
      dv.setUint16(pos + 26, p.nameBytes.length, true); // File name length
      dv.setUint16(pos + 28, 0, true);          // Extra field length
      pos += 30;
      out.set(p.nameBytes, pos);
      pos += p.nameBytes.length;
      out.set(p.dataBytes, pos);
      pos += p.dataBytes.length;
    }

    // 2. Central directory file headers
    const cdStart = pos;
    for (const p of prepared) {
      dv.setUint32(pos, 0x02014b50, true);      // Central file header signature
      dv.setUint16(pos + 4, 20, true);          // Version made by
      dv.setUint16(pos + 6, 20, true);          // Version needed
      dv.setUint16(pos + 8, 0x0800, true);      // UTF-8 filename flag
      dv.setUint16(pos + 10, 0, true);          // Compression method: 0 (STORE)
      dv.setUint16(pos + 12, dosTime, true);    // Mod time
      dv.setUint16(pos + 14, dosDate, true);    // Mod date
      dv.setUint32(pos + 16, p.crc, true);      // CRC-32
      dv.setUint32(pos + 20, p.dataBytes.length, true); // Compressed size
      dv.setUint32(pos + 24, p.dataBytes.length, true); // Uncompressed size
      dv.setUint16(pos + 28, p.nameBytes.length, true); // File name length
      dv.setUint16(pos + 30, 0, true);          // Extra field length
      dv.setUint16(pos + 32, 0, true);          // File comment length
      dv.setUint16(pos + 34, 0, true);          // Disk number start
      dv.setUint16(pos + 36, 0, true);          // Internal file attrs
      dv.setUint32(pos + 38, 0, true);          // External file attrs
      dv.setUint32(pos + 42, p.offset, true);   // Relative offset of local header
      pos += 46;
      out.set(p.nameBytes, pos);
      pos += p.nameBytes.length;
    }

    // 3. End of central directory record (EOCD)
    dv.setUint32(pos, 0x06054b50, true);        // EOCD signature
    dv.setUint16(pos + 4, 0, true);             // Disk number
    dv.setUint16(pos + 6, 0, true);             // Start disk
    dv.setUint16(pos + 8, prepared.length, true);  // Entries on disk
    dv.setUint16(pos + 10, prepared.length, true); // Total entries
    dv.setUint32(pos + 12, cdTotal, true);      // Central directory size
    dv.setUint32(pos + 16, cdStart, true);      // Central directory offset
    dv.setUint16(pos + 20, 0, true);            // Comment length

    return out;
  }

  const exportsObj = {
    exportSTEP,
    verifyStepManifold,
    exportCenterlineDXF,
    exportSolidOutlineDXF,
    exportSVG,
    exportPrintingSettingsCSV,
    exportSLDMAT,
    buildZipBytes,
    dataUrlToUint8Array,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.Exporters = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
