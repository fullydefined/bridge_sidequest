# LFAM Bridge CAD — 2.5D Thermoplastic Composite Bridge Designer

Browser-based interactive CAD modelling tool built for the **TPAC / Saxion Thermoplastic Composite Bridge (LFAM)** 3-point bending design competition.

Works directly on **GitHub Pages** (`index.html`, zero build step) or opened locally in any modern browser.

## Features

- **Exact Design Space & 3-Point Bending Rig Overlay**
  - Customizable bounding box dimensions in mm, defaulting to the SolidWorks competition rig (`685 mm × 150 mm` upper box + `50 mm` lower trapezoid belly with `75 mm` support shelves and `50 mm` 45° slopes).
  - Toggleable lower trapezoid belly, dimension callouts, Ø30 mm top loading roller (`15 kN`), and support rollers.
- **TPAC LFAM Process Constraints & Live Telemetry**
  - Built-in presets for all 5 allowed TPAC nozzles (`2, 4, 6, 9, 12 mm`), bead cross-section models (**Rounded-End TPAC** & **Rectangular**), nozzle-to-bead area ratio (`k = 0.8`), layer times, and calibrated extruder **RPM (%)** regression (`≤ 60%` limit).
  - Constant bead width `Lw`, configurable minimum centerline turning radius (`r_min`, presets `1× / 1.5× / 2× / 3× Lw` + per-corner overrides), and **Stepover Factor** (`SO / Lw`, e.g. `0.85` = 15% overlap, `0.90` = 10% overlap).
  - Real-time **Extruded Print Mass** & **CAD Solid Mass** (from exact 2D boolean union area × thickness `Z` × density `1128 kg/m³`) against the `2.0 kg` limit and `≥ 50 mm` width requirement.
  - Real-time **3+ Adjacent Lines Hotspot Detector** & over-overlap warnings directly on the canvas.
- **Precision CAD Snapping & Hard Dead-Stop**
  - **Rounded-Corner Outer-Bead-to-Box Snap**: iteratively solves the exact control vertex position (allowing the virtual sharp vertex to extend outside the red box!) so the *outer surface of the rounded corner bead* sits dead-flush (`0.00 mm` gap) against single walls or two adjacent walls (including the 45° trapezoid slopes!).
  - **Stepover Snapping (`SO = factor × Lw`)**: snaps rounded corner arcs to straight chords, rounded corners back-to-back, and parallel segments at exact centerline spacing `SO`.
  - **Hard Dead-Stop with Smooth Boundary Sliding**: blocks dragging past `r_min` or outside the design space while gliding smoothly along constraint boundaries.
  - **X-Symmetry Mode**: mirrors vertex drags, segment drags, node insertions, deletions, radius edits, and new-loop drawing cleanly across `X = 0`.
- **Weight & Nozzle Optimizers**
  - **Maximize Layers (`Z`) for 2.0 kg** (maximizes bending stiffness `E·I ∝ Z` with standard TPAC nozzle dimensions).
  - **Optimize Line Width (`Lw`) for 2.0 kg** (with closest TPAC nozzle & `k`-ratio readout).
  - **Compare All 5 Nozzles (2–12 mm)** on your current bridge path with 1-click switch.
- **Multi-Format CAD Export**
  - **3D Solid STEP (`.step`, ISO-10303-21 AP214 `MANIFOLD_SOLID_BREP`)**: exact 2D boolean union of touching/overlapping beads extruded to `Z` thickness — watertight and ready for SolidWorks Simulation, ANSYS, or Fusion 360.
  - **2D Centerline DXF (`.dxf`)**: exact `LINE` + `ARC` entities (zero faceting) for the TPAC SolidWorks sketch hand-in.
  - **2D Solid Outline DXF (`.dxf`)**: merged outer + hole contours.
  - **2D SVG (`.svg`)**: true 1:1 mm layered vector output.
  - **Printing Settings CSV (`.csv`)** & **Project Save/Load (`.json`)**.

## Deploying on GitHub Pages

1. Push this repository to GitHub (`main` branch).
2. Open **Settings → Pages** in your GitHub repository.
3. Under **Build and deployment**, set **Source** to **Deploy from a branch**, select branch **`main`** and folder **`/ (root)`**, and click **Save**.
4. Your tool will be live at `https://fullydefined.github.io/bridge_sidequest/`.

## Running Verification Tests

```bash
node tests/verify.js
```
