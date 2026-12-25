# AR4-MK5 6-DOF Robotic Arm — Extracted Mechanical Dimensions for CATIA V5 Modeling

**Generated from:** Direct geometric metrology of all 26 structural `.STL` meshes + 19 functional non-structural `.STL` meshes in `AR4_Robotic_Arm_Project`, cross-checked against `AR4-MK5-Robot-Manul-1.1.pdf`, `AR4_MK5_CATIA_Modeling_and_Assembly_Guide.docx`, `AR4 kinematic model (standard DH).xlsm`, and Stepperonline COTS motor datasheets.  
**Units:** All linear dimensions in **millimeters (mm)** rounded to **2 decimal places** (3 decimal places noted in parentheses where sub-0.01 mm CAD tolerances or bearing press-fits exist). All angles in **degrees (°)** measured CCW from `+X` unless stated otherwise.

---

## 0. Methodology, Metrology Accuracy & Workspace File Inventory

### 0.1 STL Geometric Extraction Method
Every STL mesh was inspected programmatically using Python (`trimesh 5.2.2`, `numpy 2.5.4`) without eyeballing or manual estimation:
1. **Exact Planar Face Clustering:** Area-weighted clustering of coplanar triangle patches (normal tolerance `0.5°`, plane-offset tolerance `0.01 mm`) to determine datum faces, plate thicknesses, wall thicknesses, step heights, chamfers, and oblique planes.
2. **3D Cylindrical & Conical Gauss-Newton Least-Squares Fitting:** Connected smooth-facet segmentation along `X`, `Y`, `Z`, and arbitrary SVD-detected axes, followed by geometric Gauss-Newton refinement minimizing radial residual error (`rms` and `max_err`). Every CAD-exported structural hole, bore, fillet, and countersink achieved **`rms = 0.0000 mm`** unless explicitly flagged with `[LOW CONFIDENCE]` or `[COARSER FACETS]`.
3. **Exact Planar Slicing & 2D Contour Decomposition:** Multi-Z / YZ / XZ cross-sections computed via `trimesh.intersections.mesh_plane()`, chained into exact closed vertex loops and decomposed into straight line segments and circular arcs.
4. **Thread & Tap-Drill Convention:** Structural STLs model tapped holes at their **metric tap-drill diameter** (with `118°` drill-point cones on blind holes):
   - `Ø2.05 mm` → **M2.5 × 0.45** tap drill
   - `Ø2.50 mm` → **M3 × 0.5** tap drill
   - `Ø3.30 mm` → **M4 × 0.7** tap drill
   - `Ø5.00 mm` → **M6 × 1.0** tap drill
   - `Ø6.80 mm` → **M8 × 1.25** tap drill
5. **Bearing Fit Note (Manual p. 5):** Annin Robotics CAD models are sized for a **slight press fit** on bearing races and shafts (aluminum kits target slip to light press fit; use bearing retaining compound if loose, polish shafts or warm housings on a mug warmer if tight).

### 0.2 Reference Documents & Non-STL CAD Files Found in Workspace
| File Path (relative to workspace root) | Type / Contents |
|---|---|
| `AR4-MK5-Robot-Manul-1.1.pdf` | 390-page assembly manual (BOM pp. 16–52, J4 Main Shaft drawing p. 27, assembly pp. 65–258, specs/envelope drawings pp. 373–376) |
| `AR4_MK5_CATIA_Modeling_and_Assembly_Guide.docx` | User summary guide (58 tables, standard DH table, overall envelope, assembly summary) |
| `AR4 kinematic model (standard DH).xlsm` | Standard DH parameter spreadsheet (`d1=169.77, a1=64.20, a2=305.00, d4=222.63, d6=41.00`) |
| `stl_files/AR4 travel track/platform.PDF` | Optional 7th-axis linear travel track platform drawing (not part of 6-DOF arm) |
| `stl_files/Auxilliary Enclosure/Auxiliary Enclosure.STEP` | Optional auxiliary controller enclosure STEP model |
| `stl_files/Auxilliary Enclosure/Auxiliary Lid.STEP` | Optional auxiliary controller lid STEP model |
| `cad_drawing.py`, `generate_catia_guide.py` | Local helper scripts used to build the user's summary guide |

### 0.3 Structural `.STL` Inventory (26 Parts — All Watertight)
Located in `stl_files/Structural Componenets/` *(note original folder spelling "Componenets")*. All 26 meshes are watertight (`WT = True`).

| # | Joint | Filename | Raw STL Extents (X × Y × Z mm) | Faces | Raw Orientation Trap? |
|---|---|---|---|---:|---|
| 1 | J1 | `AR4-MK5 STRUCT J1 Base Plate.STL` | `149.98 × 244.88 × 12.70` | 3,020 | Rotated `+90°` in XY vs front `+X` |
| 2 | J1 | `AR4-MK5 STRUCT J1 Turret Housing.STL` | `88.84 × 88.87 × 60.00` | 1,724 | **UPSIDE DOWN** (mounting face at `Z = 60`) |
| 3 | J1 | `AR4-MK5 STRUCT J1 Spindle.STL` | `50.00 × 49.49 × 83.20` | 1,980 | **UPSIDE DOWN** (pulley flange at `Z = 80.2`; **SOLID**, no bore) |
| 4 | J1 | `AR4-MK5 STRUCT J1 Turret Platform.STL` | `94.90 × 104.45 × 12.70` | 2,712 | Raw `Z_min = +0.44 mm` offset |
| 5 | J1/J3 | `AR4-MK5 STRUCT J1 & J3 Motor Mount.STL` | `60.00 × 50.00 × 6.35` | 1,760 | Natural orientation |
| 6 | J2 | `AR4-MK5 STRUCT J2 Turret Housing.STL` | `120.57 × 102.20 × 41.60` | 1,596 | Mounting base vertical at raw `X = 0` |
| 7 | J2 | `AR4-MK5 STRUCT J2 Arm.STL` | `75.97 × 373.00 × 12.70` | 6,342 | Natural (`+Y` arm axis) |
| 8 | J2 | `AR4-MK5 STRUCT J2 Spindle.STL` | `50.80 × 50.71 × 62.20` | 2,924 | **UPSIDE DOWN** (flange at `Z = 56.2..62.2`) |
| 9 | J2 | `AR4-MK5 STRUCT J2 Tension Ring.STL` | `76.00 × 75.90 × 4.00` | 2,216 | Natural (`Z = 0..4`) |
| 10 | J2 | `AR4-MK5 STRUCT J2 Motor Support.STL` | `122.56 × 104.20 × 12.70` | 1,732 | Shifted in `+Y` (`Y_min = 46.305`) |
| 11 | J3 | `AR4-MK5 STRUCT J3 Bearing Cup.STL` | `60.00 × 59.92 × 15.00` | 1,416 | Natural (`Z = 0..15`) |
| 12 | J3 | `AR4-MK5 STRUCT J3 Spindle.STL` | `59.96 × 59.98 × 26.00` | 4,004 | Natural (`Z = 0..26`) |
| 13 | J3 | `AR4-MK5 STRUCT J3 Tension Ring.STL` | `31.75 × 31.75 × 2.00` | 912 | Natural (`Z = 0..2`) |
| 14 | J4 | `AR4-MK5 STRUCT J4 Turret Housing.STL` | `58.80 × 60.00 × 45.40` | 2,528 | Natural (`J4` bore X-aligned, base `Z = 0`) |
| 15 | J4 | `AR4-MK5 STRUCT J4 Main Shaft.STL` | `25.40 × 25.40 × 116.30` | 2,008 | Natural; **thick wall `3.05 mm` vs PDF `0.89 mm`** |
| 16 | J4 | `AR4-MK5 STRUCT J4 Motor Mount - Limit Arm.STL` | `68.00 × 12.19 × 53.80` | 1,500 | Standing in `XZ` (thickness along raw `Y`) |
| 17 | J5 | `AR4-MK5 STRUCT J5 Motor Mount.STL` | `52.00 × 52.00 × 20.00` | 2,728 | Natural (`Z = 0..20`) |
| 18 | J5 | `AR4-MK5 STRUCT J5 Housing.STL` | `107.70 × 50.00 × 40.00` | 4,572 | Natural (J4 bore at `X = 0`) |
| 19 | J5 | `AR4-MK5 STRUCT J5 Carrier.STL` | `48.70 × 38.37 × 20.00` | 4,940 | **Rotated `-0.73°` about Z** in raw STL |
| 20 | J5 | `AR4-MK5 STRUCT J5 Belt Carrier Clamp.STL` | `15.26 × 4.44 × 10.00` | 216 | **Rotated `-4.74°` about Z** in raw STL |
| 21 | J5 | `AR4-MK5 STRUCT J5 Idler Tension Block.STL` | `15.00 × 40.00 × 5.00` | 500 | Natural (`Z = 0..5`) |
| 22 | J5 | `AR4-MK5 STRUCT J5 Bearing Post.STL` | `18.99 × 18.99 × 17.00` | 496 | **UPSIDE DOWN** (flange at `Z = 15.5..17.0`) |
| 23 | J6 | `AR4-MK5 STRUCT J6 Main Bearing Arm.STL` | `149.93 × 50.00 × 14.00` | 1,500 | Natural (`Z = 0..14`) |
| 24 | J6 | `AR4-MK5 STRUCT J6 Housing 35mm.STL` | `79.08 × 41.00 × 44.50` | 3,152 | Natural (`Ø35` bore along Z) |
| 25 | J6 | `AR4-MK5 STRUCT J6 Bearing Cap.STL` | `46.00 × 45.99 × 10.00` | 2,992 | Natural (`Z = 0..10`) |
| 26 | J6 | `AR4-MK5 STRUCT J6 Gripper Mount 8mm.STL` | `48.00 × 32.00 × 17.00` | 2,400 | **UPSIDE DOWN** (flange at `Z = 13.0..17.0`) |

*(Note: Manual p. 4 mentions "27 structural components" because Part 5 `J1 & J3 Motor Mount` is used in Qty 2—26 unique STL files total.)*

### 0.4 Complete List of Non-Structural `.STL` Files in Workspace (68 Files)
All `.STL` files under `stl_files/` that are **not** among the 26 structural parts:

#### A. Functional Spacers, Timing Pulleys, Covers & Sensor/Limit Brackets (Core Robot — 27 Files)
| Filename (relative to `stl_files/`) | Extents (mm) | WT | Faces | Functional Role |
|---|---|---|---:|---|
| `60t_timing_hub_pulley.stl` | `96.53 × 96.53 × 12.70` | True | 5,668 | Optional 3D-printable J1 60T XL driven pulley |
| `AR4-MK5 J2 Bearing Cover.STL` | `62.00 × 62.00 × 1.25` | True | 1,440 | Retains #30206 bearing in J2 Turret Housing |
| `AR4-MK5 J2 Motor Spacer Part 1.STL` | `76.77 × 74.46 × 23.20` | True | 4,232 | J2 NEMA 23 gearbox mounting spacer (lower/nested half) |
| `AR4-MK5 J2 Motor Spacer Part 2.STL` | `74.46 × 74.46 × 10.50` | **False** | 5,482 | J2 NEMA 23 gearbox mounting spacer (upper half — non-manifold mesh flag) |
| `AR4-MK5 J4 Timing Hub.STL` | `44.63 × 44.63 × 15.00` | True | 9,688 | J4 28T XL main-shaft timing pulley + thrust-stack recess |
| `AR4-MK5 J4 Spacer 3mm.STL` | `30.00 × 31.00 × 3.00` | True | 604 | J4 NEMA 11 tensioning spacer (3 mm option) |
| `AR4-MK5 J4 Spacer 4mm.STL` | `30.00 × 31.00 × 4.00` | True | 2,908 | J4 NEMA 11 tensioning spacer (4 mm standard) |
| `AR4-MK5 J4 Spacer 5mm.STL` | `30.00 × 31.00 × 5.00` | True | 604 | J4 NEMA 11 tensioning spacer (5 mm option) |
| `AR4-MK5 J5 Bearing Post Spacer.STL` | `22.00 × 22.00 × 3.50` | True | 1,440 | HK1612 axial spacer on J5 Bearing Post |
| `AR4-MK5 J5 Motor bracket.STL` | `26.50 × 53.00 × 10.00` | True | 820 | Auxiliary clip/bracket (`Ø61` curved outer lip, `5.50 mm` groove; not in MK5 BOM) |
| `AR4-MK5 J1 Magnet Mount.STL` | `30.00 × 15.66 × 5.50` | True | 5,256 | J1 Hall-effect magnet holder (bolts under J1 Platform) |
| `AR4-MK5 J2 Magnet Mount.STL` | `30.49 × 8.00 × 4.25` | True | 5,064 | J2 Hall-effect magnet holder (bolts to J2 Tension Ring) |
| `AR4-MK5 J3 Magnet Mount.STL` | `28.00 × 12.19 × 7.25` | True | 984 | J3 Hall-effect magnet holder (bolts to J4 Motor Mount arm) |
| `AR4-MK5 Sensor Mount 1.STL` | `43.00 × 20.00 × 8.95` | True | 830 | J1 3144 Hall sensor mount (bolts to J1 Turret flat) |
| `AR4-MK5 Sensor Mount 2.STL` | `20.00 × 40.00 × 3.00` | True | 4,024 | J2 3144 Hall sensor mount (bolts to J2 Turret Housing) |
| `AR4-MK5 Sensor Mount 3.STL` | `25.57 × 40.72 × 3.00` | True | 4,036 | J3 3144 Hall sensor mount (bolts to J2 Arm) |
| `AR4-MK5 J4 Limit Switch Mount.STL` | `38.35 × 35.90 × 10.00` | True | 36,004 | J4 micro-switch mount (bolts atop J4 Turret Housing) |
| `AR4-MK5 J6 Limit Switch Mount.STL` | `16.19 × 10.34 × 24.00` | True | 4,004 | J6 micro-switch mount (bolts to J6 Housing `+Y` face) |
| `AR4-MK5 J6 Limit Contact.STL` | `13.52 × 7.00 × 16.10` | True | 3,270 | J6 micro-switch striker (bolts to J6 Gripper Mount hub) |
| `AR4-MK5 J2 Cable Holder.STL` | `70.70 × 45.71 × 6.00` | True | 10,980 | Zip-tie harness guide (bolts atop J1 Platform preload holes) |
| `AR4-MK5 J2 Arm Cover Spacer.STL` | `81.46 × 290.98 × 20.05` | True | 41,356 | J2 Arm belt/wiring spacer (one-piece) |
| `AR4-MK5 J2 Side Cover.STL` | `60.00 × 290.98 × 6.00` | True | 37,566 | J2 Arm side cosmetic/safety cover (one-piece) |
| `AR4-MK5 J2 Side Cover Logo.STL` | `114.48 × 28.00 × 5.00` | True | 2,514 | J2 Side Cover inlaid logo |
| `AR4-MK5 J5 Side Plate.STL` | `192.00 × 50.00 × 6.00` | True | 14,072 | J5 Housing side cover backing plate |
| `AR4-MK5 J5 Side Spacer.STL` | `192.00 × 67.00 × 15.00` | **False** | 38,834 | J5 side belt/cable channel spacer (non-manifold mesh flag) |
| `AR4-MK5 J5 Side Cover.STL` | `192.00 × 50.00 × 6.00` | True | 45,510 | J5 side outer cover + J5 limit switch carrier |
| `AR4-MK5 J5 Side Cover Logo.STL` | `81.77 × 20.00 × 5.00` | True | 2,458 | J5 Side Cover inlaid logo |

#### B. Base Enclosures, Split-Bed Covers, Upgrade Kits, Grippers, Tools & Optional Add-Ons (41 Files)
| Category | Filename (relative to `stl_files/`) | Extents (mm) | WT |
|---|---|---|---:|
| Base Enclosure | `AR4-MK5 J1 Base Enclosure - Single Piece.STL` | `399.81 × 150.00 × 99.00` | True |
| Base Enclosure | `AR4-MK5 J1 Base Enclosure Front.STL` | `210.00 × 150.00 × 18.00` | True |
| Base Enclosure | `AR4-MK5 J1 Base Enclosure Rear.STL` | `198.00 × 150.00 × 99.00` | True |
| Base Enclosure | `AR4-MK5 J1 Base Enclosure.STL` | `198.00 × 150.00 × 99.00` | True |
| Base Enclosure | `AR4-MK5 J1 Base Enclosure Lid.STL` | `155.00 × 150.00 × 25.00` | True |
| Base Enclosure | `AR4-MK5 J1 Base Enclosure Tray.STL` | `146.00 × 36.00 × 150.00` | True |
| Base Enclosure | `AR4-MK5 J1 Base Enclosure Fan Cover.STL` | `80.00 × 60.00 × 18.00` | True |
| Split Covers | `AR4-MK5 J2 Arm Cover Spacer Lower.STL` / `Upper.STL` | `81.46 × 145.49 × 20.05` (×2) | True |
| Split Covers | `AR4-MK5 J2 Side Cover Lower.STL` / `Upper.STL` | `60.00 × 154.49 × 6.00` (×2) | True |
| Split Covers | `Large Parts Split for Smaller 3D printer/J2 Arm Cover Spacer Lower.stl` / `Upper.STL` | `81.46 × 145.49 × 20.05` (×2) | True |
| Split Covers | `Large Parts Split for Smaller 3D printer/J2 Side Cover Lower.STL` / `Upper.STL` | `60.00 × 162.81 × 6.00` (×2) | True |
| Aux Enclosure | `Auxilliary Enclosure/Auxiliary Enclosure.STL` | `189.00 × 150.00 × 78.00` | True |
| Aux Enclosure | `Auxilliary Enclosure/Auxiliary Lid.STL` | `155.00 × 150.00 × 6.50` | True |
| Travel Track | `AR4 travel track/bearing spacer large.STL` | `72.93 × 20.00 × 12.00` | True |
| Travel Track | `AR4 travel track/bearing spacer small.STL` | `62.00 × 20.00 × 15.50` | True |
| Travel Track | `AR4 travel track/block spacer.STL` | `48.00 × 47.00 × 6.00` | True |
| Travel Track | `AR4 travel track/drive mount.STL` | `80.00 × 30.00 × 60.00` | True |
| Travel Track | `AR4 travel track/template.STL` | `84.00 × 61.00 × 2.00` | True |
| Servo Gripper | `Servo Gripper/AR4_SG1_base.STL` | `60.00 × 37.80 × 26.40` | True |
| Servo Gripper | `Servo Gripper/AR4_SG1_carriage.STL` | `72.00 × 42.20 × 20.35` | True |
| Servo Gripper | `Servo Gripper/AR4_SG1_center_bar.STL` | `72.00 × 12.00 × 8.02` | True |
| Servo Gripper | `Servo Gripper/AR4_SG1_gear.STL` | `6.00 × 21.08 × 20.96` | True |
| Servo Gripper | `Servo Gripper/AR4_SG1_jaw1.STL` / `jaw2.STL` | `30.86 × 36.27 × 30.85` / `30.86 × 31.50 × 30.85` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 J1 Magnet Mount.STL` | `40.70 × 33.47 × 8.50` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 J1 Screw.STL` | `11.99 × 11.99 × 15.43` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 J2 Tension Ring.STL` | `76.00 × 75.91 × 8.25` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 Sensor Mount 1.STL` | `38.00 × 16.00 × 5.20` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 Sensor Mount 2.STL` | `34.61 × 46.95 × 3.20` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 Sensor Mount 3.STL` | `36.24 × 42.51 × 3.50` | True |
| MK4→MK5 Upgrade | `Upgrade MK4 to MK5 print files/AR4-MK4 to MK5 J3 Magnet Mount.STL` | `28.00 × 12.19 × 4.00` | True |
| Tools & Fixtures | `Block.STL` | `16.00 × 16.00 × 16.00` | True |
| Tools & Fixtures | `CF Cat6 Jacket Stripper.STL` | `74.45 × 30.00 × 14.00` | True |
| Tools & Fixtures | `Camera Mount.STL` | `72.20 × 157.13 × 70.00` | True |
| Tools & Fixtures | `pointer flange mount.STL` / `pointer.STL` / `pointer2.STL` | `47.92×32×75` / `20×20×65` / `20×20×40` | True |

### 0.5 Kinematic Chain Cross-Check (DH Spreadsheet vs. Manual vs. STL Stackups)
| Link Parameter | DH `.xlsm` | Manual p. 373 Drawing | Verified STL Assembly Stackup | Delta / Note |
|---|---:|---:|---:|---|
| `d1` (Base bottom → J2 axis) | `169.77 mm` | `169.78 mm` | `18.00` (Base Encl. Front) + `8.70` (J1 Base pocket) + `60.00` (J1 Housing) + `0.49` (bearing clearance) + `12.70` (J1 Platform) + `69.88` (J2 Housing) = **`169.77 mm`** | Exact (`0.01 mm` rounding on drawing) |
| `a1` (J1 axis → J2 axis) | `64.20 mm` | `64.20 mm` | Part 10 crescent center `Y = 64.20 mm` (`64.201`); Part 6 step `4.15` + J1 Platform `60.00` = `64.15 mm` (`+0.056` outer arc offset → `64.20 mm`) | `0.055 mm` minor offset in Part 6 bore vs outer arc |
| `a2` (J2 axis → J3 axis) | `305.00 mm` | `305.00 mm` | Part 7 (`J2 Arm`) exact bore C-C = **`305.00 mm`** | Exact (`0.000 mm`) |
| `d4` (J3 axis → J5 wrist center) | `222.63 mm` | `222.94 mm` | Part 14 front face `35.34` + J4 Timing Hub (`15.00` + `0.25` thrust stack) + J5 Housing rear to J6 Arm pivot (`58.00 + 114.00 = 172.00`) = **`222.59 mm`** | **`0.31 mm` discrepancy** between DH `.xlsm` (`222.63`) and PDF p. 373 (`222.94`) |
| `d6` (J5 pivot → J6 tool flange face) | `41.00 mm` | `41.00 mm` | Part 24 pivot-to-top `17.00` + motor shaft & Part 26 Gripper Mount (`17.00` height) = **`41.00 mm`** | Exact |

---

## 1. J1 — Base & Turret (Parts 1–5)

### Part 1: `AR4-MK5 STRUCT J1 Base Plate.STL`
- **Datum / Alignment:** Raw STL has front semicircle toward `+Y` and motor tail toward `-Y`. Rotated **`-90°` about Z** (raw `+Y → +X`, raw `-X → +Y`) and translated so **`(0, 0, 0)`** = J1 turret bore center on bottom face (`Z = 0`), front semicircle `+X`, motor tail `-X`.
- **Overall Envelope:** `X = [-170.00, +75.00]` (`245.00 mm` analytical; STL chord max `244.88 mm`), `Y = [-75.00, +75.00]` (`150.00 mm`), **`Z = [0.00, 12.70]` (`12.70 mm` / `0.500"` exact)**.

#### Outer Contour (`Z = 0.00..12.70`)
| Feature | Measured Value (mm / deg) | Notes |
|---|---|---|
| Plate thickness | **`12.70 mm`** | Exact (`0.500"`) |
| Front circular arc radius & center | **`R = 75.00 mm`** (`Ø150.00`) centered at **`(0.00, 0.00)`** | Spans `+102.19°` to `-102.19°` (`204.38°` total; tangent to tapered side walls) |
| Distance J1 center to flat rear edge | **`170.00 mm`** (`X = -170.00`) | Exact |
| Rear flat edge width (between corner fillets) | **`63.86 mm`** (`Y = -31.93` to `+31.93`) | Exact |
| Rear corner fillet radii & centers (`2×`) | **`R = 10.00 mm`** centered at **`(-160.00, ±31.93)`** | Tangent to `X = -170.00` and tapered walls (each spans `77.81°`) |
| Side wall taper angle (each side vs X-axis) | **`12.19°`** (`12.192°`; included angle **`24.38°`**) | Tangent from front `R = 75.00` at `(-15.84, ±73.31)` to rear `R = 10.00` at `(-162.11, ±41.70)`; projects to virtual sharp width **`80.00 mm`** (`Y = ±40.00`) at `X = -170.00` |

#### Turret Seat Pocket, Central Bore & Internal Mechanical Stop Tab
| Feature | Measured Value (mm / deg) | Notes |
|---|---|---|
| Turret seat pocket diameter & depth | **`Ø88.90 mm`** (`R = 44.45`) × **`4.00 mm` deep** | Enters top face `Z = 12.70`; floor at `Z = 8.70 mm`, centered at `(0.00, 0.00)` |
| Central through-bore diameter & Z-span | **`Ø65.00 mm`** (`R = 32.50`), `Z = 0.00..8.70` | Full `8.70 mm` floor thickness |
| Internal mechanical stop tab — angular position | Centered at **`180.00°`** (`-X` motor-tail side) | Stops `M6×14` SHCS protruding radially from J1 Spindle |
| Stop tab — Z-height / axial bounds | **`Z = 0.00..8.70 mm`** (`8.70 mm` tall) | Flush with pocket floor `Z = 8.70` and bottom face `Z = 0.00` (does NOT enter `Ø88.90` pocket) |
| Stop tab — inner radius & radial protrusion | Inner arc **`R = 25.50 mm`** (`7.00 mm` radial protrusion inward from `R = 32.50` bore) | Inner tip endpoints at `(-25.27, ±3.41)` (`±7.69°`, **`15.38°`** arc span, chord **`6.83 mm`**) |
| Stop tab — flank angles & root fillets | Straight flanks angled **`±19.00°`** from `-X` (`L = 5.35 mm` from `(-25.27, ±3.41)` to `(-30.33, ±5.15)`) + **`2× R = 2.00 mm`** root fillets centered at **`(-29.68, ±7.05)`** | Tangent to `R = 32.50` bore at `(-31.62, ±7.51)` (`±166.65°` → total tab root angular width `26.71°`) |

#### Motor Cutout Slot & All Hole Patterns
| Feature Group | Qty | Pattern / Coordinates `(X, Y)` mm | Hole / Slot Geometry (mm) | Entry Face & Z-Bounds | Function (Manual Ref) |
|---|---:|---|---|---|---|
| **Turret mounting holes** | 8 | **BCD `82.00`** (`R = 41.00`), start **`0.00°`**, `45.00°` spacing: `(±41.00, 0)`, `(0, ±41.00)`, `(±28.99, ±28.99)` | Thru **`Ø4.50`** (`Z = 4.00..8.70`), C-bore **`Ø8.00 × 4.00` deep** (`Z = 0.00..4.00`) | Bottom face `Z = 0.00` | `8× M4×10 SHCS` to J1 Turret Housing (p. 74) |
| **Motor cutout slot** | 1 | Center **`(-129.00, 0.00)`**; end-arc centers at **`(-134.00, 0.00)`** & **`(-124.00, 0.00)`** | Width **`37.00`** (`R = 18.50`), C-C stroke **`10.00`**, overall length **`47.00`** (`X = -152.50..-105.50`) | Through (`Z = 0.00..12.70`) | Clears J1 EG10 gearbox nose (`Ø36 mm`) + belt slide |
| **Motor mount tapped holes** | 4 | **`(-141.25, ±25.50)`**, **`(-116.75, ±25.50)`** (`ΔX = 24.50 × ΔY = 51.00`, centered at `(-129.00, 0.00)`) | **`Ø3.30`** thru (M4×0.7 tap) | Through (`Z = 0.00..12.70`) | `4× M4×20 SHCS` + washers for Part 5 (p. 77) |
| **Base anchor holes** | 4 | **`(+40.00, ±50.00)`**, **`(-60.00, ±50.00)`** (`ΔX = 100.00 × ΔY = 100.00`, centered at `(-10.00, 0.00)`) | **`Ø9.00`** thru (M8 clearance) | Through (`Z = 0.00..12.70`) | `4× M8` table anchor bolts (p. 66, 255) |
| **Secondary perimeter holes** | 2 | **`(0.00, +70.00)`**, **`(0.00, -70.00)`** (`ΔY = 140.00`) | **`Ø4.80`** thru (M4 clearance) | Through (`Z = 0.00..12.70`) | `2× M4×20` pan-head screws to J1 Base Enclosure Front (p. 66) |

---

### Part 2: `AR4-MK5 STRUCT J1 Turret Housing.STL`
> **[ORIENTATION TRAP]** The raw STL is exported **UPSIDE DOWN**: the `8×` base-plate mounting holes enter `Z = 60.00`, and the machined sensor flat runs `Z = 0.00..50.00` (which corresponds to the **top** `50.00 mm` once mounted upright on J1 Base Plate). Both **Mounted Upright** (`Z_mnt = 0` at base-plate mounting face) and **Raw STL** (`Z_raw = 60.00 - Z_mnt`) coordinates are given below.

- **Datum / Alignment:** Origin **`(0, 0, 0)`** = turret bore axis center on bottom mounting face (`Z_mnt = 0.00`, `Z_mnt = 60.00` top). Sensor flat faces **`-X` (`180°`)** (pointing toward rear motor tail per Manual p. 75).
- **Overall Envelope:** `Ø88.90 mm × 60.00 mm H` (STL chordal bbox `88.84 × 88.87 × 60.00 mm`).

| Feature | Measured Value (mm / deg) | Mounted Z-Bounds (`Z_mnt`) | Raw STL Z-Bounds (`Z_raw`) | Notes |
|---|---|---|---|---|
| Outer diameter | **`Ø88.90 mm`** (`R = 44.45`) | `0.00..60.00` | `0.00..60.00` | Exact match to J1 Base Plate `Ø88.90` pocket (`4.00 mm` engagement) |
| Total height | **`60.00 mm`** | `0.00..60.00` | `0.00..60.00` | Exact |
| Bottom `#32009` bearing bore | **`Ø75.00 mm`** × **`20.50 mm` deep** | `0.00..20.50` | `39.50..60.00` | Receives `#32009` outer race (`75 × 20.00 mm`) |
| Top `#32009` bearing bore | **`Ø75.00 mm`** × **`20.50 mm` deep** | `39.50..60.00` | `0.00..20.50` | Symmetric with bottom bore |
| Inner web / shoulder ID & thickness | **`Ø64.00 mm`** × **`19.00 mm` axial** | `20.50..39.50` | `20.50..39.50` | Sharp `90°` bearing seats |
| Top / bottom edge chamfers | **None (`0.00 mm`)** | — | — | Verified zero external/internal chamfer cones in STL |
| **`8×` Base mounting holes** | **BCD `82.00`** (`R = 41.00`), start **`0.00°`** (`45°` eq.), **`Ø3.30`** (M4 tap) × **`10.00 mm`** cylindrical depth (+ `0.99 mm` `118°` drill tip → `10.99 mm` total) | Enters **`Z_mnt = 0.00`** (`0.00..10.00`, tip `10.99`) | Enters `Z_raw = 60.00` (`50.00..60.00`, tip `49.01`) | Mates with Part 1 `8× M4×10 SHCS` |
| **Machined side flat (Hall sensor)** | Flat plane at **`X = -43.72 mm`** (`-43.724`, cut depth `0.73 mm` from `R = 44.45`), width **`16.00 mm`** (`Y = -8.00..+8.00`), height **`50.00 mm`** | `10.00..60.00` (top `50.00 mm`) | `0.00..50.00` | Faces rear (`-X`) toward motor tail (p. 75, 106) |
| **`2×` Radial Hall-sensor holes** | **`Ø2.50 mm`** (M3 tap), depth **`12.35 mm`** (breaks into `Ø64.00` internal web at `X = -31.37`), **`Y = ±5.05 mm`** (`10.10 mm` spacing) | **`Z_mnt = 22.17 mm`** (`22.165`) | `Z_raw = 37.835` | Mounts `AR4-MK5 Sensor Mount 1.STL` via `2× M3×14` pan-head screws (p. 106) |

---

### Part 3: `AR4-MK5 STRUCT J1 Spindle.STL`
> **[CRITICAL DISCREPANCY & ORIENTATION TRAP]**
> 1. **Raw STL is UPSIDE DOWN:** The `Ø50.00 × 15.00 mm` flange is at the **BOTTOM (pulley end)** in the assembled robot (confirmed on Manual p. 67, p. 74, p. 78 photos), NOT at the top! Below it sits a `Ø25.40 × 3.00 mm` centering spigot for the `60T XL` pulley.
> 2. **SOLID — NO HOLLOW BORE:** Despite common assumptions (and prompt check for hollow bore), the STL is **completely solid** (`0` central bore).

- **Datum / Alignment:** Origin **`(0, 0, 0)`** = spindle axis center on **bottommost spigot face** (`Z_mnt = 0.00` bottom → `Z_mnt = 83.20` top platform face; `Z_raw = 83.20 - Z_mnt`). Machined stop-screw flat faces **`+Y` (`+90.00°`)** (oriented forward toward robot front `+X` in assembly per Manual p. 72/74).
- **Overall Envelope:** `Ø50.00 mm × 83.20 mm H` (`50.00 × 49.49 × 83.20 mm` with flat).

| Feature | Measured Value (mm / deg) | Mounted Z-Bounds (`Z_mnt`) | Raw STL Z-Bounds (`Z_raw`) | Notes |
|---|---|---|---|---|
| **Bottom pulley-centering spigot** | **`Ø25.40 mm`** (`1.000"`) × **`3.00 mm`** tall | `0.00..3.00` | `80.20..83.20` | Centers `60T XL` timing pulley (`Ø25.40` bore) |
| **Lower flange OD & thickness** | **`Ø50.00 mm`** × **`15.00 mm`** thick | `3.00..18.00` | `65.20..80.20` | Seats lower `#32009` bearing cone on `Z_mnt = 18.00` shoulder |
| **Flange machined flat** | Distance from center **`24.50 mm`** (`24.495 mm` at `Y = +24.495`, cut `0.505 mm` deep), chord width **`10.00 mm`** (`X = -5.00..+5.00`), full flange height **`15.00 mm`** | `3.00..18.00` | `65.20..80.20` | Flat normal along `+Y` (`+90.00°`) |
| **Main bearing journal OD & length** | **`Ø44.98 mm`** (`44.983 mm`, `-0.017 mm` slip/light-press allowance for `Ø45 mm` `#32009`) × **`65.20 mm`** long | `18.00..83.20` | `0.00..65.20` | Single continuous diameter; zero steps, zero undercuts, zero chamfers |
| **Hollow through-bore** | **NONE (Solid shaft)** | — | — | Confirmed across all Z-slices |
| **`4×` Bottom pulley tapped holes** | **BCD `38.10 mm`** (`1.500"`, `R = 19.05`), angles **`±45.00°, ±135.00°`** (`(±13.47, ±13.47)`), **`Ø5.00`** (M6 tap) × **`15.00 mm`** cylindrical depth (+ `1.50 mm` `118°` tip → `16.50 mm`) | Enters **`Z_mnt = 3.00`** (`3.00..18.00`, tip `19.50`) | Enters `Z_raw = 80.20` (`65.20..80.20`, tip `63.70`) | `4× M6×14 SHCS` for `60T XL` pulley (p. 78) |
| **`5×` Top platform tapped holes** | **BCD `35.00 mm`** (`R = 17.50`), **uniform `72.00°` spacing** at angles **`+90.00°, +18.00°, -54.00°, -126.00°, +162.00°`**, **`Ø5.00`** (M6 tap) × **`10.00 mm`** cylindrical depth (+ `1.50 mm` `118°` tip → `11.50 mm`) | Enters **`Z_mnt = 83.20`** (`73.20..83.20`, tip `71.70`) | Enters `Z_raw = 0.00` (`0.00..10.00`, tip `11.50`) | Coordinates: `(0.00, +17.50)`, `(±16.64, +5.41)`, `(±10.29, -14.16)`; **`+90°` hole aligns directly with flange flat & stop cap-screw!** |
| **`1×` Radial side stop-screw hole** | **`Ø5.00 mm`** (M6 tap), depth **`20.00 mm`** (from `Y = +24.495` to `Y = +4.495`), axis at **`+90.00°`** (`+Y`, perpendicular to flange flat; `45°` between the two `+Y` pulley holes, `0°` aligned with top `+90°` platform hole) | **`Z_mnt = 12.50 mm`** (`9.50 mm` above pulley face `Z_mnt = 3.00`; `5.50 mm` below bearing shoulder `Z_mnt = 18.00`) | `Z_raw = 70.70` | `1× M6×14 SHCS` mechanical rotation stop engaging Part 1 stop tab (p. 67, 74) |

---

### Part 4: `AR4-MK5 STRUCT J1 Turret Platform.STL`
- **Datum / Alignment:** Raw STL has `Z_min = +0.44 mm` (shifted to `Z = 0.00`). Origin **`(0, 0, 0)`** = J1 spindle pocket center on bottom face (`Z = 0.00`). Rounded front faces `-Y`, rectangular J2-housing rear extends `+Y` (to `Y = +60.00`), J2 Motor Support edge is at `X = +38.45`, J2 Turret Housing sits on `-X` side (`X = -50.45..-8.85`).
- **Overall Envelope:** `X = [-50.45, +44.45]` (`94.90 mm`), `Y = [-44.45, +60.00]` (`104.45 mm`), **`Z = [0.00, 12.70]` (`12.70 mm` / `0.500"`)**.

#### Outer Contour & Spindle Pocket
| Feature | Measured Value (mm) | Notes |
|---|---|---|
| Plate thickness | **`12.70 mm`** | Exact (`0.500"`) |
| Asymmetric front arcs (`2×` quadrants) | Right quadrant: **`R = 44.45 mm`** centered at **`(0.00, 0.00)`** (`-90°` to `0°`, ends at `(+44.45, 0.00)`). Left quadrant: **`R = 44.45 mm`** centered at **`(-6.00, 0.00)`** (`-180°` to `-90°`, ends at `(-50.45, 0.00)`) | Connected at frontmost tangent by **`6.00 mm`** flat along `Y = -44.45` (`X = -6.00..0.00`) |
| Right-side notch / step at `Y = 0.00` | Steps inward **`6.00 mm`** from `X = +44.45` to `X = +38.45` along **`Y = 0.00`** | Sharp `90°` step (`0.00 mm` fillet) |
| Rear rectangular body | Width **`88.90 mm`** (`X = -50.45` to `+38.45`) × Length **`60.00 mm`** (`Y = 0.00` to `+60.00`) | All rear corners sharp `90°` (`0.00 mm` corner fillets) |
| J1 spindle recessed pocket | **`Ø45.00 mm`** × **`5.00 mm` deep**, centered at **`(0.00, 0.00)`** | Enters bottom face `Z = 0.00` (`Z = 0.00..5.00`); `7.70 mm` top web remains |

#### Vertical (`Z`-Axis) & Horizontal Edge (`X`/`Y`-Axis) Holes
| Feature Group | Qty | Exact Coordinates `(X, Y)` mm | Hole & C-Sink Specs (mm) | Entry Face & Z-Bounds | Function (Manual Ref) |
|---|---:|---|---|---|---|
| **J1 Spindle mounting holes** | 5 | **BCD `35.00`** (`R = 17.50`), `72°` uniform: `(0.00, +17.50)`, `(±16.64, +5.41)`, `(±10.29, -14.16)` | **`Ø6.60`** thru (`Z = 5.00..12.70`), no C-bore/C-sink | Through `7.70 mm` web above pocket | `5× M6×14 SHCS` into J1 Spindle (p. 72) |
| **Perimeter bearing-preload holes** | 4 | **BCD `52.70`** (`R = 26.35`): `(0.00, +26.35)`, `(0.00, -26.35)`, `(+26.35, +0.01*)`, `(-26.35, -0.01*)` | **`Ø3.30`** thru (M4 tap) | Through (`Z = 0.00..12.70`) | `4× M4×10` set screws (p. 73); top ends also mount `J2 Cable Holder` (`2× M4×8`, p. 154). *(`*` = exact STL Y `+0.009 / -0.010 mm`, minor CAD rounding)* |
| **Bottom J2 Turret Housing FHCS holes** | 3 | **`(-44.45, +6.00)`**, **`(-44.45, +30.00)`**, **`(-29.65, +22.00)`** | Thru **`Ø6.40`** (`Z = 3.60..12.70`), **`90°` C-sink `Ø13.60 × 3.60` deep** (`Z = 0.00..3.60`) | Bottom face `Z = 0.00` | `3× M6×18 FHCS` into J2 Turret Housing underside (p. 71) |
| **Extra: J1 Magnet Mount holes** *(not in user list)* | 2 | **`(-27.86, +40.92)`**, **`(-8.39, +48.79)`** (`R = 49.50` @ `+124.25°` & `+99.75°`, chord **`21.00 mm`**) | **`Ø2.50`** (M3 tap) × **`7.50 mm`** blind (+ `0.75 mm` `118°` tip) | Bottom face `Z = 0.00` (`Z = 0.00..7.50`) | `2× M3×10` pan-head screws for `J1 Magnet Mount` (p. 70) |
| **Rear-edge J2 Turret SHCS cross-holes** (`Y`-axis) | 2 | **`X = -44.45`**, **`X = -14.85`** (`ΔX = 29.60 mm`), **`Z = 6.35 mm`** | **`Ø5.00`** (M6 tap) × **`15.00 mm` deep** (`Y = 45.00..60.00`) | Rear edge **`Y = +60.00`** | `2× M6×20 SHCS` from front of J2 Turret Housing (p. 71) |
| **Side-edge J2 Motor Support FHCS cross-holes** (`X`-axis) | 3 | **`Y = +7.00, +30.00, +53.00`** (`23.00 mm` pitch, `46.00 mm` span), **`Z = 6.35 mm`** | **`Ø5.00`** (M6 tap) × **`15.00 mm` deep** (`X = 23.45..38.45`) | Right edge **`X = +38.45`** | `3× M6×18 FHCS` through J2 Motor Support (p. 127) |

---

### Part 5: `AR4-MK5 STRUCT J1 & J3 Motor Mount.STL` *(Qty 2 — Shared between J1 & J3)*
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = center pilot bore axis on bottom face (`Z = 0.00`), rear tension-screw edge at `Y = -25.00`.
- **Overall Envelope:** **`60.00 (X) × 50.00 (Y) × 6.35 (Z) mm`** (`X = [-30.00, +30.00]`, `Y = [-25.00, +25.00]`, `Z = [0.00, 6.35]` / `0.250"`). Sharp `90°` outer corners (`0.00 mm` fillets).

| Feature | Qty | Exact Specs & Coordinates (mm / deg) | Entry Face & Z-Bounds | Notes |
|---|---:|---|---|---|
| **Center pilot bore** | 1 | **`Ø25.00 mm`** centered at `(0.00, 0.00)` | Through (`Z = 0.00..6.35`) | Matches Stepperonline `EG10` / `EG50` `Ø25 mm` gearbox pilot boss |
| **Motor mounting FHCS holes** | 4 | **BCD `35.00 mm`** (`R = 17.50`), angles **`0°, 90°, 180°, -90°`**: `(±17.50, 0.00)`, `(0.00, ±17.50)` (`24.75 × 24.75 mm` diagonal square) | Thru **`Ø4.50`** (`Z = 2.45..6.35`), **`90°` C-sink `Ø9.40 × 2.45` deep** entering **`Z = 0.00`** | `4× M4×10 FHCS` into EG10/EG50 gearbox face (p. 76, 138) |
| **Elongated mounting slots** | 2 | Centered at **`X = ±25.50 mm`** (`51.00 mm` C-C, `4.50 mm` from `X = ±30` edges); arc centers at **`Y = -17.00`** & **`Y = +19.00`** | Width **`4.50 mm`** (`R = 2.25`), C-C stroke **`36.00 mm`**, total length **`40.50 mm`** (`Y = -19.25..+21.25`; `5.75 mm` from rear edge, `3.75 mm` from front edge). No recess/step. | Through (`Z = 0.00..6.35`); mates with `4× M4×20 SHCS` on J1 Base (`ΔY = 51.00`) and J2 Arm (`ΔX = 51.00`) |
| **Rear tension-screw holes** (`Y`-axis) | 2 | **`X = ±25.50 mm`** (`51.00 mm` spacing, coaxial with slots), **`Z = 3.18 mm`** (`3.175`, mid-plate) | **`Ø2.50 mm`** (M3 tap) × **`6.00 mm`** deep (`Y = -25.00..-19.00`, breaking cleanly into rear of slots) | Rear edge **`Y = -25.00`**; `2× M3×10` set screws (J1, p. 77) or `2× M3×14 SHCS` (J3, p. 138) |

---

## 2. J2 — Shoulder & Upper Arm (Parts 6–10)

### Part 6: `AR4-MK5 STRUCT J2 Turret Housing.STL`
- **Datum / Alignment:** Raw STL has mounting base vertical at `X = 0`. Rotated **`+90°` about Z** so the horizontal mounting base faces `-Y`, and translated so **`(0, 0, 0)`** = J2 bearing bore center on the `Z = 0` outer face (`+X` = rear of turret toward J1 center, `-X` = front drop-lip edge, `+Y` = up toward J2 axis, `Z = 0..41.60` = width along J2 axis).
- **Overall Envelope:** `X = [-38.05, +64.15]` (`102.20 mm`), `Y = [-82.58, +37.99]` (`120.57 mm`), **`Z = [0.00, 41.60]` (`41.60 mm` width)**.

#### Outer Profile, Taper Angles, Mounting Step & Corner Bevel
| Feature | Measured Value (mm / deg) | Notes |
|---|---|---|
| Upper circular end radius & center | **`R = 38.00 mm`** (`Ø76.00`) centered at **`(-0.06, -0.01)`** (`-0.056, -0.006`) | Spans `-165.00°` to `+18.97°` (`176.03°` over top). Tiny `0.056 mm` CAD offset vs bore `(0,0)` |
| Flat bottom mounting base (rests on J1 Platform top) | Plane **`Y = -69.88 mm`** (`-69.875`), length **`60.00 mm`** (`X = +4.15` to `+64.15` at `Z = 41.60`) | Distance J2 axis to J1 Platform top = **`69.88 mm`** |
| Front drop-lip step (wraps J1 Platform rear edge) | Vertical step face **`X = +4.15 mm`** (`+4.146`), drop depth **`12.70 mm`** to bottom face **`Y = -82.58 mm`** (`-82.575`), lip bottom length **`21.42 mm`** (`X = -17.27` to `+4.15`) | Matches J1 Platform `12.70 mm` thickness exactly; J2 axis to J1 Platform bottom = **`82.58 mm`** (matches Part 10 `82.57 mm`) |
| Front (`-X`) tapered wall | Tangent from `(-36.76, -9.84)` to `(-17.27, -82.58)`, length `75.30 mm`, angle **`15.00°` off vertical** (`-75.00°` / `+105.00°`) | Exact `15.00°` |
| Rear (`+X`) tapered wall | Tangent from `(+35.88, +12.35)` to `(+64.15, -69.88)`, length `86.95 mm`, angle **`18.97°` off vertical** (`-71.03°` / `+108.97°`) | Trimmed at lower `Z = 0` corner by oblique bevel below |
| **Rear-side oblique corner bevel** (`Z = 0` corner) | Plane normal `(+0.7809, 0.0000, -0.6247)` (`38.66°` from X = `atan2(20, 25)`), cutting **`20.00 mm` along X** (`X = +44.15..+64.15`) × **`25.00 mm` along Z** (`Z = 0.00..25.00`) | Truncates rear edge on `Z = 0` face from `X = 64.15` to `X = 44.15` (`Y = -69.88..-11.70`) for J1 clearance |

#### `#30206` Bearing Bores & All Holes
| Feature Group | Qty | Exact Coordinates & Pattern (mm) | Hole / Bore Geometry (mm) | Entry Face & Bounds | Notes / Manual Ref |
|---|---:|---|---|---|---|
| **Lower-Z `#30206` bearing bore** | 1 | Center `(0.00, 0.00)` | **`Ø62.00`** (`62.001`) × **`17.02 mm` deep** (`17.018`) | `Z = 0.00` (`Z = 0.00..17.02`) | **Asymmetric** (`+0.38 mm` deeper than `+Z` side); zero chamfers |
| **Upper-Z `#30206` bearing bore** | 1 | Center `(0.00, 0.00)` | **`Ø62.00`** (`62.001`) × **`16.64 mm` deep** (`16.637`) | `Z = 41.60` (`Z = 24.96..41.60`) | `#30206` bearing width is `17.25 mm` |
| **Central internal web** | 1 | Center `(0.00, 0.00)` | **`ID Ø55.02 mm`** (`55.016`) × **`7.95 mm` thick** (`7.945`) | `Z = 17.02..24.96` | Sharp `90°` shoulders |
| **Front SHCS mounting holes** (`X`-axis) | 2 | **`Y = -76.23`** (`-76.225`, `6.35 mm` below `Y = -69.88` step), **`Z = 6.00 & 35.60`** (`ΔZ = 29.60 mm`) | Thru **`Ø6.40`** (`X = -5.47..+4.15`, `9.62 mm` wall), C-bore **`Ø11.00`** entering sloped `-X` face (`X = -20.45..-5.47`, flat floor at `X = -5.47`) | Front sloped `-X` face | `2× M6×20 SHCS` into J1 Platform rear edge (p. 71) |
| **Bottom mounting tapped holes** (`Y`-axis) | 3 | **`(X = +34.15, Z = 35.60)`**, **`(X = +58.15, Z = 35.60)`**, **`(X = +42.15, Z = 20.80)`** *(rel. step `X = +4.15`: `30.00, 54.00, 38.00 mm`)* | **`Ø5.00`** (M6 tap) × **`10.00 mm`** blind (+ `1.50 mm` `118°` tip) | Bottom base **`Y = -69.88`** (`Y = -69.88..-59.88`) | Mates with `3× M6×18 FHCS` from J1 Platform underside (p. 71) |
| **Bearing-cover retainer M8 hole** (`Z`-axis) | 1 | **`(+31.18, -18.00)`** (`R = 36.00` @ **`-30.00°`** from J2 bore) | **`Ø6.80`** (M8 tap) × **`19.75 mm`** blind (+ `2.04 mm` `118°` tip) | **`Z = 41.60`** face (`Z = 21.85..41.60`) | `1× M8×14 SHCS` overlapping `J2 Bearing Cover` edge (p. 110) |
| **J2 Hall-sensor mount holes** (`Z`-axis) | 2 | **`(+34.29, -39.98)`**, **`(+10.05, -53.98)`** (`28.00 mm` C-C at `+30.00°` line) | **`Ø2.50`** (M3 tap) × **`7.50 mm`** blind (+ `0.75 mm` `118°` tip) | **`Z = 0.00`** face (`Z = 0.00..7.50`) | `2× M3×10` pan-head screws for `Sensor Mount 2` (p. 116) |

---

### Part 7: `AR4-MK5 STRUCT J2 Arm.STL`
- **Datum / Alignment:** Natural STL orientation (arm extends along `+Y`). Origin **`(0, 0, 0)`** = J2 bore center on bottom face (`Z = 0.00`), J3 bore center at **`(0.00, +305.00)`**.
- **Overall Envelope:** `X = [-37.99, +37.99]` (`76.00 mm` analytical), `Y = [-38.00, +335.00]` (`373.00 mm`), **`Z = [0.00, 12.70]` (`12.70 mm` / `0.500"`)**.

#### Outer Contour & J2 Underside Clearance Relief
| Feature | Measured Value (mm / deg) | Notes |
|---|---|---|
| **Exact J2–J3 center-to-center length** | **`305.00 mm`** (`Y = 0.00` to `Y = +305.00`) | Exact match to DH `a2 = 305.00 mm` |
| Plate thickness | **`12.70 mm`** | Exact (`0.500"`) |
| J2 circular end radius & center | **`R = 38.00 mm`** (`Ø76.00`) centered at `(0.00, 0.00)` | Extends to `Y = -38.00`; intersects `X = ±30.00` side walls at `Y = +23.32 mm` (`sqrt(38^2 - 30^2)`) |
| J3 circular end radius & center | **`R = 30.00 mm`** (`Ø60.00`) centered at `(0.00, +305.00)` | Extends to `Y = +335.00` (`180°` semicircle tangent to `X = ±30.00`) |
| Side wall profile | **Parallel vertical walls at `X = ±30.00 mm`** (**`60.00 mm` constant width**, **NO taper**) | Runs `Y = +23.32` to `Y = +305.00` (`L = 281.68 mm`) |
| **J2 end underside arcuate relief step** *(critical feature!)* | Depth **`8.00 mm`** (`Z = 0.00..8.00`, leaving `4.70 mm` upper lip at `Z = 8.00..12.70`). Steps outer radius inward from `R = 38.00` to **`R = 29.00 mm`** (`Ø58.00`) over an asymmetric arc from **`-125.00°` to `+17.00°`** (`142°` sector), blended by **`2× R = 4.50 mm`** inner concave fillets centered at **`(-19.22, -27.44)`** & **`(+32.04, +9.79)`** (`R_ctr = 33.50`) and **`2× R = 2.00 mm`** outer convex fillets centered at **`(-25.74, -25.17)`** & **`(+31.89, +16.70)`** (`R_ctr = 36.00`) | Provides rotational clearance around J2 Turret Housing / M8 bearing-cover retainer bolt! |

#### J2 End, J3 End, Motor Cutout & All Through-Holes (`Z = 0.00..12.70` — Zero Horizontal Edge Holes)
| Feature Group | Qty | Exact Coordinates / Pattern (mm) | Hole / Slot Geometry (mm) | Notes / Manual Ref |
|---|---:|---|---|---|
| **J2 center bore** | 1 | `(0.00, 0.00)` | **`Ø30.00`** thru (no step/chamfer) | Receives J2 Spindle `Ø30.00` journal |
| **J2 Spindle tapped holes** | 8 | **BCD `40.80`** (`R = 20.40`), start **`0.00°`** (`45°` eq.): `(±20.40, 0)`, `(0, ±20.40)`, `(±14.43, ±14.43)` | **`Ø3.30`** thru (M4 tap) — **NO countersinks on J2 Arm** | Countersinks are on J2 Spindle flange (`8× M4×10 FHCS`, p. 109) |
| **J3 center bore** | 1 | `(0.00, +305.00)` | **`Ø47.00`** thru (no thrust recess/step) | Receives `#30204` (`Ø47`) / J3 Bearing Cup alignment |
| **J3 Bearing Cup tapped holes** | 6 | **BCD `53.50`** (`R = 26.75`) around `(0, 305)`, angles **`±30°, ±90°, ±150°`**: `(0.00, 278.25)`, `(0.00, 331.75)`, `(±23.17, 291.63)`, `(±23.17, 318.38)` | **`Ø2.50`** thru (M3 tap) — **NO countersinks on J2 Arm** | Countersinks are on J3 Bearing Cup (`6× M3×20 FHCS`, p. 135) |
| **J3 Motor cutout slot** | 1 | Center **`(0.00, +79.02)`** (`79.022`); end-arc centers **`(0.00, +74.02)`** & **`(0.00, +84.02)`** (`225.98 mm` from J3) | Width **`37.00`** (`R = 18.50`), C-C stroke **`10.00`**, overall length **`47.00`** (`Y = 55.52..102.52`) | Clears J3 EG50 gearbox (`Ø36 mm`) + HTD-550 belt slide |
| **J3 Motor Mount tapped holes** | 4 | **`(±25.50, +66.77)`**, **`(±25.50, +91.27)`** (`ΔX = 51.00 × ΔY = 24.50`, centered on slot `Y = 79.022`; exact `X = ±25.502`) | **`Ø3.30`** thru (M4 tap) | `4× M4×20 SHCS` + washers for Part 5 (p. 140). *(Tension screws are in Part 5, not J2 Arm)* |
| **M8 Tapped hole** *(NOT on J2 Spindle!)* | 1 | **`(+14.40, +259.00)`** (`46.00 mm` below J3 center) | **`Ø6.80`** thru (M8 tap) | Verified on Manual p. 109 photo ("Make sure M8 tapped hole is oriented to the right side") — used as J2/J3 stop/fixture reference |
| **J3 Hall-sensor mount holes** | 2 | **`(-18.50, +239.25)`**, **`(+9.50, +239.25)`** (`ΔX = 28.00 mm`, centered at `X = -4.50`, `65.75 mm` below J3) | **`Ø2.50`** thru (M3 tap) | Mounts `Sensor Mount 3` (`2× M3×10`, Manual p. 147 photo — note manual text typo says "J2 Turret Housing"!) |
| **J2 Side Cover & Spacer holes** | 16 | **12 side-rail pairs** at **`X = ±26.75 mm`**, `Y = 74.02, 129.51, 186.11, 192.91, 249.51, 305.00`; **2 upper-tip** at **`(±3.30, +331.55)`** (`331.546`); **2 lower-end** at **`(-3.30, +47.48)`** (`47.477`) & **`(+3.40, +47.49)`** (`47.489` — `0.10 mm` CAD asymmetry) | **`Ø2.50`** thru (M3 tap) | `16× M3×30` pan-head screws securing `J2 Arm Cover Spacer` & `J2 Side Cover` (p. 165–166) |

---

### Part 8: `AR4-MK5 STRUCT J2 Spindle.STL`
> **[ORIENTATION TRAP & DISCREPANCY]**
> 1. Raw STL is exported **UPSIDE DOWN** (flange at `Z = 56.20..62.20`). Flipped `180°` about X below so flange outer face is `Z = 0.00`.
> 2. **ZERO RADIAL HOLES:** There is **NO radial M8 tapped hole** (nor any other radial hole) on J2 Spindle. The M8 hole mentioned on Manual p. 109 is on **Part 7 (`J2 Arm`)** at `(+14.40, +259.00)` (confirmed visually on PDF p. 109).

- **Datum / Alignment:** Origin **`(0, 0, 0)`** = spindle axis center on flange outer face (`Z = 0.00`), shaft extends along `+Z` to `Z = 62.20`, internal keyway faces **`-Y` (`-90.00°`)**.
- **Overall Envelope:** `Ø50.80 mm × 62.20 mm L` (exact `2.000"` flange OD).

| Feature | Measured Value (mm / deg) | Z-Bounds | Notes |
|---|---|---|---|
| **Flange OD & thickness** | **`Ø50.80 mm`** (`2.000"`) × **`6.00 mm`** thick | `0.00..6.00` | Circular, zero flats, zero chamfers |
| **Bearing journal shaft OD & length** | **`Ø30.00 mm`** × **`56.20 mm`** long (total `62.20 mm`) | `6.00..62.20` | Seats `(2) #30206` bearing cones (`Ø30 ID`); zero steps/undercuts |
| **Inner bore — flange-end clearance step** | **`Ø20.63 mm`** (`20.625` = `13/16"`) × **`38.10 mm`** (`1.500"`) deep | `0.00..38.10` | Unkeyed clearance pocket |
| **Inner bore — shaft-end keyed drive bore** | **`Ø14.02 mm`** (`14.021 mm`, `+0.021` slip allowance for `Ø14h7` gearbox shaft) × **`24.10 mm`** long | `38.10..62.20` | Couples to J2 `23HS22-2804D-YGS50-AR4` shaft |
| **Internal keyway** | Width **`5.00 mm`** (`X = -2.50..+2.50`), flat bottom at **`Y = -9.06 mm`** (`-9.059`, radial depth from `R = 7.01` bore = **`2.05 mm`**, total bore+keyway height = **`16.07 mm`** — clears key `<16 mm` per Manual p. 120), length **`24.10 mm`**, angle **`-90.00°`** (`-Y`) | `38.10..62.20` | Matches `5 mm` square key on `Ø14 mm` NEMA 23 gearbox shaft |
| **`8×` Flange FHCS holes** | **BCD `40.80 mm`** (`R = 20.40`), angles **`0°, 45°, 90°, ...`** (`±20.40, 0`; `0, ±20.40`; `±14.43, ±14.43`). Thru **`Ø4.80`** (`Z = 2.30..6.00`), **`90°` C-sink `Ø9.40 × 2.30` deep** | Enters **`Z = 0.00`** (`0.00..6.00`) | `8× M4×10 FHCS` into J2 Arm (p. 109) |
| **`6×` Shaft-end tension-ring holes** | **BCD `23.00 mm`** (`R = 11.50`), angles **`0°, ±60°, ±120°, 180°`** (`±11.50, 0`; `±5.75, ±9.96`, **`30°` off keyway**). **`Ø2.50`** (M3 tap) × **`12.00 mm`** cylindrical depth (+ `0.75 mm` `118°` tip) | Enters **`Z = 62.20`** (`50.20..62.20`, tip `49.45`) | `6× M3×10 FHCS` through J2 Tension Ring (p. 112) |
| **Radial holes (M8 or other)** | **NONE (`0` radial holes)** | — | Verified along X, Y, and arbitrary axes |

---

### Part 9: `AR4-MK5 STRUCT J2 Tension Ring.STL`
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = bore center on bottom/mating face (`Z = 0.00`), countersink face at `Z = 4.00`, keyway at **`-Y` (`-90.00°`)**.
- **Overall Envelope:** **`Ø76.00 mm × 4.00 mm` thick** (no chamfers).

| Feature | Qty | Exact Specs & Coordinates (mm / deg) | Entry Face & Z-Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| **Outer diameter & thickness** | 1 | **`Ø76.00 mm`** (`R = 38.00`) × **`4.00 mm`** thick | `Z = 0.00..4.00` | Matches J2 Turret & J2 Arm `Ø76.00` OD |
| **Center bore & keyway** | 1 | Bore **`Ø14.28 mm`** (`14.275` = `9/16"` clearance over `Ø14` shaft); keyway width **`5.00 mm`** (`X = ±2.50`), flat bottom at **`Y = -9.06 mm`** (`-9.0585`, radial depth **`1.92 mm`** from `R = 7.14`, total height **`16.20 mm`**), angle **`-90.00°`** | Through (`Z = 0.00..4.00`) | Aligns with J2 Spindle keyway (`Y = -9.059`, p. 112) |
| **Spindle FHCS holes** | 6 | **BCD `23.00 mm`** (`R = 11.50`), angles **`0°, ±60°, ±120°, 180°`** (`30°` from keyway): `(±11.50, 0.00)`, `(±5.75, ±9.96)`. Thru **`Ø3.60`** (`Z = 0.00..2.65`), **`90°` C-sink `Ø6.30 × 1.35` deep** | Enters **`Z = 4.00`** (`Z = 2.65..4.00`) | `6× M3×10 FHCS` into J2 Spindle (p. 112) |
| **Bearing preload tapped holes** | 4 | **BCD `37.00 mm`** (`R = 18.50`), angles **`0°, 90°, 180°, -90°`** (`0°` aligned with keyway): `(±18.50, 0.00)`, `(0.00, ±18.50)` | **`Ø3.30`** thru (M4 tap) | `4× M4×5` set screws pressing `#30206` inner cone (p. 112) |
| **Extra: J2 Magnet Mount holes** | 2 | **`(+33.52, +7.45)`** (`R = 34.33` @ `+12.53°`) & **`(+26.50, +21.83)`** (`R = 34.33` @ `+39.47°`), **`16.00 mm` chord spacing** | **`Ø2.05`** thru (M2.5 tap) | `2× M2.5×6` pan-head screws for `J2 Magnet Mount` (p. 118) |

---

### Part 10: `AR4-MK5 STRUCT J2 Motor Support.STL`
> **[CRITICAL VERIFICATION]** Contains **EXACTLY `3×` motor-mounting holes** (`Ø4.50` thru) on a `47.24 × 47.24 mm` square—the 4th corner lies inside the open crescent mouth (`+X/-Y` side) where the 4th `M4×45` screw is carried by `J2 Motor Spacer Part 1 & 2` (confirmed on Manual p. 125 photo).

- **Datum / Alignment:** Raw STL shifted in `Y` (`Y_min = 46.305`). Translated with zero rotation so **`(0, 0, 0)`** = bottom-left outer corner (`X = 0` mounting edge resting on J1 Platform, `Y = 0` lower edge aligned with J1 spindle axis), countersink face at `Z = 0.00`.
- **Overall Envelope:** **`122.56 (X) × 104.20 (Y) × 12.70 (Z) mm`** (`12.70 mm` / `0.500"` exact thickness; zero corner fillets).

#### Full 2D Outer Contour & Crescent Motor Cutout (CCW Vertex List from `(0, 0)`)
| Segment # | Type | Start `(X, Y)` → End `(X, Y)` mm | Length / Radius & Angles | Notes |
|---:|---|---|---|---|
| 1 | LINE | `(0.00, 0.00)` → `(+12.70, 0.00)` | `L = 12.70 mm`, `0.00°` | Bottom edge (matches J1 Platform `12.70` thickness) |
| 2 | LINE | `(+12.70, 0.00)` → `(+81.81, +21.99)` | `L = 72.52 mm`, **`+17.65°`** | Lower tapered strut edge |
| 3 | LINE | `(+81.81, +21.99)` → `(+61.99, +43.63)` *(continues to `(+59.32, +46.71)`)* | `L = 33.43 mm` total (`29.34` + `4.08` blend), **`+132.48°`** | Lower crescent mouth face (angled `-47.52°` parallel to upper jaw!) |
| 4 | ARC (Inner) | `(+59.32, +46.71)` → `(+104.87, +82.89)` | **`R = 29.10 mm`** (`Ø58.20`) centered at **`(+82.57, +64.20)`** (`82.569, 64.201`), spans **`-143.05°` CCW through `+90°` to `+39.97°`** (**`176.98°`** arc, open jaw faces `-47.5°` / `-51.5°`) | Clears NEMA 23 `YGS50` gearbox (`Ø58` body / `J2 Motor Spacer` `Ø59` ID). Center matches J2 axis (`X = 82.57`, `Y = 64.20` = DH `a1`)! |
| 5 | LINE | `(+104.87, +82.89)` → `(+122.56, +63.57)` | `L = 26.20 mm`, **`-47.52°`** | Upper crescent jaw face (jaw wall width `R_out - R_in = 10.90 mm`) |
| 6 | ARC (Outer) | `(+122.56, +63.57)` → `(+71.19, +102.55)` | **`R = 40.00 mm`** (`Ø80.00`) centered at **`(+82.57, +64.20)`**, spans **`-0.90°` to `+106.53°`** (**`107.43°`** arc) | Concentric with `J2 Motor Spacer` `Ø80.00` OD |
| 7 | LINE | `(+71.19, +102.55)` → `(0.00, +81.42)` | `L = 74.26 mm`, **`-163.47°`** (`+16.53°` slope) | Upper tapered strut edge (tangent to `R = 40.00`) |
| 8 | LINE | `(0.00, +81.42)` → `(0.00, 0.00)` | `L = 81.42 mm`, `-90.00°` | Rear vertical edge (sits flush with J1 Platform bottom) |

#### All Holes on J2 Motor Support (Zero Edge/Side-Drilled Holes)
| Feature Group | Qty | Exact Coordinates `(X, Y)` mm | Pattern / Spacing | Hole & C-Sink Specs (mm) | Notes / Manual Ref |
|---|---:|---|---|---|---|
| **Bottom J1 Platform FHCS holes** | 3 | **`(+6.35, +7.00)`**, **`(+6.35, +30.00)`**, **`(+6.35, +53.00)`** | `X = 6.35` (mid-`12.70`), `23.00 mm` pitch (`46.00 mm` span) | Thru **`Ø6.60`** (`Z = 3.00..12.70`), **`90°` C-sink `Ø12.60 × 3.00` deep** on **`Z = 0.00`** | `3× M6×18 FHCS` into J1 Platform `X = +38.45` edge (p. 127) |
| **J2 Motor mounting holes** | **3** | **`(+58.95, +40.58)`**, **`(+58.95, +87.82)`**, **`(+106.19, +87.82)`** *(exact: `58.947/106.191`, `40.579/87.823`)* | 3 corners of **`47.24 × 47.24 mm`** square (`47.244`, **BCD `66.81 mm`**, `R = 33.41` around `(82.57, 64.20)`) | **`Ø4.50`** thru (M4 clearance, no C-bore/step) | Receives 3 of the `4× M4×45` screws (`+0.10 mm` vs NEMA 23 `47.14 mm`; note `J2 Motor Spacer` uses `BCD 68.00` = `48.08 mm`!) |
| **Strut clearance / cable holes** | 3 | **`(+42.60, +29.85)`**, **`(+28.60, +54.10)`**, **`(+25.00, +41.42)`** | Asymmetric triangular cluster in web (`28.00 mm` between first two) | **`Ø8.00`** thru (no C-bore/step) | Weight-reduction / cable-tie / wire-routing holes |

---

## 3. J3 — Elbow (Parts 11–13)

### Part 11: `AR4-MK5 STRUCT J3 Bearing Cup.STL`
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = cup axis center on bottom face (`Z = 0.00`, countersink entry face), `#30204` bore opens at top (`Z = 15.00`).
- **Overall Envelope:** **`Ø60.00 mm × 15.00 mm H`** (zero chamfers anywhere).

| Feature | Qty | Measured Value (mm / deg) | Z-Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| Outer diameter & total height | 1 | **`Ø60.00 mm`** (`R = 30.00`) × **`15.00 mm`** tall | `0.00..15.00` | Matches J2 Arm J3 end `R = 30.00 mm` |
| `#30204` bearing race bore | 1 | **`Ø46.98 mm`** (`46.982 mm`, `-0.018 mm` press-fit allowance for `Ø47.00 mm` `#30204`) × **`11.00 mm` deep** | `4.00..15.00` | Enters `Z = 15.00` face; `#30204` total width is `15.25 mm` |
| Lower lip / shoulder ID & web thickness | 1 | **`ID Ø37.00 mm`** × **`4.00 mm`** thick | `0.00..4.00` | Sharp `90°` bearing seat |
| Chamfers / fillets | 0 | **None (`0.00 mm`)** | — | Verified zero chamfer cones |
| **Mounting FHCS holes** | 6 | **BCD `53.50 mm`** (`R = 26.75`), angles **`±30.00°, ±90.00°, ±150.00°`**: `(0.00, ±26.75)`, `(±23.17, ±13.38)`. Thru **`Ø3.60`** (`Z = 1.35..15.00`), **`90°` C-sink `Ø6.30 × 1.35` deep** | Enters **`Z = 0.00`** (`0.00..15.00`) | `6× M3×20 FHCS` into J2 Arm J3 end (p. 135) |

---

### Part 12: `AR4-MK5 STRUCT J3 Spindle.STL`
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = spindle axis center on bottom hub face (`Z = 0.00`, `#30204` / tension-ring end), upper J4-mounting face at `Z = 26.00`, internal keyway faces **`+Y` (`+90.00°`)**.
- **Overall Envelope:** **`Ø60.00 mm × 26.00 mm H`**.

#### Revolved Cross-Section Stack (Bottom `Z = 0.00` → Top `Z = 26.00`)
| Axial Zone (`Z` mm) | Height (mm) | Outer Diameter (OD) | Inner / Pocket Diameter (ID) | Geometric Detail & Role |
|---|---:|---|---|---|
| `0.00..14.35` | `14.35` | **`Ø20.00 mm`** (`20.001`) | `Ø8.00 mm` + keyway | `#30204` bearing cone journal (`Ø20 ID`); note `14.347` start of root fillet |
| `14.35..16.00` | `1.65` | **`R = 2.00 mm`** concave root fillet (`Ø20.00` → `Ø24.00` tangency on `Z = 16.00` shoulder) | `Ø8.00 mm` + keyway | Modeled as 7-segment revolved fillet (`rms = 0.0000`) |
| `16.00..16.50` | `0.50` | **`Ø34.80 mm`** (`R = 17.40`) | `Ø8.00 mm` + keyway | Central thrust hub protruding `0.50 mm` below outer rim (`AS3552` / `AXK3552` `Ø35 ID` centering boss!) |
| `16.50..20.00` | `3.50` | **`Ø60.00 mm`** outer rim (`R = 30.00`); inner hub stays **`Ø34.80 mm`** | **Annular thrust recess `ID Ø54.00 mm`** (`R = 27.00`) × **`3.50 mm` deep** (+ `6×` semicircular bolt-head clearance scallops **`Ø4.76 mm` (`3/16"`)** centered on the 6 perimeter J4 hole axes, cutting `0.88–1.28 mm` radially into the `Ø54.00` pocket wall!) | Receives `AXK3552 / AS3552` (`35 × 52 × 4.00 mm`) axial thrust stack; `0.50 mm` clearance below rim seats against J2 Arm face |
| `20.00..26.00` | `6.00` | **`Ø60.00 mm`** (`R = 30.00`) | `Ø8.00 mm` + keyway | Solid `6.00 mm` upper flange mounting J4 Turret Housing |

#### Bore, Keyway & All Holes on J3 Spindle
| Feature Group | Qty | Exact Coordinates / Pattern (mm / deg) | Hole Geometry (mm) | Entry Face & Bounds | Notes / Manual Ref |
|---|---:|---|---|---|---|
| **Center shaft bore & keyway** | 1 | Centered at `(0.00, 0.00)`. Bore **`Ø8.00 mm`** THRU (`Z = 0.00..26.00`). Keyway width **`2.00 mm`** (`X = ±1.00`), flat at **`Y = +5.00 mm`** (**`1.00 mm` radial depth** beyond `R = 4.00`, total height `9.00 mm`), angle **`+90.00°`** (`+Y`) | Through (`Z = 0.00..26.00`) | Through | Receives `Ø8 × 50 mm` keyed shaft + `2 × 2 mm` keystock (p. 135) |
| **Radial hub set-screw hole** (`Y`-axis) | 1 | **`X = 0.00`**, **`Z = 8.00 mm`**, angle **`+90.00°`** (`+Y`, **directly aligned on keyway center!**) | **`Ø2.50 mm`** (M3 tap), length `6.20 mm` (`Y = 3.80..10.00`, breaks into keyway flat at `Y = 5.00`) | `Ø20.00` journal OD at `+90.00°` | `1× M3×4` set screw locking `2×2` key & shaft (p. 135) |
| **Bottom retainer tapped holes** | 4 | **BCD `14.30 mm`** (`R = 7.15`), angles **`±45.00°, ±135.00°`**: `(±5.06, ±5.06)` (`5.056`) | **`Ø2.50 mm`** (M3 tap) × **`7.50 mm`** blind (+ `0.75 mm` `118°` tip) | Bottom hub face **`Z = 0.00`** (`0.00..7.50`, tip `8.25`) | `4× M3×10 FHCS` through J3 Tension Ring (p. 137) |
| **Top J4 perimeter holes — `2×` FHCS-mating** | 2 | **`(0.00, +25.50)`**, **`(0.00, -25.50)`** (`R = 25.50` @ `±90.00°`, `ΔY = 51.00`) | **`Ø3.30 mm`** (M4 tap) through `6.00 mm` top web (`Z = 20.00..26.00`) — **NO countersinks on J3 Spindle** | Top face **`Z = 26.00`** (breaks into `Ø4.76` scallops at `Z = 20.00`) | Receives **`2× M4×14 FHCS`** from J4 Turret Housing center C-sink holes (p. 167) |
| **Top J4 perimeter holes — `4×` SHCS-mating** | 4 | **`(±12.00, ±22.95)`** (`ΔX = 24.00 × ΔY = 45.90`; `R = 25.90` (`25.898`) @ `±62.40°, ±117.60°` — **non-uniform BCD!**) | **`Ø3.30 mm`** (M4 tap) through `6.00 mm` top web (`Z = 20.00..26.00`) — **NO counterbores on J3 Spindle** | Top face **`Z = 26.00`** (breaks into `Ø4.76` scallops at `Z = 20.00`) | Receives **`4× M4×10 SHCS`** from J4 Turret Housing outer C-bore holes (p. 167) |

---

### Part 13: `AR4-MK5 STRUCT J3 Tension Ring.STL` *(called "J3 Spindle Retainer" in Manual)*
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = bore center on bottom mating face (`Z = 0.00`), countersink face at `Z = 2.00`, keyway at **`+Y` (`+90.00°`)**.
- **Overall Envelope:** **`Ø31.75 mm` (`1.250"`) × `2.00 mm` thick** (zero chamfers).

| Feature | Qty | Exact Specs & Coordinates (mm / deg) | Entry Face & Z-Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| **Outer diameter & thickness** | 1 | **`Ø31.75 mm`** (`R = 15.875`) × **`2.00 mm`** thick | `Z = 0.00..2.00` | Exact `1.250"` stock OD |
| **Center bore & keyway** | 1 | Bore **`Ø8.00 mm`** THRU; keyway width **`2.00 mm`** (`X = ±1.00`), flat at **`Y = +5.00 mm`** (**`1.00 mm` radial depth** beyond `R = 4.00`), angle **`+90.00°`** | Through (`Z = 0.00..2.00`) | Exact match to J3 Spindle bore & keyway |
| **Mounting FHCS holes** | 4 | **BCD `14.30 mm`** (`R = 7.15`), angles **`±45.00°, ±135.00°`** (`45°` from keyway): `(±5.06, ±5.06)` (`5.056`). Thru **`Ø3.40`** (`Z = 0.00..0.55`), **`90°` C-sink `Ø6.30 × 1.45` deep** | Enters **`Z = 2.00`** (`0.55..2.00`) | `4× M3×10 FHCS` into J3 Spindle (p. 137) |

---

## 4. J4 — Forearm Roll (Parts 14–16)

### Part 14: `AR4-MK5 STRUCT J4 Turret Housing.STL`
> **[CRITICAL GEOMETRIC DETAIL]** The `Ø60.00 mm` circular base flange (J3 axis) is **NOT centered** under the `58.80 mm` upper bearing block! In the X-direction (along the J4 roll bore), the J3 axis sits **`23.46 mm`** (`23.459`) from the rear (`-X`, J5-motor side) face and **`35.34 mm`** (`35.341`) from the front (`+X`, J5-housing side) face—an offset of **`5.94 mm`** (`5.941 mm`) toward `-X` relative to the upper block midpoint. Both coordinate frames (`X_J3` relative to J3 Spindle axis and `X_Blk` relative to upper block midpoint) are listed below.

- **Datum / Alignment:** Natural STL orientation (J4 `B-1616` bore axis X-aligned, base flange bottom `Z = 0.00`). Primary origin **`(0, 0, 0)` = J3 Spindle axis** on bottom face `Z = 0.00` (`X_J3 = [-23.46, +35.34]`). Alternate block-centered X (`X_Blk = X_J3 - 5.941 = [-29.40, +29.40]`) is given alongside every feature.
- **Overall Envelope:** **`58.80 (X) × 60.00 (Y) × 45.40 (Z) mm`** (`Z = 0.00..45.40`).

#### Base Flange, Upper Block & J4 `B-1616` Bearing Bores
| Feature | Measured Value (mm) | Bounds (`X_J3` / `X_Blk`) | Notes |
|---|---|---|---|
| **Base flange contour & thickness** | Circular **`Ø60.00 mm`** (`R = 30.00`, centered at `X_J3 = 0, Y = 0`), thickness **`8.00 mm`** (`Z = 0.00..8.00`), clipped flush on rear `-X` face (`X_J3 = -23.46`, `6.54 mm` chord trim) and blended on front `+X` side into the `Y = ±18.70` block walls via **`2× R = 6.35 mm` (`0.250"`)** concave fillets centered at `X_J3 = +26.34, Y = ±25.05` (`X_Blk = +20.40, Y = ±25.05`) | `Z = 0.00..8.00` | Exact mate to Part 12 `Ø60.00` top face |
| **Upper rectangular block** | **`58.80 (X) × 37.40 (Y) × 45.40 (Z) mm`** (`Y = -18.70..+18.70`, `Z = 0.00..45.40`; height above `8.00 mm` flange = `37.40 mm` → square `37.40 × 37.40 mm` cross-section!) | `X_J3 = [-23.46, +35.34]` / `X_Blk = [-29.40, +29.40]` | Zero outer chamfers or fillets on block edges |
| **J4 bore centerline height** | **`Z = 26.70 mm`** above `Z = 0.00` (`Y = 0.00`, exact mid-height of the `37.40 mm` upper block: `8.00 + 18.70 = 26.70 mm`!) | `Y = 0.00, Z = 26.70` | Exact |
| **Front & Rear `B-1616` bearing bores (`2×`)** | **`ID Ø31.74 mm`** (`31.737 mm`, `-0.013 mm` press fit for `1-1/4" = 31.750 mm` `B-1616`) × **`25.40 mm` (`1.000"`) deep** each side | Rear: `X_Blk = [-29.40, -4.00]` (`X_J3 = [-23.46, +1.94]`); Front: `X_Blk = [+4.00, +29.40]` (`X_J3 = [+9.94, +35.34]`) | Symmetric within block; zero bore chamfers |
| **Internal central web** | **`ID Ø27.00 mm`** × **`8.00 mm` thick** (`58.80 - 2×25.40 = 8.00`) | `X_Blk = [-4.00, +4.00]` (`X_J3 = [+1.94, +9.94]`) | Clears `Ø25.40` J4 Main Shaft by `0.80 mm` radially |
| **Rear (`-X`) thrust-face clearance recess** | Recessed **`3.00 mm` deep** from rear face (`X_Blk = -29.40..-26.40`), leaving a raised concentric **`Ø39.00 mm` circular thrust boss** (`R = 19.50` centered at `(Y = 0, Z = 26.70)`, clipped flat at `Y = ±18.70` & `Z = 45.40` leaving `11.06 mm` flat strips) and a concentric **`Ø52.89 mm` (`R = 26.45`)** outer relief arc cutting the lower base flange (`Z = 0.25..8.00`, `Y = ±18.70`) | `X_Blk = [-29.40, -26.40]` (`X_J3 = [-23.46, -20.46]`) | Seats `J5 Motor Mount` `Ø40.00 × 3.40 mm` thrust pocket (`NTA1625` + `2× TRA1625`) on rear side (`-X`)! Front (`+X`) face is completely flat. |

#### All Mounting Holes on J4 Turret Housing
| Feature Group | Qty | Coordinates (`X_J3, Y` or `X_J3, Z`) | Block-Relative Coords (`X_Blk`) | Hole / C-Bore / C-Sink Specs (mm) | Entry Face & Function (Manual Ref) |
|---|---:|---|---|---|---|
| **Base flange — `4×` SHCS C-bore holes** (`Z`-axis) | 4 | **`(±12.00, ±22.95)`** (`R = 25.90` @ `±62.40°, ±117.60°`) | `X_Blk = +6.06 & -17.94`, `Y = ±22.95` | Thru **`Ø4.80`** (`Z = 0.00..5.00`), C-bore **`Ø8.00 × 3.00` deep** (`Z = 5.00..8.00`) | Top of flange **`Z = 8.00`**; `4× M4×10 SHCS` into J3 Spindle (p. 167) |
| **Base flange — `2×` FHCS C-sink holes** (`Z`-axis) | 2 | **`(0.00, ±25.50)`** (`R = 25.50` @ `±90.00°`) | `X_Blk = -5.94`, `Y = ±25.50` | Thru **`Ø4.80`** (`Z = 0.00..5.70`), **`90°` C-sink `Ø9.40 × 2.30` deep** (`Z = 5.70..8.00`) | Top of flange **`Z = 8.00`**; `2× M4×14 FHCS` into J3 Spindle (p. 167) |
| **Side J4 Motor Mount holes** (`Y`-axis) | 3 | **`(X_J3 = +29.44, Z = 5.90)`**, **`(+29.44, 39.40)`**, **`(-12.46, 39.40)`** *(rel. front `+X` face: `5.90, 5.90, 47.80`; rel. J4 axis `Z = 26.70`: `-20.80, +12.70, +12.70`; `ΔX = 41.90, ΔZ = 33.50`)* | `X_Blk = +23.50` (`Z = 5.90 & 39.40`), `X_Blk = -18.40` (`Z = 39.40`) | **`Ø3.30`** (M4 tap) × **`6.00 mm`** blind (+ `0.99 mm` `118°` tip) | Side face **`Y = -18.70`** (`Y = -18.70..-12.70`); `3× M4×10 SHCS` for Part 16 (p. 176) |
| **Extra: Top J4 Limit Switch Mount holes** (`Z`-axis) | 2 | **`(+1.04, +8.07)`**, **`(+11.19, -14.20)`** (`24.48 mm` spacing) | `(-4.90, +8.07)`, `(+5.25, -14.20)` | **`Ø2.50`** (M3 tap) × **`4.00 mm`** blind (+ `0.75 mm` `118°` tip) | Top face **`Z = 45.40`** (`Z = 41.40..45.40`); `2× M3×14` pan-head screws for `J4 Limit Switch Mount` (p. 210) |

---

### Part 15: `AR4-MK5 STRUCT J4 Main Shaft.STL`
> **[MAJOR STL-vs-MANUAL DISCREPANCY]**
> - **STL Mesh Measured:** `OD = 25.40 mm`, **`ID = 19.30 mm` (`19.304 mm`)**, **`wall thickness = 3.05 mm` (`3.048 mm` = `0.120"`)**, `L = 116.30 mm`.
> - **PDF Manual Drawing (p. 27 / printed p. 28):** Specifies McMaster-Carr `#1968T17` 2024 Al tubing **`1.00" (25.40 mm) OD × 0.035" (0.89 mm) wall`** (`ID = 23.62 mm`) × `116.30 mm L` **for 3D-printed/DIY builds**.
> - **Engineering Note:** Manual p. 168 instructs threading the `M4×10` set screw **"into J4 main shaft approx. 3 turns"** (`3 × 0.7 mm pitch = 2.1 mm`), which is physically impossible in a `0.89 mm` wall (only ~1.2 threads) and confirms the **aluminum parts kit uses the `0.120"` (`3.05 mm`) thick-wall tube modeled in the STL!** Model `ID = 19.30 mm` (`3.05 mm` wall) for the aluminum-kit CATIA model (or `ID = 23.62 mm` if reproducing the McMaster DIY tube).

- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = tube axis center on rear (`J5 Motor Mount` / `J4 Timing Hub`) end face (`Z = 0.00`), front (`J5 Housing`) end at `Z = 116.30`. All 3 holes lie on the **`-X` (`180.00°`)** side.
- **Overall Envelope:** **`Ø25.40 mm × 116.30 mm L`**.

| Feature | STL Measured (mm) | PDF p. 27 Drawing (mm) | Notes |
|---|---:|---:|---|
| Outer diameter (OD) | **`25.40 mm`** (`1.000"`) | `25.40 mm` (`1.00"`) | Exact match (slides in `B-1616` `1.00"` ID bearings) |
| Inner diameter (ID) | **`19.30 mm`** (`19.304`) | `23.62 mm` (`0.930"`) | **DISCREPANCY** (see callout above) |
| Wall thickness | **`3.05 mm`** (`3.048` = `0.120"`) | `0.89 mm` (`0.035"`) | **DISCREPANCY** (STL = heavy-wall aluminum kit tube) |
| Total length | **`116.30 mm`** | `116.30 mm` | Exact match |
| **Hole #1 (J5 Motor Mount index)** | **`Z = 18.00 mm`**, **`Ø3.30 mm`** (M4 tap), **SINGLE-WALL ONLY** (`-X` wall, `X = -12.70..-9.51`) | `18.00 mm`, `Ø3.30 mm` | Locks `J5 Motor Mount` rear set screw (p. 173) |
| **Hole #2 (J4 Timing Hub index)** | **`Z = 29.80 mm`**, **`Ø3.30 mm`** (M4 tap), **SINGLE-WALL ONLY** (`-X` wall, `X = -12.70..-9.51`) | `29.80 mm`, `Ø3.30 mm` | Aligns with `J4 Timing Hub` radial set screw (`25.30 mm` shaft-end to hub face + `4.50 mm` to hub set screw = `29.80 mm`, p. 168!) |
| **Hole #3 (J5 Housing index)** | **`Z = 109.30 mm`** (`7.00 mm` from front end!), **`Ø3.30 mm`** (M4 tap), **SINGLE-WALL ONLY** (`-X` wall, `X = -12.70..-9.51`) | `109.30 mm`, `Ø3.30 mm` | Matches Part 18 `J5 Housing` J4 set screw at `X = 7.00 mm` from rear face (`116.30 - 7.00 = 109.30 mm`, p. 188!) |
| **Relative angular orientation of 3 holes** | **`0.00°` (all 3 co-linear along the same `-X` generator line)** | Co-linear | **NOT through-both-walls** — single-wall drilled only! |
| Extra flats, chamfers, or end notches | **None (`0.00 mm`)** | None | Clean square-cut ends |

---

### Part 16: `AR4-MK5 STRUCT J4 Motor Mount - Limit Arm.STL`
- **Datum / Alignment:** Raw STL stands upright in `XZ` (thickness along `Y`). Rotated **`-90°` about X** (raw `X → X`, raw `Z → Y`, raw `-Y → Z`) and translated so **`(0, 0, 0)`** = bottom-left outer corner of main block on the SHCS counterbore entry face (`Z = 0.00`), arm extends along `+X` (`X = 35.00..68.00`, `Y = 0.00..11.80`), upper motor block occupies `X = 0.00..35.00, Y = 0.00..53.80`.
- **Overall Envelope:** **`68.00 (X) × 53.80 (Y) × 12.19 (Z) mm`** (`12.192 mm` = `0.480"` exact thickness).

#### L-Profile Outline & Longitudinal Arm Chamfer
| Feature | Measured Value (mm) | Bounds | Notes |
|---|---|---|---|
| Plate thickness | **`12.19 mm`** (`12.192 mm` = `0.480"`) | `Z = 0.00..12.19` | Exact |
| Main mounting block W × H | **`35.00 mm (X) × 53.80 mm (Y)`** | `X = [0.00, 35.00], Y = [0.00, 53.80]` | All 2D corners sharp `90°` (`0.00 mm` fillets) |
| Limit-arm extension L × H & offset | Extends **`+33.00 mm`** beyond block (`X = 35.00..68.00`, total `68.00 mm`) × **`11.80 mm`** tall (`Y = 0.00..11.80`, flush with bottom edge `Y = 0.00`) | `X = [35.00, 68.00], Y = [0.00, 11.80]` | Inner step at `(35.00, 11.80)` is sharp `90°` |
| **Longitudinal arm back-edge chamfer** | **`3.18 × 3.18 mm` (`0.125" × 45°`)** chamfer along the top-rear edge of the arm (`Y = 8.62..11.80`, `Z = 9.02..12.19`, normal `(0, +0.7071, +0.7071)`) | `X = [35.00, 68.00]` (`L = 33.00 mm`) | Relieves upper rear edge of arm on `Z = 12.19` face |

#### All Holes on J4 Motor Mount - Limit Arm
| Feature Group | Qty | Exact Coordinates `(X, Y)` or `(X, Z)` mm | Pattern / Spacing | Hole & C-Bore Specs (mm) | Entry Face & Notes (Manual Ref) |
|---|---:|---|---|---|---|
| **J4 Turret SHCS mounting holes** (`Z`-axis) | 3 | **`(6.00, 5.90)`**, **`(39.50, 5.90)`**, **`(6.00, 47.80)`** | L-pattern: `ΔX = 33.50`, `ΔY = 41.90` (exact match to Part 14!) | Thru **`Ø4.80`** (`Z = 7.00..12.19`), C-bore **`Ø8.00 × 7.00` deep** (`Z = 0.00..7.00`) | Enters **`Z = 0.00`**; `3× M4×10 SHCS` into J4 Turret Housing (p. 176) |
| **NEMA 11 (`ST-M3`) bracket holes** (`Z`-axis) | 4 | **`(8.50, 14.40)`**, **`(31.50, 14.40)`**, **`(8.50, 37.40)`**, **`(31.50, 37.40)`** *(±0.005 mm exact)* | **`23.00 × 23.00 mm`** square centered at `(20.00, 25.90)` | **`Ø2.50`** thru (M3 tap, full `12.19 mm`) | `4× M3×14 SHCS` through `ST-M3` + `J4 Spacer 4mm` (p. 177) |
| **Arm bottom-edge J3 Magnet Mount holes** (`Y`-axis) | 2 | **`X = 45.12`**, **`X = 53.12`** (`45.123, 53.123`; **`ΔX = 8.00 mm`**), **`Z = 6.10 mm`** (`6.095`, mid-thickness) | Centered `18.88 mm` from arm tip `X = 68.00` | **`Ø2.05`** (M2.5 tap) × **`6.35 mm` (`0.250"`)** blind (+ `0.62 mm` `118°` tip) | Bottom edge **`Y = 0.00`** (`Y = 0.00..6.35`); `2× M2.5×6` pan-head screws for `J3 Magnet Mount` (p. 176) |

---

## 5. J5 — Wrist Pitch (Parts 17–22)

### Part 17: `AR4-MK5 STRUCT J5 Motor Mount.STL`
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = cylinder axis center on **front thrust-recess / J4-housing-mating face (`Z = 0.00`)**; rear NEMA 17 J5 motor-mating face is at **`Z = 20.00 mm`**.
- **Overall Envelope:** **`Ø52.00 mm × 20.00 mm H`** (zero chamfers).

| Feature | Qty | Measured Value (mm / deg) | Entry Face & Z-Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| **Outer diameter & total height** | 1 | **`Ø52.00 mm`** (`R = 26.00`) × **`20.00 mm`** tall | `Z = 0.00..20.00` | Exact |
| **Thrust-bearing recess (`NTA1625` + `2× TRA1625`)** | 1 | **`ID Ø40.00 mm`** (`R = 20.00`) × **`3.40 mm` deep** | Enters **`Z = 0.00`** (`Z = 0.00..3.40`) | Encloses `TRA1625 (0.79) + NTA1625 (1.98) + TRA1625 (0.79) = 3.56 mm` (leaves `0.16 mm` axial running clearance to J4 Housing!) |
| **J4 Main Shaft bore** | 1 | **`ID Ø25.40 mm`** (`1.000"`) × **`16.60 mm` deep** (runs all the way through to rear motor face `Z = 20.00`) | `Z = 3.40..20.00` | **NO separate NEMA 17 pilot recess and NO internal web** — the `Ø25.40` bore opens directly onto the `Z = 20.00` motor face (clearing the NEMA 17 `Ø22.00` pilot boss) |
| **NEMA 17 motor mounting holes** | 4 | **`(±15.50, ±15.50)`** (`31.00 × 31.00 mm` standard NEMA 17 square; **BCD `43.84 mm`**, `R = 21.92`, angles `±45°, ±135°`). Thru **`Ø3.60`** (`Z = 7.50..20.00`, `12.50 mm` grip), C-bore **`Ø6.50 × 7.50` deep** (`Z = 0.00..7.50`, intersecting `Ø40.00` recess wall) | Enters **`Z = 0.00`** (`Z = 0.00..20.00`) | `4× M3×16 SHCS` into `17LS19-1684E-200G-AR4` motor (p. 171) |
| **Radial set-screw holes** (`X`/`Y`-axes) | 4 | **`Z = 10.00 mm`** (exact mid-height), angles **`0°, 90°, 180°, -90°`** (`45°` offset from NEMA 17 corner bolts) | **`Ø3.30 mm`** (M4 tap), through `13.30 mm` wall into `Ø25.40` bore | `4× M4×10` set screws locking J4 Main Shaft rear (1 indexes into `Z = 18.00` shaft hole, p. 173) |
| **Axial rim timing-lug hole** | 1 | **`(+22.78, +3.20)`** (**`R = 23.00 mm`**, angle **`+8.00°`** from `+X` radial set screw), **`Ø2.50 mm`** (M3 tap) × **`6.00 mm`** cylindrical depth (+ `0.75 mm` `118°` tip) | Enters **`Z = 0.00`** rim face (`Z = 0.00..6.00`, tip `6.75`) | `1× M3×6` button-head screw acting as J4 limit-switch timing lug (p. 171) |

---

### Part 18: `AR4-MK5 STRUCT J5 Housing.STL`
> **[MAJOR STL-vs-MANUAL DISCREPANCY]**
> The `2×` holes on the internal `Z = 35.00` shelf mounting the **J5 Idler Tension Block** at `(19.50, ±15.00)` measure **`Ø2.50 mm` (M3 tap)** in the STL—matching the BOM's **`M3×8 SHCS`** and Part 21's **`3.40 / 3.50 mm`** thru-slots (`M3` clearance; an `M4` bolt cannot fit through a `3.40 mm` slot!). **Manual p. 185 text erroneously states `(2) M4×8 socket head cap screws`** (an M4 typo carried over into the summary guide). Model **`M3`** tapped holes (`Ø2.50`) here!

- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = rear outer face (`X = 0.00`, J4-shaft entry), symmetric mid-plane (`Y = 0.00`), bottom outer face (`Z = 0.00`, J6 Main Bearing Arm mating face). Front `688Z` wall at `X = 107.70`, top rim cover face at `Z = 40.00`.
- **Overall Envelope:** **`107.70 (X) × 50.00 (Y) × 40.00 (Z) mm`** (`X = [0.00, 107.70]`, `Y = [-25.00, +25.00]`, `Z = [0.00, 40.00]`).

#### Outer Contour, Wall Thicknesses & Internal Pocket Architecture
| Feature | Measured Value (mm) | Bounds | Notes |
|---|---|---|---|
| **Outer box dimensions** | **`107.70 (X) × 50.00 (Y) × 40.00 (Z)`** | `X = [0, 107.70], Y = [-25, +25], Z = [0, 40]` | Exact |
| **Outer vertical corner fillets (`4×`)** | **`R = 10.00 mm`** centered at **`(10.00, ±15.00)`** & **`(97.70, ±15.00)`** | Full height `Z = 0.00..40.00` | `90°` corners |
| **Side wall thicknesses (`±Y`)** | **`5.00 mm`** each (`Y = ±20.00` to `±25.00`) | `Z = 5.00..40.00` | Constant thickness |
| **Front wall thickness (`+X`, `688Z` end)** | **`7.00 mm`** (`X = 100.70` to `107.70`) | `Z = 5.00..40.00` | Houses `688Z` bearing & front guide-rod bores |
| **Bottom floor thickness** | **`5.00 mm`** (`Z = 0.00` to `5.00`) | `X = [25.00, 100.70], Y = [-20, +20]` | Flat internal pocket floor at **`Z = 5.00 mm`** |
| **Rear solid boss (J4 shaft block)** | Thickness **`25.00 mm`** (`X = 0.00..25.00`), height **`Z = 0.00..35.00`** (flat horizontal shelf at **`Z = 35.00`** where Part 21 Tension Block sits!) | `X = [0.00, 25.00], Z = [0.00, 35.00]` | **NO separate intermediate divider wall** inside the main pocket! |
| **Rear upper rim wall (`Z = 35..40`)** | Steps back to thickness **`5.40 mm`** (`X = 0.00..5.40`), vertical height **`5.00 mm`** (`Z = 35.00..40.00`), **`2× R = 3.00 mm`** inner rear corner fillets centered at `(8.40, ±17.00)` + semicircular **`Ø5.00 mm` (`R = 2.50`)** wrench clearance notch centered at **`(7.00, 0.00)`** (coaxial with J4 shaft set screw!) | `Z = 35.00..40.00` | Creates `5.00 mm` deep recessed pocket (`X = 5.40..25.00, Y = ±20.00`) for Part 21 (`5.00 mm` thick) to sit flush with `Z = 40.00` |
| **Main internal cavity** | Length **`75.70 mm`** (`X = 25.00..100.70`) × Width **`40.00 mm`** (`Y = -20.00..+20.00`) × Depth **`35.00 mm`** (`Z = 5.00..40.00`); **`4× R = 2.00 mm`** vertical corner fillets centered at **`(27.00, ±18.00)`** (`Z = 5..35`) & **`(98.70, ±18.00)`** (`Z = 5..40`) | `X = [25.00, 100.70]` | Houses Part 19 `J5 Carrier` on lead screw & guide rods |

#### Horizontal Axial Bores (`X`-Axis)
| Feature | Qty | `(Y, Z)` Center (mm) | ID (mm) | Axial Bounds (`X` mm) | Depth / Notes |
|---|---:|---|---:|---|---|
| **Rear J4 Main Shaft bore** | 1 | **`(0.00, 20.00)`** | **`Ø25.40`** | `X = 0.00..25.00` | Through `25.00 mm` rear block (zero shoulder/step; J4 shaft slides flush to J4 Timing Hub, p. 188) |
| **Front `688Z` bearing bore** | 1 | **`(0.00, 20.00)`** | **`Ø16.00`** | `X = 100.70..107.70` | Through `7.00 mm` front wall (no internal lip/step; `688Z` `8×16×5 mm` locked by top set screw, p. 187) |
| **Diagonal `Ø3 mm` guide-rod bores** | 2 | **Lower `+Y`: `(+14.00, 11.00)`**; **Upper `-Y`: `(-14.00, 29.00)`** (`ΔY = 28.00, ΔZ = 18.00`, diagonal C-C = **`33.29 mm`**) | **`Ø3.00`** | Rear: `X = 0.00..25.00` (`25.00 mm`); Front: `X = 100.70..107.70` (`7.00 mm`) | Through BOTH front & rear walls; coaxial with Part 19 brass bushings (`±9.00, ±14.00`)! |

#### All Vertical (`Z`-Axis) & Side (`Y`-Axis) Fastener & Set-Screw Holes
| Feature Group | Qty | Exact Coordinates `(X, Y)` or `(X, Z)` mm | Diameter & Depth (mm) | Entry Face & Bounds | Function (Manual Ref) |
|---|---:|---|---|---|---|
| **Top-rim side cover holes** (`Z`-axis) | 8 | **Rear pair:** **`(2.90, ±12.00)`** (`24.00` spacing); **Side rails (6×):** **`(13.85, ±22.50)`**, **`(53.85, ±22.50)`**, **`(93.85, ±22.50)`** (`40.00 mm` X-pitch, `45.00 mm` Y-span) | **`Ø2.50`** (M3 tap) × **`7.50 mm`** blind (+ `0.75 mm` `118°` tip) | Top rim **`Z = 40.00`** (`Z = 32.50..40.00`) | `8× M3×25` pan-head screws for `J5 Side Plate / Spacer / Cover` (p. 205) |
| **Bottom J6 Main Bearing Arm holes** (`Z`-axis) | 6 | **`(58.00, ±17.00)`**, **`(78.00, ±17.00)`**, **`(98.00, ±17.00)`** (`20.00 mm` X-pitch × `34.00 mm` Y-span) | **`Ø3.30`** (M4 tap) through `5.00 mm` floor | Bottom **`Z = 0.00`** (`Z = 0.00..5.00`) | `6× M4×18 FHCS` from Part 23 J6 Arm (p. 189) |
| **J5 Idler Tension Block shelf holes** (`Z`-axis) | 2 | **`(19.50, +15.00)`**, **`(19.50, -15.00)`** (`30.00 mm` Y-span — exact match to Part 21 slots!) | **`Ø2.50`** (**M3 tap!**) × **`5.00 mm`** blind (+ `0.75 mm` `118°` tip; `-Y` tip slightly breaks into upper guide-rod bore at `Z = 29.50`!) | Shelf **`Z = 35.00`** (`Z = 30.00..35.00`) | `2× M3×8 SHCS` securing Part 21 (**manual p. 185 says M4 in error!**) |
| **J4 Main Shaft set-screw hole** (`Z`-axis) | 1 | **`(7.00, 0.00)`** | **`Ø3.30`** (M4 tap) through `2.30 mm` top bridge (`Z = 32.70..35.00`) into `Ø25.40` bore | Shelf **`Z = 35.00`** (accessed via `Ø5.00` rim notch) | `1× M4×10` set screw indexing into J4 Shaft `Z = 109.30` hole (p. 188) |
| **`688Z` bearing set-screw hole** (`Z`-axis) | 1 | **`(104.20, 0.00)`** (`3.50 mm` from front face = wall mid-thickness) | **`Ø2.50`** (M3 tap), `12.10 mm` deep (`Z = 27.90..40.00`) breaking into `Ø16.00` bore | Top rim **`Z = 40.00`** | `1× M3×6` set screw locking `688Z` bearing (p. 187) |
| **Upper guide-rod set-screw hole** (`Z`-axis) | 1 | **`(104.20, -14.00)`** | **`Ø2.50`** (M3 tap), `13.50 mm` deep (`Z = 26.50..40.00` + `118°` tip), intersects `Ø3.00` rod at `Z = 29.00` | Top rim **`Z = 40.00`** | `1× M3×6` set screw locking upper `Ø3×85` rod (p. 184) |
| **Lower guide-rod set-screw hole** (`Y`-axis) | 1 | **`(X = 22.50, Z = 11.00)`** (`2.50 mm` from rear inner pocket wall) | **`Ø2.50`** (M3 tap), `14.00 mm` deep (`Y = +11.00..+25.00` + `118°` tip), intersects `Ø3.00` rod at `Y = +14.00` | **`+Y = +25.00`** outer side wall | `1× M3×6` set screw locking lower `Ø3×85` rod (p. 183) |

*(Note: Zero side cutouts/slots or limit-switch mounting holes exist on Part 18—the J5 limit switch mounts inside `AR4-MK5 J5 Side Cover.STL` per Manual p. 194.)*

---

### Part 19: `AR4-MK5 STRUCT J5 Carrier.STL`
> **[ORIENTATION DISCOVERY]** In the raw STL, the entire carrier is rotated **`-0.7325°` about Z** relative to its guide-rod and belt-clamp datum! Rotating the STL **`+0.7325°` about Z** snaps:
> - Both `Ø7.00 mm` brass bushing bores to **EXACT `(±9.000, ±14.000)`** (`ΔX = 18.00, ΔY = 28.00`, matching Part 18 J5 Housing's `ΔZ = 18.00, ΔY = 28.00` guide rods with `0.000 mm` error!).
> - The belt-clamp arm tip & top faces to **EXACT `0.00° / 90.00° / 180.00°`**.
> - Note: The carrier's outer perimeter block faces sit at a tiny **`+0.51°` (`-0.22°` raw)** residual angle relative to the bushing/arm datum (`[LOW CONFIDENCE / MINOR CAD SKEW]` — for clean CATIA modeling, sketch the outer block walls square at `0°/90°` using the exact perpendicular offsets `d` below).

- **Datum / Alignment:** Rotated **`+0.7325°` about Z** from raw STL, origin **`(0, 0, 0)`** = lead-screw bore center on bottom face (`Z = 0.00`), POM nut pocket opens at top (`Z = 20.00`), belt-clamp arm extends along **`-X`**.
- **Overall Envelope (aligned):** `X = [-34.10, +14.52]` (`48.62 mm`), `Y = [-19.32, +19.28]` (`38.60 mm`), **`Z = [0.00, 20.00]` (`20.00 mm` exact height)**.

#### 2D Outer Contour & Belt-Clamp Arm Geometry
| Feature | Measured Value (mm / deg) | Notes |
|---|---|---|
| **Main block envelope** (`Z = 0..20`) | Width **`X ≈ -19.07 to +14.38 mm`** (`33.45 mm`), Height **`Y ≈ -19.17 to +19.16 mm`** (`38.33 mm`, upper-left shelf stepped down to **`Y = +14.24 mm`** for `X < 0.00` clearing belt/idler!) | Fits inside J5 Housing `40.00 × 35.00 mm` internal cavity with `~0.83 mm` radial wall clearance (`0.51°` minor skew on outer straight walls in raw CAD) |
| **3 Outer corner `45°` chamfers** | **`3.00 × 3.00 mm`** (`L = 4.24 mm` @ `45°`) at corners `(+14.38, -19.17)`, `(+14.38, +19.16)`, and `(-19.07, +14.24)` | Clears J5 Housing `R = 2.00` internal fillets |
| **2 Oblique set-screw mounting faces** | Lower-left face (`-X/-Y` corner): normal **`-165.00°`** (`15.00°` off vertical, `L = 6.34 mm`, `d = 21.71 mm` from origin). Upper step diagonal (`+Y` step from `Y = 14.24` to `19.16`): normal **`+160.73°`** (`+160.00°` raw, `L = 5.24 mm`, `d = 4.70 mm`) | Perpendicular entry pads for the `4×` brass-bushing set screws |
| **Belt-clamp arm protrusion** | Protrudes **`15.00 mm`** in `-X` from main body (`X = -19.10` to **`-34.10 mm`**), axial height **`10.00 mm`** (**`Z = 10.00..20.00`**), arm Y-bounds **`Y = -12.55` to `-0.13 mm`** (`12.42 mm` deep in Y) | Fits `150XL037` belt (`9.53 mm` / `3/8"` wide) and Part 20 clamp (`15.05 × 10.00 mm`) |
| **Molded XL belt-tooth grooves on arm** (`-Y` face) | **2 horizontal trapezoidal XL grooves** spanning full arm length (`X = -34.10..-19.10`) on the `-Y` face (`Y ≈ -12.25 mm` crest → **`Y ≈ -10.98 mm` root**, groove depth **`1.27 mm`** = standard XL tooth height!), centered at **`Z = 12.45 mm`** and **`Z = 17.53 mm`** (**`5.08 mm` = `0.200"` exact XL pitch!**; root flat `~1.15 mm` wide, `50°` included flank angle, `R ≈ 0.30 mm` fillets) | Interlocks teeth of `150XL037` belt against Part 20 backing clamp (`[COARSER FACETS]` on tiny tooth fillets `rms = 0.02–0.04 mm`) |
| **Belt-clamp screw hole** (`Y`-axis) | Axis at **`X = -28.60 mm`** (**`5.50 mm` from arm tip `X = -34.10`** — exact match to Part 20's `X = 5.50 mm` hole!), **`Z = 15.00 mm`** (exact center between the two XL tooth grooves). **`Ø6.00 mm` C-bore** from back face `Y = -0.13` to `Y = -8.25` (**`8.12 mm` deep**), **`Ø3.30 mm` thru** from `Y = -8.25` to toothed face `Y = -12.55` (`4.30 mm` wall) | Receives `1× M3×8 SHCS` from `+Y` side through drilled `150XL` belt into Part 20 M3 clamp (p. 202) |

#### Lead-Screw Nut Pocket, Brass Bushing Bores & Set Screws
| Feature Group | Qty | Exact Aligned Coordinates `(X, Y)` mm | Geometry (mm / deg) | Entry Face & Bounds | Notes / Manual Ref |
|---|---:|---|---|---|---|
| **POM lead-screw nut pocket** | 1 | `(0.00, 0.00)` | **`Ø25.50 mm`** (`+0.10` clearance for `1.00"` POM flange) × **`4.00 mm` deep** | Top **`Z = 20.00`** (`Z = 16.00..20.00`) | Receives `17LS19` POM nut (`Ø25.40 × 3.81 mm` flange) |
| **Lead-screw / nut barrel thru-bore** | 1 | `(0.00, 0.00)` | **`Ø12.70 mm`** (`0.500"`) thru `16.00 mm` web | `Z = 0.00..16.00` | Fits `Ø12.70` (`0.500"`) POM nut cylindrical barrel |
| **POM nut mounting tapped holes** | 3 | **BCD `19.05 mm` (`0.750"`**, `R = 9.525`), `120.00°` spacing at **`+90.51°, -29.49°, -149.49°`** (`+89.78°` raw → nominal `+90°, -30°, -150°`!): `(-0.09, +9.53)`, `(+8.29, -4.69)`, `(-8.21, -4.84)` | **`Ø2.50 mm`** (M3 tap) full depth `16.00 mm` (`Z = 0.00..16.00`) | Pocket floor `Z = 16.00` (thru to `Z = 0.00`) | `3× M3×10 FHCS` through countersunk POM nut (p. 180) |
| **Brass bushing bores** | 2 | **`(+9.00, +14.00)`** & **`(-9.00, -14.00)`** (`ΔX = 18.00, ΔY = 28.00`, diagonal C-C = **`33.29 mm`**) *(Raw STL: `(±9.18, ±13.88)`)* | **`Ø7.00 mm`** THRU (`Z = 0.00..20.00`, `20.00 mm` deep) | Through | Press-fit `(2) 3×7×20 mm` brass bushings (p. 180) |
| **Radial bushing set-screw holes** (`4×` oblique) | 4 | **Lower bushing pair (`2×`)** at **`Z = 4.00 & 16.00 mm`**: axis normal to `-165.00°` face (**`+15.00°`** aligned / `+14.27°` raw), length `6.12 mm` breaking into `(-9, -14)` bore. **Upper bushing pair (`2×`)** at **`Z = 4.00 & 16.00 mm`**: axis normal to `+160.73°` face (**`-19.27°`** aligned / `-20.00°` raw), length `5.31 mm` breaking into `(+9, +14)` bore | **`Ø2.50 mm`** (M3 tap), `12.00 mm` vertical spacing (`4.00 mm` from top/bottom faces) | Respective oblique side faces | `4× M3×4` set screws locking brass bushings (p. 180) |

---

### Part 20: `AR4-MK5 STRUCT J5 Belt Carrier Clamp.STL`
> **[ORIENTATION & TAPER VERIFICATION]** Raw STL is rotated **`-4.74°` (`-4.738°`) about Z** (producing the deceptive raw bounding box `15.26 × 4.44 × 10.00 mm`). When rotated **`+4.738°` about Z** to align its flat datum faces with X/Y, its 2D plan is a **true rectangle** (`90.00°` corners—NOT tapered in XY!), with only a tiny **`0.33°` draft taper in Z** on one long face (`3.204 mm` at `Z = 0` → `3.148 mm` at `Z = 10`, nominal **`3.18 mm` = `1/8"`** stock).

- **Datum / Alignment:** Rotated **`+4.738°` about Z** from raw STL, origin **`(0, 0, 0)`** = bottom-left corner of flat back face (`Y = 0`), length along `+X`, thickness along `+Y`, height along `+Z`.
- **Overall Envelope (aligned):** **`15.05 (X) × 3.18 (Y, nom.) × 10.00 (Z) mm`** (`15.048 × [3.148..3.204] × 10.000 mm`).

| Feature | Measured Value (mm / deg) | Notes |
|---|---|---|
| **2D Plan shape & vertices (at `Z = 0.00`)** | Rectangle **`(0.00, 0.00)`, `(15.05, 0.00)`, `(15.05, 3.20)`, `(0.00, 3.20)`** (`90.00°` corners, `L = 15.05 mm`) | At `Z = 10.00`: Y-thickness narrows by `0.056 mm` to `3.15 mm` (`3.148`; **`0.33°`** draft angle on `+Y` face — nominal `3.18 mm` / `1/8"` flat bar) |
| **Height** | **`10.00 mm`** (`Z = 0.00..10.00`) | Matches Part 19 belt-clamp arm `10.00 mm` height |
| **Steps, grooves, or teeth** | **NONE** (completely smooth flat bar) | Belt teeth engage Part 19 arm; Part 20 presses smooth back of `150XL` belt |
| **Clamp screw hole (`Y`-axis)** | **`X = 5.50 mm`** from `X = 0` end (**off-center** by `2.02 mm` — `5.50 mm` from one end, `9.55 mm` from opposite end!), **`Z = 5.00 mm`** (mid-height), **`Ø2.50 mm`** (M3 tap) thru `Y = 0..3.18` | Matches Part 19's `X = -28.60 mm` (`5.50 mm` from arm tip!) `M3×8 SHCS` bore exactly! |

---

### Part 21: `AR4-MK5 STRUCT J5 Idler Tension Block.STL`
> **[CAD ASYMMETRY FLAG]** The two open tensioning slots have an intentional/accidental **`0.10 mm` width asymmetry** in the raw STL: the lower slot (`Y = 5.00`) measures **`3.50 mm`** wide, while the upper slot (`Y = 35.00`) measures **`3.40 mm`** wide. Both top counterbore slots are symmetric at **`6.50 mm`** wide (`M3` SHCS head clearance — confirming `M3×8 SHCS` rather than manual p. 185's erroneous `M4×8` callout!).

- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = open-slot edge (`X = 0`) × lower side edge (`Y = 0`) on bottom face (`Z = 0.00`).
- **Overall Envelope:** **`15.00 (X) × 40.00 (Y) × 5.00 (Z) mm`** (`X = [0, 15]`, `Y = [0, 40]`, `Z = [0, 5]`).

| Feature | Qty | Exact Measured Specs & Coordinates (mm) | Z-Bounds | Notes |
|---|---:|---|---|---|
| **Outer block & corner radii** | 1 | **`15.00 × 40.00 × 5.00 mm`**; **`2× R = 3.00 mm`** corner fillets on `+X` outer edge centered at **`(12.00, 3.00)`** & **`(12.00, 37.00)`** (`X = 0` corners are sharp `90°`) | `0.00..5.00` | Fits `40.00 mm` wide × `5.00 mm` deep shelf pocket inside J5 Housing |
| **Open tensioning slots — lower thru section** | 2 | Enter open **`X = 0.00`** edge; semicircular closed end-arcs centered at **`(10.50, 5.00)`** & **`(10.50, 35.00)`** (**`30.00 mm` C-C**, `5.00 mm` from `Y = 0 / 40` edges, `10.50 mm` stroke from `X = 0`). Width: **`3.50 mm`** (`Y = 3.25..6.75`) on `Y = 5.00` slot; **`3.40 mm`** (`Y = 33.30..36.70`) on `Y = 35.00` slot *(Flagged `0.10 mm` STL asymmetry — model both `3.50 mm` for M3 clearance)* | `0.00..2.00` (`2.00 mm` web) | Mates with Part 18 `(19.50, ±15.00)` `M3×8 SHCS` shelf holes |
| **Open tensioning slots — top C-bore recess** | 2 | Coaxial with lower slots, centered at **`(10.50, 5.00)`** & **`(10.50, 35.00)`**, width **`6.50 mm`** (`R = 3.25`; `Y = 1.75..8.25` & `31.75..38.25`), depth **`3.00 mm`** (`1.75 mm` edge wall remaining) | `2.00..5.00` (enters `Z = 5.00`) | Flush-seats `M3 SHCS` heads (`Ø5.5 × 3.0 mm`) below `Z = 5.00` |
| **Center bearing-post hole** | 1 | **`(7.50, 20.00)`** (exact geometric center), **`Ø3.30 mm`** (M4 tap) thru | `0.00..5.00` | `1× M4×14 SHCS` mounting Part 22 `J5 Bearing Post` (p. 186) |
| **Underside steps / lips** | 0 | **NONE** (bottom `Z = 0.00` face is completely flat) | — | Verified |

---

### Part 22: `AR4-MK5 STRUCT J5 Bearing Post.STL`
> **[ORIENTATION TRAP]** Raw STL is exported **UPSIDE DOWN** (flange at `Z = 15.50..17.00`). Flipped `180°` about X below so flange outer face is `Z = 0.00`.

- **Datum / Alignment:** Origin **`(0, 0, 0)`** = axis center on bottom flange outer face (`Z = 0.00`), `HK1612` journal extends along `+Z` to `Z = 17.00`.
- **Overall Envelope:** **`Ø19.00 mm × 17.00 mm H`** (zero fillets or chamfers anywhere).

| Feature | Measured Value (mm) | Z-Bounds | Notes / Manual Ref |
|---|---|---|---|
| **Flange OD & thickness** | **`Ø19.00 mm`** (`R = 9.50`) × **`1.50 mm`** thick | `0.00..1.50` | Retains `HK1612` (`16×22×12 mm`) outer bearing end |
| **`HK1612` bearing journal OD & length** | **`Ø16.00 mm`** (`R = 8.00`) × **`15.50 mm`** long (total `17.00 mm`) | `1.50..17.00` | Exact stackup: `12.00 mm` (`HK1612`) + `3.50 mm` (`J5 Bearing Post Spacer`) = **`15.50 mm`**! |
| **Center counterbore** | **`ID Ø8.00 mm`** × **`6.40 mm` deep** | `0.00..6.40` (enters `Z = 0.00` flange face) | Recesses `M4×14 SHCS` head (`Ø7.0 × 4.0 mm`) |
| **Center through-bore** | **`ID Ø4.30 mm`** × **`10.60 mm`** long (M4 clearance) | `6.40..17.00` | `1× M4×14 SHCS` into Part 21 `(7.50, 20.00)` (p. 186) |

---

## 6. J6 — Tool Flange & Wrist Roll (Parts 23–26)

### Part 23: `AR4-MK5 STRUCT J6 Main Bearing Arm.STL`
> **[CRITICAL GEOMETRIC DETAIL]** The semicircular nose arc (`R = 25.00 mm`) is **offset `+1.00 mm` in `+X`** relative to the `#30203` bearing bore center (`(0.00, 0.00)`)! The arc center is at **`(+1.00, 0.00)`**, making the nose extend to `X = +26.00 mm` and the flat rear edge sit at `X = -124.00 mm` (`total length = 150.00 mm` exact).

- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = `#30203` pivot bore center on bottom face (`Z = 0.00`, countersink entry face & J5 Housing mating face), bearing bore opens at top (`Z = 14.00`), arm tail extends along **`-X`**.
- **Overall Envelope:** **`150.00 (X, analytical; STL chordal 149.93) × 50.00 (Y) × 14.00 (Z) mm`** (`X = [-124.00, +26.00]`, `Y = [-25.00, +25.00]`, `Z = [0.00, 14.00]`).

| Feature | Qty | Exact Measured Specs & Coordinates (mm / deg) | Entry Face & Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| **Outer contour** | 1 | Width **`50.00 mm`** (`Y = -25.00..+25.00`), thickness **`14.00 mm`** (`Z = 0.00..14.00`). Circular nose **`R = 25.00 mm`** (`180°` arc) centered at **`(+1.00, 0.00)`** (`+26.00 mm` nose tip from bore). Flat rear edge at **`X = -124.00 mm`** (`124.00 mm` from bore center; straight sides `L = 125.00 mm` from `X = -124` to `+1`) | `Z = 0.00..14.00` | Zero 2D XY corner fillets at rear (`X = -124, Y = ±25` sharp `90°`) |
| **Rear bottom edge fillet** (`Y`-axis) | 1 | **`R = 5.00 mm`** horizontal blend along the entire bottom rear edge (`X = -124.00, Z = 0.00`, cylinder center at `X = -119.00, Z = 5.00`, `Y = -25..+25`) | `X = -124..-119, Z = 0..5` | Cosmetic/clearance blend on rear underside edge |
| **`#30203` bearing race bore** | 1 | **`ID Ø40.00 mm`** (`R = 20.00`) × **`11.00 mm` deep**, centered at `(0.00, 0.00)` | Top face **`Z = 14.00`** (`Z = 3.00..14.00`) | Receives `#30203` outer race (`17×40×13.25 mm`, p. 189) |
| **Lower bearing shoulder / lip** | 1 | **`ID Ø31.00 mm`** (`R = 15.50`) × **`3.00 mm` thick** | `Z = 0.00..3.00` | Sharp `90°` seat |
| **J5 Housing mounting FHCS grid** | 6 | **`(-74.00, ±17.00)`**, **`(-94.00, ±17.00)`**, **`(-114.00, ±17.00)`** (`20.00 mm` X-pitch × `34.00 mm` Y-span; `10.00 mm` from rear edge `X = -124`, `8.00 mm` from `Y = ±25` edges). Thru **`Ø4.50`** (`Z = 2.45..14.00`), **`90°` C-sink `Ø9.40 × 2.45` deep** | Bottom face **`Z = 0.00`** (`Z = 0.00..2.45`) | `6× M4×18 FHCS` into Part 18 J5 Housing (`X = 58, 78, 98`, placing J5/J6 pivot `172.00 mm` ahead of J5 Housing rear face!, p. 189) |

---

### Part 24: `AR4-MK5 STRUCT J6 Housing 35mm.STL`
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = `Ø35 mm` motor bore axis on bottom base face (`Z = 0.00`), bore extends to top (`Z = 44.50`), `+X` = `#30203` bearing-cap side post, `-X` = `XL 15T` pulley side post, `+Y` = J6 Limit Switch Mount side.
- **Overall Envelope:** **`79.08 (X, post-to-post) × 41.00 (Y) × 44.50 (Z) mm`** (`X = [-43.30, +35.78]`, `Y = [-20.50, +20.50]`, `Z = [0.00, 44.50]`).

#### Main Body, Side Boss Pads, Open Bottom Skirts & `Ø35 mm` Motor Bore
| Feature | Measured Value (mm) | Bounds | Notes |
|---|---|---|---|
| **Main rectangular body (excl. side pads & posts)** | **`35.00 (X) × 41.00 (Y) × 44.50 (Z) mm`** (`X = ±17.50, Y = ±20.50, Z = 0..44.50`) | `X = [-17.50, +17.50]` | Note: `X = ±17.50` is thinner than the `Ø35.12` bore (`R = 17.56`), so the bore is enclosed laterally by the two raised side boss pads! |
| **Bottom open motor-access cutout & skirts** (`Z = 0..5.00`) | Bottom `5.00 mm` is **open across X (`X = -17.50..+17.50`)** between two front/rear skirts at `Y = ±17.70..±20.50` (**`2.80 mm` thick** each, `35.40 mm` clear internal gap in Y) | `Z = 0.00..5.00` | Clamps rear `35×35 mm` NEMA 14 motor body with `4× M3×3` set screws |
| **Raised `±X` side boss pads** (`Z = 5.00..44.50`) | **`-X` (pulley) pad:** protrudes **`3.00 mm`** (`X = -20.50..-17.50`). **`+X` (`#30203`) pad:** protrudes **`1.50 mm`** (`X = +17.50..+19.00`). Both share the identical YZ profile: **`12.00 mm` wide** vertical rib (`Y = ±6.00`, `Z = 5.00..44.50`) bulging into a **`Ø28.10 mm` (`R = 14.05`, `[COARSER FACETS]` `rms = 0.014 mm`)** circular boss centered on the post axis `(Y = 0, Z = 27.50)`, blended into the `12.00 mm` rib by **`4× R = 3.00 mm`** concave fillets centered at `(Y = ±9.00, Z = 13.08 & 41.92)` | `-X`: `X = [-20.50, -17.50]`; `+X`: `X = [+17.50, +19.00]` | Provides solid bearing/pulley shoulder faces at `X = -20.50` & `X = +19.00` |
| **Main `Ø35 mm` motor gearbox bore** | **`ID Ø35.12 mm`** (`35.120 mm`, `+0.12 mm` slip clearance for `Ø35 mm` `EGS20` round gearbox!) × **`39.50 mm`** long (through to top `Z = 44.50`) | `Z = 5.00..44.50` | No rear restriction—opens downward into `35.40 mm` skirt opening at `Z = 5.00` |
| **Internal lower corner reliefs (`4×`)** | **`4× Ø8.00 mm` (`R = 4.00`)** vertical corner scallops at **`(±12.40, ±12.40)`** (`R_ctr = 17.54`, exact `(+12.45,+12.31), (+12.28,-12.49), (-12.52,-12.31), (-12.35,+12.49)`), height **`4.00 mm`** (`Z = 5.00..9.00`, flat ceiling at `Z = 9.00`) | `Z = 5.00..9.00` | Clears the four square corners of the `35×35 mm` NEMA 14 motor housing where it joins the `Ø35 mm` round EGS20 gearbox! |

#### Both Side Posts (`X`-Axis) & All Fastener / Set-Screw Holes
| Feature Group | Qty | Exact Coordinates & Axis (mm) | Geometry & Lengths (mm) | Entry Face & Bounds | Notes / Manual Ref |
|---|---:|---|---|---|---|
| **`+X` Bearing-cap side post (`#30203`)** | 1 | Axis **`(Y = 0.00, Z = 27.50)`** (`17.00 mm` below top face `Z = 44.50`) | **`OD Ø17.00 mm`** × **`16.78 mm`** long from `+X` boss face (`X = +19.00..+35.78`; `18.28 mm` from main body `X = +17.50`). Zero flats/keyways/chamfers | `X = +19.00..+35.78` | Press-fits `#30203` cone (`17×40×13.25 mm`) + J6 Bearing Cap (p. 190, 192) |
| **`+X` Post end-face M6 tapped hole** | 1 | Axis **`(Y = 0.00, Z = 27.50)`** | **`Ø5.00 mm`** (M6 tap) × **`10.00 mm`** cylindrical depth (+ `1.50 mm` `118°` tip) | Post end **`X = +35.78`** (`X = 25.78..35.78`, tip `24.28`) | `1× M6×14 SHCS` securing Part 25 J6 Bearing Cap (p. 192) |
| **`-X` Pulley side post (`XL 15T`)** | 1 | Axis **`(Y = 0.00, Z = 27.50)`** (coaxial with `+X` post) | **`OD Ø8.00 mm`** × **`21.80 mm`** cylindrical (`X = -43.30..-21.50`) + **`1.00 × 1.00 mm` (`45°`) root chamfer** expanding `Ø8.00 → Ø10.00` at `X = -21.50..-20.50` (**total `22.80 mm`** from `-X` boss face `X = -20.50`). Zero flats or keyways | `X = -43.30..-20.50` | Receives smooth-bore `XL 15T 8 mm` pulley locked by `2× M3×4` set screws at `105°` (p. 195, 203) |
| **Motor retention set-screw holes** (`Y`-axis) | 4 | **`(X = ±12.50, Z = 2.50)`** (`25.00 mm` X-spacing, mid-height of `5.00 mm` skirt) — **2 on `+Y` face, 2 on `-Y` face** | **`Ø2.50 mm`** (M3 tap) through `2.80 mm` skirt wall (`Y = ±17.70..±20.50`) | **`Y = +20.50`** & **`Y = -20.50`** | `4× M3×3` set screws clamping J6 motor (p. 206) |
| **Extra: J6 Limit Switch Mount holes** (`Y`-axis) | 2 | **`(X = +1.40, Z = 37.35)`** & **`(X = -8.10, Z = 37.35)`** (**`ΔX = 9.50 mm`**, `7.15 mm` below top face) | **`Ø2.05 mm`** (M2.5 tap), through into `Ø35.12` bore (wall depths `3.11 mm` & `5.50 mm`) | **`Y = +20.50`** face only | `2× M2.5×6` pan-head screws for `J6 Limit Switch Mount` (p. 253) |

---

### Part 25: `AR4-MK5 STRUCT J6 Bearing Cap.STL`
- **Datum / Alignment:** Natural STL orientation. Origin **`(0, 0, 0)`** = cap axis center on bottom mating/recess face (`Z = 0.00`), outer domed/filleted end at `Z = 10.00`.
- **Overall Envelope:** **`Ø46.00 mm × 10.00 mm H`**.

| Feature | Qty | Exact Measured Specs & Coordinates (mm / deg) | Z-Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| **Outer diameter & total height** | 1 | **`Ø46.00 mm`** (`R = 23.00`, cylindrical `Z = 0.00..6.00`) × **`10.00 mm`** tall | `0.00..10.00` | Exact |
| **Top outer edge fillet** | 1 | **`R = 4.00 mm`** quarter-round fillet (`Z = 6.00..10.00`, `Ø46.00` → **`Ø38.00 mm`** top flat face at `Z = 10.00`) | `6.00..10.00` | Modeled as 8-segment revolved arc (`rms = 0.0000`) |
| **Internal annular thrust-stack recess** | 1 | Outer **`ID Ø40.00 mm`** (`R = 20.00`), central boss **`OD Ø25.00 mm`** (`R = 12.50`), depth **`5.80 mm`** (leaving **`4.20 mm`** top/bottom solid wall at `Z = 5.80..10.00`) | Enters **`Z = 0.00`** (`Z = 0.00..5.80`) | Encloses `TRD1625 (3.18) + NTA1625 (1.98) + TRA1625 (0.79) = 5.95 mm` (protrudes `0.15 mm` for axial preload, p. 190–191!) |
| **Center M6 mounting hole** | 1 | Thru **`Ø7.00 mm`** (`Z = 0.00..3.50`, `3.50 mm` thick web under bolt head); C-bore **`Ø11.00 mm × 6.50 mm` deep** (`Z = 3.50..10.00`) | Enters **`Z = 10.00`** | `1× M6×14 SHCS` into Part 24 `+X` post (`Ø10 × 6 mm` head sits flush, p. 192) |
| **Perimeter preload tapped holes** | 6 | **BCD `32.50 mm`** (`R = 16.25`), angles **`±30.00°, ±90.00°, ±150.00°`**: `(0.00, ±16.25)`, `(±14.07, ±8.13)`. **`Ø3.30 mm`** (M4 tap) through `4.20 mm` top wall (`Z = 5.80..10.00`, breaking into thrust recess) | `5.80..10.00` | `6× M4×5` set screws preloading J5/J6 `#30203` + `NTA1625` stack (p. 192) |

---

### Part 26: `AR4-MK5 STRUCT J6 Gripper Mount 8mm.STL`
> **[ORIENTATION TRAP & RADIAL HOLE COUNT VERIFICATION]**
> 1. Raw STL is exported **UPSIDE DOWN** (flange at `Z = 13.00..17.00`). Flipped `180°` about X below so bottom tool-flange face is `Z = 0.00` and hub extends `+Z`.
> 2. **Exact radial hole count = 3 total (1 set screw + 2 limit-contact holes):** There is **EXACTLY `1×` radial M4 set-screw hole** (`Ø3.30` at `Z = 10.50`, `-90°` directly into the keyway!) **PLUS `2×` stacked M2.5 tapped holes** (`Ø2.05 × 8.00 mm` blind at `Z = 6.00 & 12.00` on the **opposite `+90°` side** mounting `AR4-MK5 J6 Limit Contact.STL` per Manual p. 254).

- **Datum / Alignment:** Flipped `180°` about X from raw STL. Origin **`(0, 0, 0)`** = `Ø8.00 mm` shaft bore center on bottom flange face (`Z = 0.00`), hub extends `+Z` to `Z = 17.00`, flange flats parallel to X (`Y = ±16.00`), internal keyway faces **`-Y` (`-90.00°`)**.
- **Overall Envelope:** **`48.00 (X) × 32.00 (Y) × 17.00 (Z) mm`** (`X = [-24.00, +24.00]`, `Y = [-16.00, +16.00]`, `Z = [0.00, 17.00]`).

| Feature | Qty | Exact Measured Specs & Coordinates (mm / deg) | Entry Face & Bounds | Notes / Manual Ref |
|---|---:|---|---|---|
| **Flange plate** | 1 | Thickness **`4.00 mm`** (`Z = 0.00..4.00`); outer circular arc **`R = 24.00 mm`** (`Ø48.00`, each arc spans `83.62°` from `-41.81°` to `+41.81°` & `±138.19°`) clipped by **2 parallel flats at `Y = ±16.00 mm`** (**`32.00 mm` flat width**, flat chord length `35.78 mm`, `X = -17.89..+17.89`). Zero edge chamfers or fillets | `Z = 0.00..4.00` | Tool/gripper interface plate |
| **Cylindrical hub / boss** | 1 | **`OD Ø32.00 mm`** (`R = 16.00`, tangent to `Y = ±16.00` flange flats!) × **`13.00 mm`** tall above flange (**total `17.00 mm`**) | `Z = 4.00..17.00` | Slides onto J6 `14HS11-1004D-EGS20-AR4` `Ø8 mm` keyed shaft |
| **`2×` Semicircular hub side relief cutouts** | 2 | **`R = 3.00 mm`** (`Ø6.00` wrench/bolt-head clearance) centered at **`(±14.00, 0.00)`** (coaxial with the two inner flange holes!), full hub height `Z = 4.00..17.00`, blended into `Ø32.00` hub OD by **`4× R = 2.00 mm`** outer convex fillets centered at `(±13.11, ±4.92)` (`R_ctr = 14.00 @ ±20.57°, ±159.43°`) | `Z = 4.00..17.00` | Provides tool/screw-head clearance directly above the `(±14.00, 0)` flange holes |
| **`Ø8 mm` center bore & keyway** | 1 | Bore **`Ø8.00 mm` THRU** (`Z = 0.00..17.00`). Keyway width **`3.00 mm`** (`X = ±1.50`), flat bottom at **`Y = -5.10 mm`** (**`1.10 mm` radial depth** beyond `R = 4.00`, total height `9.10 mm`), angle **`-90.00°`** (`-Y`, perpendicular to flange flats) | Through (`Z = 0.00..17.00`) | Matches `3 mm` key on J6 `Ø8 mm` output shaft (`EGS20`) |
| **Radial M4 set-screw hole** (`Y`-axis) | **1** | **`X = 0.00`**, **`Z = 10.50 mm`** (`6.50 mm` above flange = exact mid-height of `13.00 mm` hub), angle **`-90.00°`** (`-Y`, **directly on keyway center!**) | **`Ø3.30 mm`** (M4 tap), thru hub wall (`Y = -16.00..-3.64`) into keyway | `1× M4×10` set screw locking shaft key (p. 254) |
| **Radial M2.5 limit-contact holes** (`Y`-axis) | **2** | **`X = 0.00`**, **`Z = 6.00 mm` & `Z = 12.00 mm`** (**`6.00 mm` vertical spacing**), angle **`+90.00°`** (`+Y`, **opposite keyway!**) | **`Ø2.05 mm`** (M2.5 tap) × **`8.00 mm`** blind (+ `0.62 mm` `118°` tip; `Y = +8.00..+16.00`) | `2× M2.5×8` pan-head screws mounting `J6 Limit Contact` (p. 254) |
| **Flange tool-mounting holes** (`Z`-axis) | 4 | **In-line along X-axis (`Y = 0.00`):** **`(-21.00, 0.00)`**, **`(-14.00, 0.00)`**, **`(+14.00, 0.00)`**, **`(+21.00, 0.00)`** (`BCD 28.00` inner pair & `BCD 42.00` outer pair; `7.00 mm` spacing on each side) | **`Ø3.60 mm`** thru (M3 clearance, **NO C-bore or C-sink**) | Through `4.00 mm` flange (`Z = 0.00..4.00`); mounts servo/pneumatic gripper |

---

## 7. Extra Unnumbered Functional Parts & COTS Hardware Envelopes

### 7.1 Functional Non-Structural Parts Extracted Directly from Workspace `.STL` Files

#### A. J2 Bearing Cover (`AR4-MK5 J2 Bearing Cover.STL`)
- **Datum:** Centered on `Ø62.00` cylinder axis, `Z = 0.00..1.25`. Watertight (`WT = True`).
- **Measured Geometry:** **`OD = Ø62.00 mm`** (`R = 31.00`), **`ID = Ø45.00 mm`** (`R = 22.50`), **Thickness = `1.25 mm`** (simple flat annular ring, zero chamfers; seats against `#30206` outer race and retained temporarily by Part 6's `M8×14` bolt at `R = 36.00`, p. 109–110).

#### B. J2 Motor Spacer Part 1 & Part 2 (`AR4-MK5 J2 Motor Spacer Part 1.STL` & `Part 2.STL`)
- **Datum:** Centered on `Ø80.00` outer arc axis, `Z_min = 0.00`. *(Note: `Part 2.STL` reports **`WT = False` [NON-MANIFOLD MESH]** — repair/remodel natively in CATIA).*
- **Function:** Two interlocking split-collar halves that slip around the `23HS22-2804D-YGS50-AR4` NEMA 23 gearbox shoulder (`Z`-interlocking along a `45°` split plane with `±10.00 mm` overlap lap joint at `Z = 5.00 mm` inside the `10.50 mm` collar), spacing the gearbox away from Part 10 `J2 Motor Support` (`12.70 mm` thick) and capturing all 4 `M4×45` screws (Manual pp. 123–125).

| Feature | Part 1 (`23.20 mm` tall) | Part 2 (`10.50 mm` tall) | Notes |
|---|---|---|---|
| **Outer cylindrical diameter** | **`Ø80.00 mm`** (`R = 40.00`, `209°` arc; aligns with Part 10 `R = 40.00` outer crescent) | **`Ø80.00 mm`** (`R = 40.00`, `209°` arc) | Nested `12.70 mm` lower skirt (`Z = 0..12.70`) on Part 1 fills Part 10's open crescent mouth (`X = -42.31` flat tangent, `12.70 mm` thick)! |
| **Axial step Z-zones** | `Z = 0.00..12.70` (**`12.70 mm`** crescent-fill skirt matching Part 10); `Z = 12.70..17.70` (**`5.00 mm`** lap web); `Z = 17.70..23.20` (**`5.50 mm`** upper gearbox lip; total **`10.50 mm`** above Part 10) | `Z = 0.00..5.00` (**`5.00 mm`** lower lap web); `Z = 5.00..10.50` (**`5.50 mm`** upper gearbox lip; total **`10.50 mm`**) | Combined collar thickness between Part 10 face and gearbox shoulder = **`10.50 mm`** |
| **Inner bore & gearbox bevel** | **`ID Ø59.00 mm`** (`Z = 0..17.70`) + internal **`33.7°` included bevel** expanding **`Ø59.00 → Ø61.00 mm`** (`Z = 17.70..21.00`) + **`2×` square-shoulder flats at `X = -30.25` & `Y = +30.25`** (`60.50 mm` across-flats, `Z = 20.18..23.20`) | **`ID Ø59.00 mm`** (`Z = 0..5.00`) + **`33.7°` bevel `Ø59.00 → Ø61.00 mm`** (`Z = 5.00..8.30`) + **`2×` square-shoulder flats at `X = +30.25` & `Y = -30.25`** (`Z = 7.48..10.50`) | Seats around NEMA 23 `YGS50` `60 × 60 mm` / `57 × 57 mm` gearbox flange (`0.25 mm` per-side clearance) |
| **`4×` Mounting bolt holes** | **`Ø5.00 mm`** (loose M4 clearance) on **BCD `68.00 mm`** (`R = 34.00`, angles `±45°, ±135°` → **`48.08 × 48.08 mm` square**!): 2 shared lap-joint holes `Z = 12.70..17.70` + 1 full-depth hole at `(-24.04, +24.04)` `Z = 0..22.03` | **`Ø5.00 mm`** on **BCD `68.00 mm`** (`48.08 × 48.08 mm` square): 2 shared lap-joint holes `Z = 5.00..9.33` + 1 full-depth hole at `(+24.04, -24.04)` `Z = 0..9.33` | **[DISCREPANCY FLAG]** Hole square is **`48.08 mm`** (`BCD 68.00`), vs **`47.24 mm`** on Part 10 and **`47.14 mm`** standard NEMA 23—relying on the oversized `Ø5.00 mm` holes (`+0.94 mm` radial play) to assemble! |

#### C. J4 Timing Pulley / Hub (`AR4-MK5 J4 Timing Hub.STL`)
- **Datum:** Centered on bore axis, `Z = 0.00` = thrust-recess face (faces J4 Turret Housing `+X`), `Z = 15.00` = flat face (faces J5 Housing). Watertight (`WT = True`).
- **Measured Geometry:**
  - **Tooth profile:** **28-tooth XL (`0.200"` / `5.08 mm` pitch)**, **outer tooth tip OD = `44.70 mm`** (bbox across flats `44.63 mm`), **root diameter = `42.16 mm`** (`1.27 mm` tooth depth), theoretical pitch diameter **`PD = 28 × 5.08 / π = 45.28 mm`**. No flanges (flangeless `15.00 mm` wide gear).
  - **Total height:** **`15.00 mm`** (`Z = 0.00..15.00`; Manual p. 168 warns thickness must be `≤ 15.00 mm`).
  - **Thrust-stack recess (`Z = 0.00..5.70`):** **`ID Ø40.00 mm × 5.70 mm` deep** (encloses `TRD1625 (3.18) + NTA1625 (1.98) + TRA1625 (0.79) = 5.95 mm`, protruding `0.25 mm` against J4 Turret Housing).
  - **Main shaft bore (`Z = 5.70..15.00`):** **`ID Ø25.40 mm` (`1.000"`) × `9.30 mm` long**.
  - **`4×` Axial bearing-preload tapped holes (`Z`-axis):** **BCD `33.00 mm`** (`R = 16.50`), angles **`±45°, ±135°`** (`(±11.67, ±11.67)`), **`Ø3.30 mm`** (M4 tap) through `9.30 mm` web (`Z = 5.70..15.00`; `4× M4×5` set screws, p. 174).
  - **`4×` Radial shaft-locking tapped holes (`X`/`Y`-axes):** **`Z = 10.50 mm`** (**`4.50 mm` from flat `Z = 15.00` face** — matches `25.30 + 4.50 = 29.80 mm` J4 Main Shaft hole #2!), angles **`0°, 90°, 180°, -90°`**, **`Ø3.30 mm`** (M4 tap) through `9.72 mm` wall (`1× M4×10` indexing set screw + `3× M4×5` set screws, p. 168).

#### D. J4 Motor Spacers (`AR4-MK5 J4 Spacer 3mm.STL`, `4mm.STL`, `5mm.STL`)
- **Datum:** Min corner `(0, 0, 0)`, flat rectangular plates (`WT = True`).
- **Measured Geometry:**
  - **Outer dimensions:** **`30.00 (X) × 31.00 (Y) × {3.00, 4.00, 5.00} (Z) mm`** (`30.002 × 31.002`; `4.00 mm` is standard per Manual p. 177).
  - **`4×` Mounting holes:** **`23.00 × 23.00 mm` square** at `(3.50, 4.00)`, `(3.50, 27.00)`, `(26.50, 27.00)` (**`Ø4.00 mm`** thru) and `(26.50, 4.00)` (**`Ø4.31 mm`** [`4.313`] thru — minor `0.31 mm` single-hole enlargement in all 3 STL variants; matches Part 16's `23.00 × 23.00 mm` NEMA 11 `M3` pattern).

#### E. HK1612 Spacer (`AR4-MK5 J5 Bearing Post Spacer.STL`)
- **Datum:** Centered on bore axis, `Z = 0.00..3.50`. Watertight (`WT = True`).
- **Measured Geometry:** **`OD = Ø22.00 mm`** (matches `HK1612` `Ø22.00` OD), **`ID = Ø16.20 mm`** (`+0.20 mm` slip over Part 22 `Ø16.00` post), **Thickness = `3.50 mm`** (`12.00` bearing + `3.50` spacer = `15.50 mm` exact journal length of Part 22!).

#### F. Summary of Measured Sensor, Magnet, Limit-Switch & Cable Brackets (from Workspace STLs)
| Extra STL Part | Overall Envelope (mm) | Key Mating Hole Pattern & Functional Features (mm) |
|---|---|---|
| `AR4-MK5 Sensor Mount 1.STL` (J1 Hall) | `43.00 × 20.00 × 8.95` | `2×` slots (`3.20 W × 6.00 C-C`) spaced `10.10 mm` (`Y = 4.95 & 15.05`, mating Part 2 `Y = ±5.05`); `3144` sensor pocket `3.00 mm` deep |
| `AR4-MK5 Sensor Mount 2.STL` (J2 Hall) | `20.00 × 40.00 × 3.00` | `2×` slots (`3.20 W × 3.00 C-C`) spaced **`28.00 mm`** (`Y = 6.00 & 34.00`, mating Part 6); `R = 5.00` corners; `1.80 mm` deep sensor pocket |
| `AR4-MK5 Sensor Mount 3.STL` (J3 Hall) | `25.57 × 40.72 × 3.00` | `2×` angled slots (`3.50 W × 8.00 C-C`) spaced **`28.00 mm`** (mating Part 7 `(-18.5/+9.5, 239.25)`); `1.80 mm` deep sensor pocket |
| `AR4-MK5 J1 Magnet Mount.STL` | `30.00 × 15.66 × 5.50` | `2×` C-bored M3 holes (`Ø3.40 / Ø6.50 × 3.00`) spaced **`21.00 mm`** (`X = 4.50 & 25.50`, mating Part 4); `Ø4.00 × 4.00 mm` magnet pocket + `Ø2.30` knockout |
| `AR4-MK5 J2 Magnet Mount.STL` | `30.49 × 8.00 × 4.25` | `2×` C-bored M2.5 holes (`Ø2.90 / Ø5.50 × 2.50`) spaced **`16.00 mm`** (`X = 7.24 & 23.24`, mating Part 9); horizontal `Ø4.00 × 4.00 mm` magnet pocket |
| `AR4-MK5 J3 Magnet Mount.STL` | `28.00 × 12.19 × 7.25` | `2×` C-bored M2.5 holes (`Ø2.90 / Ø5.50 × 2.50`) spaced **`8.00 mm`** (`X = 5.12 & 13.12`, mating Part 16); angled `Ø4.00 × 4.00 mm` magnet bore (`25°` tilt) |
| `AR4-MK5 J4 Limit Switch Mount.STL` | `38.35 × 35.90 × 10.00` | `2× Ø3.20` thru holes spaced **`24.48 mm`** (mating Part 14 top `M3` holes); `2× Ø2.30` pins (`9.50 mm` spacing) for microswitch |
| `AR4-MK5 J6 Limit Switch Mount.STL` | `16.19 × 10.34 × 24.00` | `2× Ø2.55` thru holes spaced **`9.50 mm`** (mating Part 24 `+Y` face); `2× Ø2.00` angled switch holes (`9.50 mm` spacing) |
| `AR4-MK5 J6 Limit Contact.STL` | `13.52 × 7.00 × 16.10` | Concave `ID Ø32.00` mating Part 26 hub; `2× Ø2.90` thru holes spaced **`6.00 mm`** (mating Part 26 `Z = 6 & 12`) |
| `AR4-MK5 J2 Cable Holder.STL` | `70.70 × 45.71 × 6.00` | `3×` C-bored M4 holes (`Ø4.30 / Ø8.00 × 2.00`) matching Part 4 `BCD 52.70` preload holes (`R = 26.35` @ `0°/90°/180°`!); `2×` zip-tie slots |

---

### 7.2 Non-STL COTS Brackets & POM Lead-Screw Nut

#### A. Stepperonline `ST-M3` NEMA 11 L-Bracket (Manual p. 52, p. 177)
- **Source:** Stepperonline SKU `ST-M3` (alloy steel L-bracket for NEMA 11 / `EGS16` economy planetary gearboxes). No STL/STEP in workspace.
- **Confirmed Mating Interfaces (from Part 16 STL, J4 Spacer STL & Manual p. 177):**
  - **Base foot mounting to Part 16 + `J4 Spacer 4mm`:** **`23.00 × 23.00 mm`** 4-hole pattern (secured via `4× M3×14 SHCS` through `30.00 × 31.00 mm` spacer into Part 16 M3 holes).
  - **Vertical motor faceplate:** NEMA 11 **`28.00 × 28.00 mm`** nominal motor interface, **`23.00 × 23.00 mm`** hole pitch (`4× M3×5 SHCS` into `11HS20-0674D-EGS16-AR4` gearbox face per Manual p. 177), central pilot opening clearing **`Ø22.00 mm`** gearbox pilot boss.
- **Flagged Unverified COTS Dimensions `[VERIFY ST-M3_Full_Datasheet.pdf]`:** Exact sheet-metal thickness (typically `2.5–3.0 mm`), overall vertical leg height / shaft centerline height above base foot (determines `84XL037` belt center-distance `≈ 54.4 mm` with `4 mm` spacer), and base foot slot dimensions are not embedded in the PDF manual—verify directly against Stepperonline's downloadable `ST-M3.STEP` / `ST-M3_Full_Datasheet.pdf` for exact CATIA modeling.

#### B. J5 POM Lead-Screw Nut (`17LS19-1684E-200G-AR4` Integrated Nut)
- **CRITICAL RECONCILIATION:** Generic web summaries frequently confuse T8 metric 4-hole flanges (`Ø22 mm`) with the **inch-series 3-hole POM nut** supplied on `17LS19-1684E-200G-AR4`. Part 19 (`AR4-MK5 STRUCT J5 Carrier.STL`) directly proves the exact mating envelope:
  - **Thread:** **`Tr8×8`** (`Ø8.00 mm` OD, `8.00 mm` lead, 4-start trapezoidal, `2.00 mm` pitch — Manual & Stepperonline datasheet).
  - **Flange OD:** **`Ø25.40 mm` (`1.000"`)** — fits Part 19's measured **`Ø25.50 mm`** pocket (`+0.10 mm` radial clearance).
  - **Flange thickness:** **`3.81 mm` (`0.150"`)** — fits flush inside Part 19's **`4.00 mm`** deep pocket (`Z = 16.00..20.00`).
  - **Cylindrical barrel / spigot OD:** **`Ø12.70 mm` (`0.500"`)** — fits Part 19's measured **`Ø12.70 mm`** through-bore (`Z = 0.00..16.00`); overall nut length **`≈ 12.70 mm` (`0.500"`)** `[VERIFY ON MOTOR DATASHEET]`.
  - **Mounting holes:** **`3× Ø3.56 mm`** (equally spaced `120°`) on **BCD `19.05 mm` (`0.750"`)** — exact `0.000 mm` match to Part 19's `3× M3` tapped holes on `BCD 19.05 mm`! Per Manual p. 179, the 3 holes are user-countersunk (`90°`) to accept `3× M3×10 FHCS` flush with the carrier top face.

---

### 7.3 Timing Pulleys Envelope Table (`60T XL`, `HTD-20 Long & Short`, `XL 15T`, `XL 10T`)
*Standard pitch-diameter formulas: **XL (`0.200"` = `5.08 mm` pitch):** `PD = N × 5.08 / π`, nominal tooth OD `≈ PD − 0.508 mm`; **HTD-5M (`5.00 mm` pitch):** `PD = N × 5.00 / π`, nominal tooth OD `≈ PD − 1.14 mm`. Dimensions marked **`[STL]`** are directly measured from workspace STLs; **`[MANUAL]`** are directly from `AR4-MK5-Robot-Manul-1.1.pdf`; **`[STD / UNVERIFIED COTS]`** are standard catalog dimensions where exact Annin hardware-kit drawings are absent from the workspace.*

| Pulley (Joint) | Teeth & Profile | Pitch Ø (`PD`) | Tooth OD | Flange OD | Belt Width / Slot | Total Length | Hub OD & Shoulder / Install Offset | Bore & Keyway / Set Screws |
|---|---|---:|---:|---:|---:|---:|---|---|
| **`60T XL` Timing Hub Pulley** *(J1 Driven — `60t_timing_hub_pulley.stl`)* | **60T XL** (`5.08 mm` pitch) | **`97.02 mm`** | **`96.53–96.57 mm`** `[STL]` *(root `93.78 mm`)* | **Flangeless** (no outer flanges in STL) | **`12.70 mm`** `[STL]` (for `9.53 mm` `180XL037` belt) | **`12.70 mm`** `[STL]` | Dual-sided recessed web (`ID Ø87.05 × 4.19 mm` deep each side; **`4.32 mm` center web** `[STL]`) | **`Ø25.40 mm`** pilot bore `[STL]` + **`4× Ø6.35 mm` on BCD `38.10 mm`** (`1.500"`) for `4× M6×14 SHCS` into Part 3 *(+ `4× Ø3.56` secondary pattern on BCD `38.10` @ `45°` & `8× Ø3.05` on BCD `87.05`)* |
| **`HTD-20 Long Shoulder`** *(J3 Motor Drive)* | **20T HTD-5M** (`5.00 mm` pitch) | **`31.83 mm`** | **`30.69 mm`** *(std HTD-5M)* | **`≈ 35.0–36.0 mm`** `[UNVERIFIED COTS]` | **`≈ 16.0 mm`** slot (for `15 mm` `HTD 550-5M` belt) `[UNVERIFIED COTS]` | **`≈ 26–30 mm`** `[UNVERIFIED COTS]` | **Hub OD `≈ 22–23 mm`** `[UNVERIFIED COTS]`. **`[MANUAL p. 139]` Mount face (Part 5) to TOP of pulley = `33.00 mm`!** | **`Ø8.00 mm`** bore + **`3 mm` keyway** (matches J3 `EG50` shaft) + `1× M3×4` set screw `[MANUAL p. 139]` |
| **`HTD-20 Short Shoulder`** *(J3 Driven Shaft)* | **20T HTD-5M** (`5.00 mm` pitch) | **`31.83 mm`** | **`30.69 mm`** *(std HTD-5M)* | **`≈ 35.0–36.0 mm`** `[UNVERIFIED COTS]` | **`≈ 16.0 mm`** slot (for `15 mm` `HTD 550-5M` belt) `[UNVERIFIED COTS]` | **`≈ 20–24 mm`** `[UNVERIFIED COTS]` | **Hub OD `≈ 22–23 mm`** `[UNVERIFIED COTS]`. **`[MANUAL p. 141]` Inside edge of pulley sits FLUSH with J2 Arm plate!** | **`Ø8.00 mm`** bore + **`2 mm` keyway** (for `Ø8×50` shaft & `2×2` key) + `1× M3×3` set screw `[MANUAL p. 140–141]` |
| **`XL 15T` (`Ø8 mm` Bore, Qty 2)** *(J1 Motor & J5/J6 Pivot)* | **15T XL** (`5.08 mm` pitch) | **`24.26 mm`** | **`23.75 mm`** *(std XL)* | **`≈ 27.5–28.0 mm`** `[UNVERIFIED COTS]` | **`≈ 10.5–11.0 mm`** slot (for `9.53 mm` `037` XL belt) `[UNVERIFIED COTS]` | **`≈ 21–25 mm`** `[UNVERIFIED COTS]` | **Hub OD `≈ 16–18 mm`** `[UNVERIFIED COTS]`. **`[MANUAL p. 76]` On J1 motor: lower flange set `11.00 mm` from Part 5 mount face!** On J6 `-X` post (`L = 21.80 mm`), mounted flush for `150XL037` alignment | **`Ø8.00 mm`** bore; **J1 unit broached for `3.00 mm` key** `[MANUAL p. 26, 76]`; **J6 unit smooth bore** (no key); each uses `2× M3×4` set screws |
| **`XL 10T` (`Ø6 mm` Bore)** *(J4 Motor Drive)* | **10T XL** (`5.08 mm` pitch) | **`16.17 mm`** | **`15.66 mm`** *(std XL)* | **`≈ 19.5–20.0 mm`** `[UNVERIFIED COTS]` | **`≈ 10.5–11.0 mm`** slot (for `9.53 mm` `84XL037` belt) `[UNVERIFIED COTS]` | **`≈ 20–22 mm`** `[UNVERIFIED COTS]` | **Hub OD `≈ 12–13 mm`** `[UNVERIFIED COTS]` | **`[DISCREPANCY]`** Manual p. 26 & p. 178 specify **`Ø6.00 mm` bore** (`2× M3×4` set screws), while Stepperonline lists **`Ø7.00 mm` shaft** for `11HS20-0674D-EGS16-AR4`! *(See §8)* |

*(For J4 driven `28T XL` pulley, see §7.1.C `AR4-MK5 J4 Timing Hub.STL` above: `PD = 45.28 mm`, `OD = 44.70 mm`, `W = 15.00 mm`.)*

---

### 7.4 Stepperonline Motor + Gearbox Mechanical Envelopes (All 6 Axes)
*Compiled by cross-checking Stepperonline `-AR4` product specifications against our **measured STL mating interfaces** and `AR4-MK5-Robot-Manul-1.1.pdf` (pp. 48–50, 75–76, 120–127, 138–139, 171, 177–178, 206, 254). Values verified against STL geometry are marked **`[STL-VERIFIED]`**; datasheet-only values without local STEP/PDF files are noted **`[DATASHEET]`**.*

| Joint & SKU | Frame Size (mm) | Motor Body L (mm) | Gearbox L (mm) | Total Body L w/ Encoder (mm) | Pilot Boss OD × H (mm) | Mounting Pattern & Fasteners | Output Shaft Ø × L (mm) | Key Size, Length & Protrusion |
|---|---|---:|---:|---:|---|---|---|---|
| **J1** `17HS15-1684D-EG10-AR4` *(10:1 EG + Enc.)* | `42 × 42` motor; `Ø36` round gearbox nose `[STL-VERIFIED: clears 37.00 slot]` | `39.00` `[DATASHEET]` | `56.00` `[DATASHEET]` | `≈ 108–112` *(motor + GB + enc.)* `[VERIFY PDF]` | **`Ø25.00`** `[STL-VERIFIED: Part 5 bore]` × `≈ 2.0` `[VERIFY PDF]` | **`4× M4` on BCD `35.00 mm`** (`0°/90°/180°/270°`, `4× M4×10 FHCS`) `[STL-VERIFIED: Part 5!]` *(NOT NEMA 17 `31×31`!)* | **`Ø8.00`** (`h7`) × **`21.50`** `[DATASHEET]` | **`3 × 3 mm`** key `[MANUAL p. 75]`, keyway `L = 14.00 mm` `[DATASHEET]` |
| **J2** `23HS22-2804D-YGS50-AR4` *(50:1 YGS + Enc.)* | `57.1 × 57.1` motor; `60 × 60` (`Ø58`) gearbox `[STL-VERIFIED: Spacer 60.50 flats & Part 10 Ø58.20]` | `55.00` `[DATASHEET]` | `73.00` `[DATASHEET]` | `≈ 141–145` *(w/ encoder)* `[VERIFY PDF]` | **`Ø40.00`** (`h7`) × **`2.50`** `[DATASHEET]` | **`4× M4×45`** pan-head thru gearbox on **`47.14 × 47.14 mm`** std NEMA 23 square *(mates Part 10 `47.24` & Spacer `48.08` via `Ø5` holes)* | **`Ø14.00`** (`h7`) × **`35.00`** `[DATASHEET]` | **`5 × 5 mm`** key `[STL-VERIFIED: Part 8/9 5.00 keyway]`, `L = 25.00 mm` `[DATASHEET]`; **max shaft+key height `< 16.00 mm`** `[MANUAL p. 120]` (`16.07` slot in Part 8) |
| **J3** `17HS15-1684D-EG50-AR4` *(50:1 EG + Enc.)* | `42 × 42` motor; `Ø36` round gearbox nose `[STL-VERIFIED: clears 37.00 slot]` | `39.00` `[DATASHEET]` | `67.00` `[DATASHEET]` | `≈ 119–123` *(w/ encoder)* `[VERIFY PDF]` | **`Ø25.00`** `[STL-VERIFIED: Part 5 bore]` × `≈ 2.0` `[VERIFY PDF]` | **`4× M4` on BCD `35.00 mm`** (`4× M4×10 FHCS`) `[STL-VERIFIED: Part 5!]` | **`Ø8.00`** (`h7`) × **`21.50`** `[DATASHEET]` | **`3 × 3 mm`** key, keyway `L = 14.00 mm` `[DATASHEET]` |
| **J4** `11HS20-0674D-EGS16-AR4` *(16:1 EGS + Enc.)* | `28 × 28` NEMA 11 `[DATASHEET]` | `51.00` `[DATASHEET]` | `41.50` `[DATASHEET]` | **`99.00`** *(incl. integrated enc.)* `[DATASHEET]` | **`Ø22.00`** × `≈ 1.5–2.0` `[DATASHEET]` | **`4× M3`** on `23.00 × 23.00 mm` (`4× M3×5 SHCS` to `ST-M3`, `[MANUAL p. 177]`) | **`[DISCREPANCY]` `Ø7.00` `[DATASHEET]` vs `Ø6.00` `[MANUAL p. 26/178]`** × **`20.00`** `[DATASHEET]` | Round/D-cut smooth shaft (no keyway; uses `2× M3×4` set screws) |
| **J5** `17LS19-1684E-200G-AR4` *(NEMA 17 Linear + Enc.)* | `42.3 × 42.3` NEMA 17 `[DATASHEET]` | `48.00` max `[DATASHEET]` | N/A (external lead screw) | `≈ 61` *(48 + 13 rear enc.)* `[DATASHEET]` | **`Ø22.00`** × `2.00` *(clears Part 17 `Ø25.40` bore)* | **`4× M3` on `31.00 × 31.00 mm`** (`4× M3×16 SHCS` thru Part 17 `[STL-VERIFIED]`) | **`Tr8×8` (`Ø8.00`) × `200.00 mm`** lead screw `[DATASHEET]` | N/A (drives `Ø25.40 × 3.81 mm` 3-hole POM nut; see §7.2.B) |
| **J6** `14HS11-1004D-EGS20-AR4` *(20:1 EGS + Enc.)* | `35 × 35` NEMA 14 motor; **`Ø35.00` cylindrical gearbox** `[STL-VERIFIED: Part 24 Ø35.12 bore + 4× corner reliefs]` | `28.00` `[DATASHEET]` | `49.50` `[DATASHEET]` | **`77.50`** *(motor + GB + enc.)* `[DATASHEET]` | **`Ø22.00`** × `≈ 1.5–2.0` `[DATASHEET]` | **Clamped inside Part 24 `Ø35.12` bore** via `4× M3×3` set screws at `Z = 2.50` `[STL-VERIFIED]` *(face `4× M3` on `BCD 26` unused)* | **`Ø8.00`** × **`20.00`** `[DATASHEET]` | **`3 × 3 mm`** key `[STL-VERIFIED: Part 26 3.00 × 1.10 keyway]`, `L = 12.00 mm` `[DATASHEET]` |

---

## 8. Consolidated Summary of STL-vs-Manual Discrepancies, Orientation Traps & Low-Confidence Flags

### 8.1 Major Engineering Discrepancies (STL vs. PDF Manual / Summary Guide / Datasheets)
| # | Affected Part(s) | Discrepancy Description | Verified Truth for CATIA V5 Modeling |
|---|---|---|---|
| **1** | **Part 3 (`J1 Spindle`)** | Expected hollow bore & upper flange in some summaries; raw STL is upside down. | **SOLID shaft (ZERO hollow bore!)**; `Ø50.00 × 15.00 mm` flange + `Ø25.40 × 3.00 mm` spigot sit at the **BOTTOM (pulley end)** (confirmed on PDF p. 67, 74, 78). Top `5× M6` holes are uniformly `72°` spaced (`BCD 35.00`, `+90°` aligned with flange flat). |
| **2** | **Part 7 (`J2 Arm`) vs. Part 8 (`J2 Spindle`)** | Summary prompt expected a radial `M8` tapped hole on `J2 Spindle`. | **`J2 Spindle` has ZERO radial holes.** The `M8` tapped hole (`Ø6.80` thru) is actually on **Part 7 (`J2 Arm`)** at **`(+14.40, +259.00)`** (verified visually on PDF p. 109 photo). |
| **3** | **Part 7 (`J2 Arm`) vs. Manual p. 147** | Manual p. 147 text says `"Secure the hall effect sensor and mount to the J2 Turret Housing"`, contradicting its own photo. | The `2× M3` J3 Hall-sensor holes (`28.00 mm` spacing) are on **Part 7 (`J2 Arm`)** at `(-18.50, +239.25)` & `(+9.50, +239.25)`, matching the PDF p. 147 photo. |
| **4** | **Part 10 (`J2 Motor Support`) & `J2 Motor Spacer 1/2`** | Manual p. 125 installs `4× M4×45` screws; users expect 4 motor holes on Part 10 and exact NEMA 23 `47.14 mm` square. | Part 10 has **EXACTLY `3×` motor holes** (`47.24 × 47.24 mm` square); the 4th screw passes through the open crescent mouth via `J2 Motor Spacer Part 1 & 2`, whose `4× Ø5.00` holes sit on **`BCD 68.00 mm` (`48.08 × 48.08 mm`)** (`+0.84/+0.94 mm` wider than Part 10 / NEMA 23, absorbed by `Ø5.00` clearance). |
| **5** | **Part 15 (`J4 Main Shaft`)** | PDF p. 27 drawing specifies McMaster `#1968T17` **`0.035"` (`0.89 mm`) thin wall** (`ID = 23.62 mm`). | STL measures **`3.05 mm` (`0.120"`) thick wall (`ID = 19.30 mm`)**, matching Manual p. 168's instruction to engage `M4×10` set screw **"~3 turns"** (`2.1 mm`). All `3× Ø3.30` holes are **SINGLE-WALL ONLY** and co-linear (`0°`). |
| **6** | **Part 18 (`J5 Housing`) & Part 21 (`J5 Idler Tension Block`)** | Manual p. 185 text (and summary guide) states `(2) M4×8 SHCS` mount the J5 Idler Tension Block. | **TYPO IN MANUAL!** Part 18 shelf holes at `(19.50, ±15.00)` are **`Ø2.50 mm` (M3 tap)**, Part 21 slots are **`3.40 / 3.50 mm`** wide with `6.50 mm` C-bore (`M3` SHCS clearance — `M4` cannot fit!), and BOM p. 28 includes `5× M3×8 SHCS`. Model **M3** here! |
| **7** | **Part 26 (`J6 Gripper Mount 8mm`)** | Prompt asked to check for 1 vs 2 stacked radial set-screw holes. | Contains **EXACTLY `1×` radial M4 set-screw** (`Ø3.30` at `Z = 10.50`, `-90°` on keyway) **PLUS `2×` stacked M2.5 blind holes** (`Ø2.05 × 8.00` at `Z = 6.00 & 12.00` on opposite `+90°` side for `J6 Limit Contact`). |
| **8** | **J4 Motor (`11HS20-0674D-EGS16-AR4`) & `XL 10T` Pulley** | Manual p. 26 & p. 178 specify **`XL 10T 6 mm bore`** pulley; Stepperonline's `11HS20-0674D-EGS16-AR4` product listing reports **`Ø7.00 mm` output shaft** (older PG14 variant was `6 mm`). | **Verify your physical J4 motor shaft (`6 mm` vs `7 mm`)** before finalizing the `XL 10T` pulley bore in CATIA! |
| **9** | **J5 POM Lead-Screw Nut (`17LS19-1684E-200G-AR4`)** | Some generic Stepperonline web summaries list `Ø22 mm` flange / `BCD 25.4 mm` (swapping values). | **Part 19 STL proves exact inch 3-hole POM nut geometry:** **`Ø25.40` (`1.00"`) flange** in `Ø25.50 × 4.00` pocket, **`Ø12.70` (`0.50"`) barrel**, **`3× M3` on `BCD 19.05 mm` (`0.750"`)**. |
| **10** | **DH Parameter `d4` (Forearm Length)** | `AR4 kinematic model (standard DH).xlsm` gives `d4 = 222.63 mm`, while Manual PDF p. 373 envelope drawing prints `222.94 mm`. | **`0.31 mm` discrepancy.** STL structural stackup (`35.34 + 15.25 + 172.00 = 222.59 mm`) agrees closely with the DH spreadsheet (`222.63 mm`). |

### 8.2 Raw STL Orientation Traps & Subtle CAD Artifacts (Important for Clean CATIA Modeling)
1. **5 Upside-Down Structural STLs:** Parts **2 (`J1 Turret Housing`)**, **3 (`J1 Spindle`)**, **8 (`J2 Spindle`)**, **22 (`J5 Bearing Post`)**, and **26 (`J6 Gripper Mount`)** are exported inverted along Z relative to their natural base/flange datum.
2. **4 Rotated / Shifted Structural STLs:**
   - **Part 1 (`J1 Base Plate`):** Rotated `+90°` in XY.
   - **Part 6 (`J2 Turret Housing`):** Standing sideways (mounting base at raw `X = 0`), plus `0.056 mm` offset between outer `R = 38.00` center and `Ø62.00` bore center, and asymmetric `#30206` bore depths (`17.02` vs `16.64 mm`).
   - **Part 16 (`J4 Motor Mount`):** Standing vertically in XZ.
   - **Part 19 (`J5 Carrier`):** Rotated **`-0.7325°`** about Z in raw STL (rotating `+0.7325°` snaps bushings to exact `(±9.00, ±14.00)` and belt-clamp arm to `0°/90°`, while leaving a tiny **`+0.51°` raw CAD skew** on the outer block walls—model block walls square in CATIA).
   - **Part 20 (`J5 Belt Carrier Clamp`):** Rotated **`-4.738°`** about Z in raw STL, with a **`0.33°` Z-draft** (`3.204 → 3.148 mm`, nominal `3.18 mm` = `1/8"`), and an **off-center** `Ø2.50` hole (`X = 5.50 mm` from one end, `9.55 mm` from the other).
3. **Minor Asymmetries / Artifacts Preserved in Source STLs:**
   - **Part 4 (`J1 Platform`):** `±X` preload holes sit at `Y = +0.009 / -0.010 mm` (model at `Y = 0.00`).
   - **Part 7 (`J2 Arm`):** Lower side-cover holes at `(-3.30, 47.48)` vs `(+3.40, 47.49)` (`0.10 mm` X-asymmetry).
   - **Part 21 (`J5 Idler Tension Block`):** Lower slot thru-width `3.50 mm` vs upper slot `3.40 mm` (`0.10 mm` asymmetry—model both `3.50 mm`).
   - **Part 23 (`J6 Main Bearing Arm`):** Nose arc `R = 25.00` intentionally centered at **`(+1.00, 0.00)`** (`+1.00 mm` ahead of `#30203` bore).
   - **`J4 Spacer 3/4/5 mm`:** One corner hole (`(26.50, 4.00)`) is `Ø4.31 mm` while the other 3 are `Ø4.00 mm`.
   - **Non-Manifold Extra STLs (`WT = False`):** `AR4-MK5 J2 Motor Spacer Part 2.STL` and `AR4-MK5 J5 Side Spacer.STL` have open/non-manifold edges (all 26 structural STLs are 100% watertight).

### 8.3 Low-Confidence / Coarser-Facet / Unverified COTS Items Summary
| Item | Category | Reason & Recommendation |
|---|---|---|
| Part 19 belt-clamp arm XL tooth-root tiny fillets (`R ≈ 0.30 mm`, `rms = 0.02–0.04 mm`) | `[COARSER FACETS]` | Standard `XL` (`5.08 mm` pitch, `1.27 mm` depth, `50°` tooth) trapezoid profile confirmed; model clean standard XL belt-tooth profile in CATIA. |
| Part 24 `±X` side boss pad circular arc (`Ø28.10 mm`, `rms = 0.014 mm`) | `[COARSER FACETS]` | Likely nominal `Ø28.00 mm` (`R = 14.00`) blended via `R = 3.00` fillets into `12.00 mm` vertical rib (`Y = ±6.00`). |
| `HTD-20 Long/Short`, `XL 15T`, `XL 10T` hub ODs, flange ODs & exact total lengths | `[UNVERIFIED COTS]` | Not present as STLs or drawings in workspace; only pitch/tooth ODs, bores, keyways, and Manual axial install offsets (`11 mm` on J1 XL15, `33 mm` on J3 HTD-20 Long, flush on HTD-20 Short) are verified. Measure kit pulleys or download supplier STEP files. |
| Stepperonline `ST-M3` bracket leg thickness & exact shaft height; exact pilot-boss heights & total encoder lengths for `EG10/EG50/YGS50/EGS16/EGS20` | `[UNVERIFIED COTS]` | No motor/bracket STEP or PDF drawings in workspace; download official Stepperonline `.STEP` / `.PDF` drawings for each `-AR4` SKU to verify exact rear encoder clearances. |
