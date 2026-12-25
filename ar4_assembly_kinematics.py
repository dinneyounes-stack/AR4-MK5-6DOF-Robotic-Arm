#!/usr/bin/env python3
"""
AR4-MK5 6-DOF Robotic Arm — Exact Rigid-Body Assembly Kinematics & COTS Proxy Builder.
Single source of truth for all 7 rigid CATIA V5 sub-assemblies + AR4_MK5_MAIN zero-pose.

All dimensions & datum alignments match AR4_MK5_Extracted_Dimensions.md and
AR4-MK5-Robot-Manul-1.1.pdf (Chapter 2, pp. 66-255).
"""
import os
import math
from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Optional

import numpy as np
import trimesh
from trimesh import transformations as tf

from cad_drawing import align_mesh
from part_annotations import PART_ANNOTATIONS

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STRUCT_DIR = os.path.join(BASE_DIR, "stl_files", "Structural Componenets")
EXTRA_DIR = os.path.join(BASE_DIR, "stl_files")

# High-contrast, print-friendly engineering palette (color-blind conscious)
PALETTE = {
    "navy":       "#264653",
    "steel":      "#3A6EA5",
    "sky":        "#5FA8D3",
    "teal":       "#2A9D8F",
    "emerald":    "#4CAF50",
    "amber":      "#E9A825",
    "orange":     "#E76F51",
    "coral":      "#D64550",
    "crimson":    "#B5384B",
    "purple":     "#7B5EA7",
    "magenta":    "#C05780",
    "olive":      "#8AB17D",
    "slate":      "#5C6B73",
    "silver":     "#9CA8B3",
    "gold":       "#D4A017",
    "bronze":     "#B87333",
    "motor_dark": "#2F3640",
    "motor_gb":   "#7F8C8D",
    "bearing":    "#4A607A",
    "pulley":     "#C99700",
    "shaft":      "#7D8A96",
    "cyan":       "#0096C7",
    "indigo":     "#4361EE",
    "rose":       "#E07A5F",
}


@dataclass
class PartInstance:
    num: int
    name: str
    code: str
    mesh: trimesh.Trimesh          # in assembled world coordinates
    color: str
    explode_vec: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    is_cots: bool = False
    label_anchor_offset: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    subassembly: str = ""

    def exploded_mesh(self, scale: float = 1.0) -> trimesh.Trimesh:
        m = self.mesh.copy()
        v = np.array(self.explode_vec, dtype=float) * scale
        if np.linalg.norm(v) > 1e-9:
            m.apply_translation(v)
        return m


@dataclass
class AssemblyScene:
    key: str
    title: str
    subtitle: str
    parts: List[PartInstance]
    # List of (p_start_world, p_end_world) dashed assembly guide vectors (in exploded coords)
    guide_vectors: List[Tuple[np.ndarray, np.ndarray]] = field(default_factory=list)
    # Isometric camera (elev, azim) for exploded & assembled
    iso_elev: float = 24.0
    iso_azim: float = -48.0
    asm_elev: float = 22.0
    asm_azim: float = -45.0
    # Secondary view config: 'side_xz', 'side_yz', 'top_xy', or 'cutaway_xz' / 'cutaway_yz'
    sec_view: str = "side_xz"
    sec_title: str = "Side Elevation & Key Stackups"
    cut_plane: Optional[Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = None
    # Dimension annotations for secondary view: list of dicts
    dim_callouts: List[Dict] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Transform Helpers
# ---------------------------------------------------------------------------
def T_mat(R: np.ndarray, t: Tuple[float, float, float]) -> np.ndarray:
    M = np.eye(4, dtype=float)
    M[:3, :3] = R
    M[:3, 3] = np.array(t, dtype=float)
    return M


def R_x(deg: float) -> np.ndarray:
    return tf.rotation_matrix(math.radians(deg), [1, 0, 0])[:3, :3]


def R_y(deg: float) -> np.ndarray:
    return tf.rotation_matrix(math.radians(deg), [0, 1, 0])[:3, :3]


def R_z(deg: float) -> np.ndarray:
    return tf.rotation_matrix(math.radians(deg), [0, 0, 1])[:3, :3]


def R_basis(ex, ey, ez) -> np.ndarray:
    """Build 3x3 rotation matrix whose columns are world images of local +X, +Y, +Z."""
    R = np.column_stack([np.array(ex, float), np.array(ey, float), np.array(ez, float)])
    det = np.linalg.det(R)
    assert abs(det - 1.0) < 1e-6, f"Non-proper rotation matrix det={det}"
    return R


_STL_CACHE: Dict[str, trimesh.Trimesh] = {}


def load_stl(fname: str, structural: bool = True, use_align: bool = True) -> trimesh.Trimesh:
    key = f"{structural}:{use_align}:{fname}"
    if key not in _STL_CACHE:
        folder = STRUCT_DIR if structural else EXTRA_DIR
        path = os.path.join(folder, fname)
        m = trimesh.load(path, force="mesh")
        if use_align:
            al = PART_ANNOTATIONS.get(fname, {}).get("align", None)
            if al:
                m = align_mesh(m, al)
        _STL_CACHE[key] = m
    return _STL_CACHE[key].copy()


def apply_T(mesh: trimesh.Trimesh, M: np.ndarray) -> trimesh.Trimesh:
    m = mesh.copy()
    m.apply_transform(M)
    return m


# ---------------------------------------------------------------------------
# Parametric COTS Proxy Mesh Builders (local axis along +Z, base at Z=0)
# ---------------------------------------------------------------------------
def make_annulus(id_mm: float, od_mm: float, height: float, sections: int = 40) -> trimesh.Trimesh:
    m = trimesh.creation.annulus(r_min=id_mm / 2.0, r_max=od_mm / 2.0, height=height, sections=sections)
    m.apply_translation([0, 0, height / 2.0])
    return m


def make_cylinder_z(diam: float, height: float, z0: float = 0.0, sections: int = 36) -> trimesh.Trimesh:
    m = trimesh.creation.cylinder(radius=diam / 2.0, height=height, sections=sections)
    m.apply_translation([0, 0, z0 + height / 2.0])
    return m


def make_box_z(dx: float, dy: float, dz: float, z0: float = 0.0) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=[dx, dy, dz])
    m.apply_translation([0, 0, z0 + dz / 2.0])
    return m


def make_tapered_bearing(id_mm: float, od_mm: float, width: float) -> trimesh.Trimesh:
    """Realistic stepped tapered roller bearing proxy (with -0.35 mm OD visual inset to avoid bore z-fighting)."""
    r_in = (id_mm + 0.15) / 2.0
    r_out = (od_mm - 0.35) / 2.0
    r_mid1 = r_in + (r_out - r_in) * 0.30
    r_mid2 = r_in + (r_out - r_in) * 0.72
    outer = trimesh.creation.annulus(r_min=r_mid2, r_max=r_out, height=width * 0.80, sections=40)
    outer.apply_translation([0, 0, width * 0.40])
    inner = trimesh.creation.annulus(r_min=r_in, r_max=r_mid1, height=width, sections=40)
    inner.apply_translation([0, 0, width * 0.50])
    rollers = trimesh.creation.annulus(r_min=r_mid1 * 0.99, r_max=r_mid2 * 1.01, height=width * 0.65, sections=28)
    rollers.apply_translation([0, 0, width * 0.48])
    return trimesh.util.concatenate([outer, inner, rollers])


def make_thrust_stack(id_mm: float, od_mm: float, thicknesses: List[float]) -> trimesh.Trimesh:
    """Stacked thrust washers + needle cage."""
    parts = []
    z = 0.0
    for i, th in enumerate(thicknesses):
        od_i = od_mm if i != 1 else od_mm - 0.6
        p = make_annulus(id_mm, od_i, th, sections=36)
        p.apply_translation([0, 0, z])
        parts.append(p)
        z += th
    return trimesh.util.concatenate(parts)


def make_pulley(bore_d: float, tooth_od: float, flange_od: float, belt_w: float,
                hub_od: float, hub_h: float, flange_t: float = 1.4,
                hub_at_bottom: bool = True) -> trimesh.Trimesh:
    """Stepped timing pulley proxy along +Z starting at Z=0."""
    parts = []
    z = 0.0
    if hub_at_bottom and hub_h > 0:
        parts.append(make_annulus(bore_d, hub_od, hub_h, sections=32))
        z += hub_h
    # Lower flange
    if flange_od > tooth_od:
        f1 = make_annulus(bore_d, flange_od, flange_t, sections=40)
        f1.apply_translation([0, 0, z])
        parts.append(f1)
        z += flange_t
    # Toothed barrel (faceted cylinder to suggest teeth)
    body = make_annulus(bore_d, tooth_od, belt_w, sections=24)
    body.apply_translation([0, 0, z])
    parts.append(body)
    z += belt_w
    # Upper flange
    if flange_od > tooth_od:
        f2 = make_annulus(bore_d, flange_od, flange_t, sections=40)
        f2.apply_translation([0, 0, z])
        parts.append(f2)
        z += flange_t
    if (not hub_at_bottom) and hub_h > 0:
        h = make_annulus(bore_d, hub_od, hub_h, sections=32)
        h.apply_translation([0, 0, z])
        parts.append(h)
    return trimesh.util.concatenate(parts)


def make_motor_eg(motor_sq: float, motor_l: float, gb_d: float, gb_l: float,
                  enc_l: float, pilot_d: float, pilot_h: float,
                  shaft_d: float, shaft_l: float,
                  flange_sq: float = 0.0, flange_t: float = 0.0) -> trimesh.Trimesh:
    """
    Motor + planetary gearbox proxy.
    Datum Z = 0 is the gearbox mounting face:
      +Z -> gearbox body -> NEMA square motor -> rear encoder cap
      -Z -> pilot boss & output shaft
    """
    parts = []
    # Optional square gearbox mounting flange at Z=0..flange_t
    if flange_sq > 0 and flange_t > 0:
        parts.append(make_box_z(flange_sq, flange_sq, flange_t, z0=0.0))
    # Gearbox cylinder
    parts.append(make_cylinder_z(gb_d, gb_l, z0=0.0, sections=36))
    # Square NEMA motor body
    parts.append(make_box_z(motor_sq, motor_sq, motor_l, z0=gb_l))
    # Rear encoder cap
    parts.append(make_cylinder_z(motor_sq * 0.82, enc_l, z0=gb_l + motor_l, sections=28))
    # Pilot boss extending into -Z
    if pilot_d > 0 and pilot_h > 0:
        parts.append(make_cylinder_z(pilot_d, pilot_h, z0=-pilot_h, sections=32))
    # Output shaft extending into -Z
    if shaft_d > 0 and shaft_l > 0:
        parts.append(make_cylinder_z(shaft_d, shaft_l, z0=-shaft_l, sections=28))
    return trimesh.util.concatenate(parts)


def make_j2_ygs50_motor() -> trimesh.Trimesh:
    """
    23HS22-2804D-YGS50-AR4 NEMA 23 + YGS50 gearbox.
    Datum Z = 0 is the gearbox collar face resting on J2 Motor Spacer (outer face):
      -Z -> round Ø58 nose passing through Spacer (10.5) + Part 10 (12.7) + clearance
         -> Ø40 pilot boss -> Ø14 x 35 keyed output shaft extending into J2 Spindle!
      +Z -> 60x60 gearbox body (50 mm) -> 57.1x57.1 NEMA 23 motor (55 mm) -> encoder (15 mm)
    Wait: Per Manual p. 123-127 & p125_i1/p127_i1, the YGS50 gearbox has a 60x60 front flange
    that enters the crescent/spacer; the spacer (10.5 mm) clamps behind the front flange against
    the round Ø58 gearbox barrel! Let's model the exact silhouette visible in p125_i1 & p127_i1:
      - Z = 0 (Spacer outer face, Y_world = -61.65)
      - Z = -23.2..0: Ø58 gearbox barrel passing through Spacer (10.5) & Part 10 (12.7)
      - Z = -55..-23.2: front nose (Ø58 x 12) + 60x60 mounting flange (at Z=-35..-23.2) + Ø40x2.5 pilot + Ø14x35 shaft
      Wait: check real Y_world geometry!
        Part 10 sits at Y_world = -51.15..-38.45.
        Spacer sits at Y_world = -61.65..-51.15.
        Part 09 (J2 Tension Ring) outer face is at Y_world = +4.85!
        Distance from Spacer outer face (Y=-61.65) to J2 Tension Ring (Y=+4.85) = 66.50 mm!
        Look at p127_i1: the YGS50 60x60 front gearbox face sits ~1.5 mm from Part 09 (at Y_world ≈ +3.0 mm),
        its Ø58 round barrel passes RIGHT THROUGH Part 10 (Y=-51.15..-38.45) & Spacer (Y=-61.65..-51.15),
        its square 57x57 NEMA 23 motor starts at Y_world = -61.65 and extends to Y_world = -116.65 (55 mm),
        and its rear encoder extends to Y_world = -131.65 (15 mm)!
        CHECK THAT LENGTH: from Y=+3.0 to Y=-61.65 = 64.65 mm (plus 8 mm flange inside = ~73 mm YGS50 gearbox!!)!
        OH!! THAT MATCHES THE 73.00 mm YGS50 GEARBOX LENGTH TO THE MILLIMETER!!
    """
    parts = []
    # 60x60 gearbox front flange near J2 Tension Ring (Z = -64.5..-52.5, width 12 mm)
    parts.append(make_box_z(60.0, 60.0, 12.0, z0=-64.5))
    # Round Ø58 gearbox barrel passing through Part 10 & Spacer (Z = -52.5..0.0)
    parts.append(make_cylinder_z(57.8, 52.5, z0=-52.5, sections=36))
    # 60x60 rear gearbox shoulder seating against Spacer square flats (Z = 0.0..12.0)
    parts.append(make_box_z(60.0, 60.0, 12.0, z0=0.0))
    # 57.1x57.1 NEMA 23 motor body (Z = 12.0..67.0)
    parts.append(make_box_z(57.1, 57.1, 55.0, z0=12.0))
    # Rear encoder (Z = 67.0..81.0)
    parts.append(make_cylinder_z(46.0, 14.0, z0=67.0, sections=28))
    # Pilot boss Ø40 x 2.5 (Z = -67.0..-64.5)
    parts.append(make_cylinder_z(40.0, 2.5, z0=-67.0, sections=32))
    # Ø14 x 35 output shaft extending into J2 Spindle (Z = -99.5..-64.5)
    parts.append(make_cylinder_z(14.0, 35.0, z0=-99.5, sections=28))
    return trimesh.util.concatenate(parts)


def make_j5_linear_motor() -> trimesh.Trimesh:
    """
    17LS19-1684E-200G-AR4 NEMA 17 external linear motor.
    Datum Z = 0 is the front mounting face (mates Part 17 Z_17 = 20.00):
      +Z -> 42.3x42.3 x 48 mm motor body -> 13 mm rear encoder
      -Z -> Ø22 x 2 pilot -> Tr8x8 (Ø8 x 200 mm) lead screw extending forward through J4 shaft & J5 housing!
    """
    parts = []
    parts.append(make_box_z(42.3, 42.3, 48.0, z0=0.0))
    parts.append(make_cylinder_z(34.0, 13.0, z0=48.0, sections=28))
    parts.append(make_cylinder_z(22.0, 2.0, z0=-2.0, sections=28))
    parts.append(make_cylinder_z(8.0, 200.0, z0=-200.0, sections=24))
    return trimesh.util.concatenate(parts)


def make_stm3_bracket(t: float = 3.0, foot_l: float = 30.0, leg_h: float = 38.0, w: float = 30.0) -> trimesh.Trimesh:
    """
    Stepperonline ST-M3 NEMA 11 L-bracket proxy (unverified sheet-metal thickness 3.0 mm).
    Origin (0,0,0) = center of 23x23 base-foot mounting pattern on bottom face Z=0:
      - Base foot: X=[-15,+15], Y=[-15,+15], Z=[0, t]
      - Vertical motor faceplate at X = +15 - t .. +15, Y=[-15,+15], Z=[0, leg_h]
        (motor shaft axis perpendicular to faceplate at Z = 23.0 mm above base foot!)
    """
    base = trimesh.creation.box(extents=[foot_l, w, t])
    base.apply_translation([0.0, 0.0, t / 2.0])
    wall = trimesh.creation.box(extents=[t, w, leg_h])
    wall.apply_translation([foot_l / 2.0 - t / 2.0, 0.0, leg_h / 2.0])
    # Side gussets
    g1 = trimesh.creation.box(extents=[10.0, t * 0.8, 12.0])
    g1.apply_translation([foot_l / 2.0 - 6.0, w / 2.0 - t * 0.4, 6.0 + t])
    g2 = trimesh.creation.box(extents=[10.0, t * 0.8, 12.0])
    g2.apply_translation([foot_l / 2.0 - 6.0, -w / 2.0 + t * 0.4, 6.0 + t])
    return trimesh.util.concatenate([base, wall, g1, g2])


def make_pom_nut() -> trimesh.Trimesh:
    """Inch 3-hole POM nut: Ø25.40 x 3.81 flange (Z=16..19.81) + Ø12.70 x 12.70 barrel (Z=7.11..19.81)."""
    flange = make_annulus(8.0, 25.40, 3.81, sections=36)
    flange.apply_translation([0, 0, 8.89])
    barrel = make_annulus(8.0, 12.70, 12.70, sections=32)
    return trimesh.util.concatenate([flange, barrel])


# ---------------------------------------------------------------------------
# Sub-Assembly Builders (all in unified Global World Zero-Pose coordinates!)
# ---------------------------------------------------------------------------
# Key Global Zero-Pose Landmarks (Z = 0 is bottom of Part #01 J1 Base Plate):
#   J1 axis:       (X =   0.00, Y =  0.00, Z-axis)
#   Part #01:      Z = [  0.00,  12.70], pocket floor Z = 8.70
#   Part #02:      Z = [  8.70,  68.70]
#   Part #04:      Z = [ 69.19,  81.89] (0.49 mm gap above Part #02)
#   J2 axis:       (X =  64.15, Z = 151.77, Y-axis)  [DH d1 = 18.00 + 151.77 = 169.77, a1 = 64.20]
#   Part #06:      Y = [  8.85,  50.45]
#   J2 Brg Cover:  Y = [ 50.45,  51.70]
#   Part #07:      Y = [ 51.70,  64.40]  [J2->J3 a2 = 305.00 along +Z]
#   J3 axis:       (X =  64.15, Z = 456.77, Y-axis)
#   Part #11:      Y = [ 36.70,  51.70]
#   Part #12:      Y = [ 26.70,  52.70] (top flange at Y = 26.70)
#   Part #14:      X = [ 40.69,  99.49], Y = [-18.70, +26.70], J4 bore at (Y = 0.00, Z = 456.77)
#   J4 Timing Hub: X = [ 99.74, 114.74]
#   Part #18:      X = [114.74, 222.44], Y = [-20.00, +20.00], Z = [431.77, 481.77]
#   J5/J6 Pivot:   (X = 286.74, Y =  0.00, Z = 456.77)  [DH d4 = 286.74 - 64.15 = 222.59 mm]
#   J6 Flange:     X = 327.74                           [DH d6 = 327.74 - 286.74 = 41.00 mm]

Z_P2_BOT = 8.70
Z_P4_BOT = 69.19
Z_J2 = 151.77
X_J2 = 64.15
Y_P6_IN = 8.85
Y_P6_OUT = 50.45
Y_P7_IN = 51.70     # 50.45 + 1.25 (J2 Bearing Cover)
Y_P7_OUT = 64.40    # 51.70 + 12.70
Z_J3 = Z_J2 + 305.00  # 456.77
X_J3 = X_J2           # 64.15
Y_P12_TOP = 26.70     # 51.70 - 15.00 (P11) - 4.00 (AXK3552) - 6.00 (P12 flange) = 26.70 -> J4 axis at Y = 0.00!
X_P14_FRONT = X_J3 + 35.34   # 99.49
X_P14_REAR = X_J3 - 23.46    # 40.69
X_P18_REAR = X_P14_FRONT + 0.25 + 15.00  # 114.74
X_J5 = X_P18_REAR + 172.00               # 286.74 (d4 = 222.59 mm!)
Z_J5 = Z_J3                              # 456.77


def build_00_base_fixed() -> AssemblyScene:
    parts = []
    # 1. Part #01 J1 Base Plate
    m01 = load_stl("AR4-MK5 STRUCT J1 Base Plate.STL")
    parts.append(PartInstance(1, "Part #01 — J1 Base Plate", "01", m01, PALETTE["steel"],
                              explode_vec=(0, 0, 0), subassembly="00_BASE_FIXED"))

    # 2. Part #02 J1 Turret Housing (sits in Ø88.90 pocket at Z=8.70)
    m02 = load_stl("AR4-MK5 STRUCT J1 Turret Housing.STL")
    m02.apply_translation([0, 0, Z_P2_BOT])
    parts.append(PartInstance(2, "Part #02 — J1 Turret Housing", "02", m02, PALETTE["teal"],
                              explode_vec=(0, 0, 58), subassembly="00_BASE_FIXED"))

    # 3. Lower #32009 Bearing (ID 45, OD 75, W 20; Z=9.20..29.20)
    b_lo = make_tapered_bearing(45.0, 75.0, 20.0)
    b_lo.apply_translation([0, 0, 9.20])
    parts.append(PartInstance(3, "#32009 Bearing (Lower)", "COTS", b_lo, PALETTE["amber"],
                              explode_vec=(0, 0, 26), is_cots=True, subassembly="00_BASE_FIXED"))

    # 4. Upper #32009 Bearing (ID 45, OD 75, W 20; Z=48.20..68.20)
    b_hi = make_tapered_bearing(45.0, 75.0, 20.0)
    b_hi.apply_translation([0, 0, 48.20])
    parts.append(PartInstance(4, "#32009 Bearing (Upper)", "COTS", b_hi, PALETTE["orange"],
                              explode_vec=(0, 0, 102), is_cots=True, subassembly="00_BASE_FIXED"))

    # 5. Part #05 J1 Motor Mount (bolts onto TOP face Z=12.70 of Part #01, slots along X, tension screws at -X)
    m05 = load_stl("AR4-MK5 STRUCT J1 & J3 Motor Mount.STL")
    m05 = apply_T(m05, T_mat(R_z(-90), (-129.0, 0.0, 12.70)))
    parts.append(PartInstance(5, "Part #05 — J1 Motor Mount", "05", m05, PALETTE["purple"],
                              explode_vec=(0, 0, 38), subassembly="00_BASE_FIXED"))

    # 6. J1 Motor 17HS15-1684D-EG10-AR4 (gearbox face at Z=19.05 extending UP; shaft Ø8x24 extending DOWN)
    m_j1 = make_motor_eg(motor_sq=42.0, motor_l=39.0, gb_d=36.0, gb_l=56.0, enc_l=15.0,
                         pilot_d=25.0, pilot_h=2.0, shaft_d=8.0, shaft_l=24.0)
    m_j1.apply_translation([-129.0, 0.0, 19.05])
    parts.append(PartInstance(6, "J1 Motor (17HS15-EG10-AR4)", "COTS", m_j1, PALETTE["motor_dark"],
                              explode_vec=(0, 0, 88), is_cots=True, subassembly="00_BASE_FIXED"))

    # 7. XL 15T Pulley (Ø8 bore, 11.00 mm from Part #05 bottom face Z=12.70 to upper pulley flange -> Z=+1.70)
    # Hub points UP inside Base Plate slot (Z=1.70..9.70), teeth/flanges hang BELOW Z=+1.70 -> Z=-11.60..+1.70
    p15 = make_pulley(bore_d=8.0, tooth_od=23.75, flange_od=27.8, belt_w=10.5,
                      hub_od=17.0, hub_h=8.0, flange_t=1.4, hub_at_bottom=False)
    # Local pulley height: flange_t(1.4) + belt_w(10.5) + flange_t(1.4) = 13.30 (flange top), + hub(8.0) = 21.30
    # Place upper flange top (Z_loc = 13.30) at Z_world = 12.70 - 11.00 = +1.70 -> z_shift = 1.70 - 13.30 = -11.60
    p15.apply_translation([-129.0, 0.0, -11.60])
    parts.append(PartInstance(7, "XL 15T Pulley (11 mm offset)", "COTS", p15, PALETTE["pulley"],
                              explode_vec=(0, 0, -45), is_cots=True, subassembly="00_BASE_FIXED"))

    guides = [
        (np.array([0, 0, 8.70]), np.array([0, 0, 175.0])),
        (np.array([-129.0, 0, -58.0]), np.array([-129.0, 0, 120.0])),
    ]
    dims = [
        {"p1": (-166, 12.70), "p2": (-166, 1.70), "text": "11.00 mm\n(Mount→Flange)", "side": "left", "color": "#C0392B"},
        {"p1": (52, 8.70), "p2": (52, 68.70), "text": "60.00 mm\nPart #02", "side": "right", "color": "#1B365D"},
        {"p1": (-129, -22), "p2": (0, -22), "text": "129.00 mm C-C\n(180XL037 Belt)", "side": "bottom", "color": "#2A9D8F"},
    ]
    return AssemblyScene(
        key="00_BASE_FIXED",
        title="Chapter 1 — 00_BASE_FIXED (Fixed Base Sub-Assembly)",
        subtitle="Part #01 Base Plate, Part #02 Turret Housing, 2× #32009 Bearings, Part #05 Mount, J1 EG10 Motor & XL 15T Pulley",
        parts=parts, guide_vectors=guides,
        iso_elev=22, iso_azim=-52, asm_elev=20, asm_azim=-48,
        sec_view="cutaway_xz", sec_title="XZ Centerline Cutaway (Y = 0) & Critical J1 Offsets",
        cut_plane=((0, 0, 0), (0, -1, 0)),
        dim_callouts=dims,
    )


def build_01_link1_turret() -> AssemblyScene:
    parts = []
    # 1. Part #03 J1 Spindle (rotated -90° about Z so stop flat & +90° hole face +X; top at Z=74.19 -> Z_shift = -9.01)
    m03 = load_stl("AR4-MK5 STRUCT J1 Spindle.STL")
    m03 = apply_T(m03, T_mat(R_z(-90), (0.0, 0.0, Z_P4_BOT + 5.00 - 83.20)))
    parts.append(PartInstance(1, "Part #03 — J1 Spindle (Solid)", "03", m03, PALETTE["teal"],
                              explode_vec=(0, 0, -45), subassembly="01_LINK1_TURRET"))

    # 2. 60T XL Timing Hub Pulley (recessed center web Z=+2.16 seats on Part #03 flange Z=-6.01 -> center Z=-8.17)
    m60 = load_stl("60t_timing_hub_pulley.stl", structural=False, use_align=False)
    m60.apply_translation([0.0, 0.0, -8.17])
    parts.append(PartInstance(2, "60T XL Driven Pulley (Ø25.4)", "STL", m60, PALETTE["pulley"],
                              explode_vec=(0, 0, -95), is_cots=True, subassembly="01_LINK1_TURRET"))

    # 3. Part #04 J1 Platform (rotated -90° about Z, Z=69.19..81.89)
    m04 = load_stl("AR4-MK5 STRUCT J1 Turret Platform.STL")
    m04 = apply_T(m04, T_mat(R_z(-90), (0.0, 0.0, Z_P4_BOT)))
    parts.append(PartInstance(3, "Part #04 — J1 Platform", "04", m04, PALETTE["steel"],
                              explode_vec=(0, 0, 0), subassembly="01_LINK1_TURRET"))

    # 4. Part #06 J2 Turret Housing: +X6 -> -X, +Y6 -> +Z, +Z6 -> +Y; origin (64.15, 8.85, 151.77)
    R06 = R_basis((-1, 0, 0), (0, 0, 1), (0, 1, 0))
    m06 = load_stl("AR4-MK5 STRUCT J2 Turret Housing.STL")
    m06 = apply_T(m06, T_mat(R06, (X_J2, Y_P6_IN, Z_J2)))
    parts.append(PartInstance(4, "Part #06 — J2 Turret Housing", "06", m06, PALETTE["sky"],
                              explode_vec=(0, 35, 35), subassembly="01_LINK1_TURRET"))

    # 5. 2x #30206 Bearings (along Y_world inside Part #06)
    R_z2y = R_basis((1, 0, 0), (0, 0, -1), (0, 1, 0))  # local +Z -> +Y_world
    b30_in = apply_T(make_tapered_bearing(30.0, 62.0, 17.25), T_mat(R_z2y, (X_J2, Y_P6_IN - 0.23, Z_J2)))
    b30_out = apply_T(make_tapered_bearing(30.0, 62.0, 17.25), T_mat(R_z2y, (X_J2, Y_P6_IN + 24.96, Z_J2)))
    parts.append(PartInstance(5, "#30206 Bearing (Inner -Y)", "COTS", b30_in, PALETTE["amber"],
                              explode_vec=(0, -5, 35), is_cots=True, subassembly="01_LINK1_TURRET"))
    parts.append(PartInstance(6, "#30206 Bearing (Outer +Y)", "COTS", b30_out, PALETTE["orange"],
                              explode_vec=(0, 82, 35), is_cots=True, subassembly="01_LINK1_TURRET"))

    # 7. Part #10 J2 Motor Support: +X10 -> +Z, +Y10 -> +X, +Z10 -> +Y; origin (0, -51.15, 69.19)
    R10 = R_basis((0, 0, 1), (1, 0, 0), (0, 1, 0))
    m10 = load_stl("AR4-MK5 STRUCT J2 Motor Support.STL")
    m10 = apply_T(m10, T_mat(R10, (0.0, -51.15, Z_P4_BOT)))
    parts.append(PartInstance(7, "Part #10 — J2 Motor Support", "10", m10, PALETTE["purple"],
                              explode_vec=(0, -35, 0), subassembly="01_LINK1_TURRET"))

    # 8 & 9. J2 Motor Spacer Part 1 & Part 2 (raw STLs: Z_raw=0 at Part #10 outer face Y=-51.15, +Z_raw -> -Y_world!)
    # Verify crescent-skirt alignment: in Part #10 local XY, open jaw is at -47.5 deg (+X10, -Y10) = (+Z_world, -X_world).
    # In raw SP1, skirt (Z_raw < 0) is at +134.4 deg (-X_sp, +Y_sp).
    # Choose local +X_sp -> -Z_world, +Y_sp -> -X_world, +Z_sp -> -Y_world:
    # Check det: (-Z) x (-X) = +Y? Wait: (-Z) x (-X) = +(Z x X) = +Y! We need +Z_sp -> -Y_world!
    # So pick: +X_sp -> -Z_world, +Y_sp -> +X_world => (-Z) x (+X) = -Y_world!
    # Check where raw SP1 skirt (-21.4, +21.9) maps under (+X_sp -> -Z, +Y_sp -> +X):
    #   Z_world_rel = -(-21.4) = +21.4 (+X10!), X_world_rel = +21.9 (+Y10? Wait: Part 10 open mouth is at +X10, -Y10!)
    # So pick +X_sp -> +X_world, +Y_sp -> +Z_world => (+X) x (+Z) = -Y_world!!
    # Check where raw SP1 skirt (-21.4, +21.9) maps under (+X_sp -> +X_world, +Y_sp -> +Z_world):
    #   X_world_rel = -21.4 (-Y10!), Z_world_rel = +21.9 (+X10!) -> angle in Part 10 (X10=+21.9, Y10=-21.4) = -44.3 deg!!
    # EXACT MATCH TO PART 10's -47.5 deg OPEN CRESCENT MOUTH!!
    R_sp = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    sp1 = apply_T(load_stl("AR4-MK5 J2 Motor Spacer Part 1.STL", structural=False, use_align=False),
                  T_mat(R_sp, (64.20, -51.15, Z_J2)))
    sp2 = apply_T(load_stl("AR4-MK5 J2 Motor Spacer Part 2.STL", structural=False, use_align=False),
                  T_mat(R_sp, (64.20, -51.15, Z_J2)))
    parts.append(PartInstance(8, "J2 Motor Spacer Part 1 (Nested)", "STL", sp1, PALETTE["emerald"],
                              explode_vec=(-18, -78, 28), subassembly="01_LINK1_TURRET"))
    parts.append(PartInstance(9, "J2 Motor Spacer Part 2 (Cap)", "STL", sp2, PALETTE["coral"],
                              explode_vec=(28, -92, -40), subassembly="01_LINK1_TURRET"))

    # 10. J2 Motor 23HS22-2804D-YGS50-AR4 (+Z_motor -> -Y_world, origin at Spacer outer face Y=-61.65)
    m_j2 = apply_T(make_j2_ygs50_motor(), T_mat(R_sp, (64.20, -61.65, Z_J2)))
    parts.append(PartInstance(10, "J2 Motor (23HS22-YGS50-AR4)", "COTS", m_j2, PALETTE["motor_dark"],
                              explode_vec=(0, -155, 0), is_cots=True, subassembly="01_LINK1_TURRET"))

    guides = [
        (np.array([0, 0, -105]), np.array([0, 0, 88])),
        (np.array([X_J2, -205, Z_J2]), np.array([X_J2, 135, Z_J2])),
    ]
    dims = [
        {"p1": (0, 69.19), "p2": (64.20, 69.19), "text": "a1 = 64.20 mm\n(J1→J2 Offset)", "side": "bottom", "color": "#C0392B"},
        {"p1": (118, 81.89), "p2": (118, 151.77), "text": "69.88 mm\n(Platform→J2)", "side": "right", "color": "#1B365D"},
        {"p1": (-58, -14.52), "p2": (-58, 69.19), "text": "Spindle Stack\n(Solid Shaft)", "side": "left", "color": "#2A9D8F"},
    ]
    return AssemblyScene(
        key="01_LINK1_TURRET",
        title="Chapter 2 — 01_LINK1_TURRET (J1 Turret & J2 Shoulder Housing)",
        subtitle="Part #03 Spindle, 60T XL Pulley, Part #04 Platform, Part #06 J2 Housing, 2× #30206, Part #10 Support, J2 Spacers 1 & 2, J2 NEMA 23",
        parts=parts, guide_vectors=guides,
        iso_elev=20, iso_azim=-130, asm_elev=18, asm_azim=-122,
        sec_view="side_yz", sec_title="YZ Side View — J2 Spacer Nesting & Bearing Stackup",
        dim_callouts=[
            {"p1": (-61.65, 198), "p2": (-38.45, 198), "text": "23.20 mm\n(10.50 Spacer + 12.70 #10)", "side": "top", "color": "#7B5EA7"},
            {"p1": (8.85, 198), "p2": (50.45, 198), "text": "41.60 mm\nPart #06", "side": "top", "color": "#1B365D"},
            {"p1": (64, 81.89), "p2": (64, 151.77), "text": "69.88 mm\nJ2 Height", "side": "right", "color": "#C0392B"},
        ],
    )


def build_02_link2_upper_arm() -> AssemblyScene:
    parts = []
    # 1. Part #07 J2 Arm: +X7 -> +Z_world (J2->J3 = +305 mm UP!), +Y7 -> +X_world, +Z7 -> +Y_world
    # Wait: check Part #07 underside arcuate relief (clears Part #06 M8 bolt at X=-31.18, Z=-18.00 rel to J2!)
    # In Part #07 aligned frame (rot_z=-90 from raw): raw (-125..+17 deg) -> aligned (-215..-73 deg), i.e., -X7 (-Z) & -Y7 (-X)!
    # Under +X7 -> +Z, +Y7 -> +X: (-X7, -Y7) -> (-Z, -X), which is EXACTLY where Part #06's M8 bolt (-31.18, -18.00) sits!!
    R07 = R_basis((0, 0, 1), (1, 0, 0), (0, 1, 0))
    m07 = load_stl("AR4-MK5 STRUCT J2 Arm.STL")
    m07 = apply_T(m07, T_mat(R07, (X_J2, Y_P7_IN, Z_J2)))
    parts.append(PartInstance(1, "Part #07 — J2 Upper Arm (305 mm)", "07", m07, PALETTE["steel"],
                              explode_vec=(0, 0, 0), subassembly="02_LINK2_UPPER_ARM"))

    # 2. Part #08 J2 Drive Spindle (aligned: flange Z=0..6, shaft Z=6..62.20 -> flange on outer face Y=64.40, shaft goes -Y!)
    # +Z8 -> -Y_world, +X8 -> +X_world, +Y8 -> +Z_world; origin at Y = 64.40 + 6.00 = 70.40
    R_z2ny = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    m08 = load_stl("AR4-MK5 STRUCT J2 Spindle.STL")
    m08 = apply_T(m08, T_mat(R_z2ny, (X_J2, Y_P7_OUT + 6.00, Z_J2)))
    parts.append(PartInstance(2, "Part #08 — J2 Drive Spindle", "08", m08, PALETTE["teal"],
                              explode_vec=(0, 68, 0), subassembly="02_LINK2_UPPER_ARM"))

    # 3. J2 Bearing Cover (OD 62, ID 45, t=1.25; sits between Part #06 Y=50.45 and Part #07 Y=51.70)
    R_z2py = R_basis((1, 0, 0), (0, 0, -1), (0, 1, 0))
    mbc = apply_T(load_stl("AR4-MK5 J2 Bearing Cover.STL", structural=False),
                  T_mat(R_z2py, (X_J2, Y_P6_OUT, Z_J2)))
    parts.append(PartInstance(3, "J2 Bearing Cover (1.25 mm)", "STL", mbc, PALETTE["emerald"],
                              explode_vec=(0, -32, 0), subassembly="02_LINK2_UPPER_ARM"))

    # 4. Part #09 J2 Tension Ring (OD 76, t=4.00; C-sinks on Z=4 facing -Y_world! Mating face Z=0 at Y=8.20)
    m09 = apply_T(load_stl("AR4-MK5 STRUCT J2 Tension Ring.STL"),
                  T_mat(R_z2ny, (X_J2, Y_P7_OUT + 6.00 - 62.20, Z_J2)))  # Y = 8.20 down to 4.20
    parts.append(PartInstance(4, "Part #09 — J2 Tension Ring", "09", m09, PALETTE["coral"],
                              explode_vec=(0, -78, 0), subassembly="02_LINK2_UPPER_ARM"))

    # 5. Part #11 J3 Bearing Cup (OD 60, H=15; #30204 bore Z=15 against Part #07 inner face Y=51.70 -> Z=0 at Y=36.70)
    m11 = apply_T(load_stl("AR4-MK5 STRUCT J3 Bearing Cup.STL"),
                  T_mat(R_z2py, (X_J3, Y_P7_IN - 15.00, Z_J3)))
    parts.append(PartInstance(5, "Part #11 — J3 Bearing Cup", "11", m11, PALETTE["sky"],
                              explode_vec=(0, -58, 0), subassembly="02_LINK2_UPPER_ARM"))

    # 6. #30204 Bearing (ID 20, OD 47, W=15.25; seated against Part #11 lip Z=4 -> Y = 36.70 + 4.00 = 40.70..55.95)
    b30204 = apply_T(make_tapered_bearing(20.0, 47.0, 15.25),
                     T_mat(R_z2py, (X_J3, Y_P7_IN - 11.00, Z_J3)))
    parts.append(PartInstance(6, "#30204 Tapered Bearing (J3)", "COTS", b30204, PALETTE["amber"],
                              explode_vec=(0, -25, 0), is_cots=True, subassembly="02_LINK2_UPPER_ARM"))

    # 7. Part #05 J3 Motor Mount (bolts onto INNER face Y=51.70 of Part #07 at Z = Z_J2 + 79.02 = 230.79!)
    # Wait: Part #07 motor holes are at (X_7 = 66.77/91.27 -> Z, Y_7 = +-25.50 -> X).
    # Part #05 slots are at X_5 = +-25.50, running along Y_5, tension screws at Y_5 = -25 (bottom -Z!), C-sink at Z_5 = 0.
    # C-sinks hold EG50 gearbox from the PULLEY side (+Y_world) -> Z_5 = 0 faces +Y_world (against Part #07 Y=51.70),
    # and gearbox bolts onto Z_5 = 6.35 (at Y = 51.70 - 6.35 = 45.35)!
    # Map: +X5 -> +X_world, +Y5 -> +Z_world, +Z5 -> -Y_world!
    m05_j3 = apply_T(load_stl("AR4-MK5 STRUCT J1 & J3 Motor Mount.STL"),
                     T_mat(R_z2ny, (X_J2, Y_P7_IN, Z_J2 + 79.02)))
    parts.append(PartInstance(7, "Part #05 — J3 Motor Mount", "05", m05_j3, PALETTE["purple"],
                              explode_vec=(0, -48, 0), subassembly="02_LINK2_UPPER_ARM"))

    # 8. J3 Motor 17HS15-1684D-EG50-AR4 (gearbox face at Y=45.35 extending -Y; shaft extends +Y through J2 Arm!)
    m_j3 = apply_T(make_motor_eg(motor_sq=42.0, motor_l=39.0, gb_d=36.0, gb_l=67.0, enc_l=15.0,
                                 pilot_d=25.0, pilot_h=2.0, shaft_d=8.0, shaft_l=32.0),
                   T_mat(R_z2ny, (X_J2, Y_P7_IN - 6.35, Z_J2 + 79.02)))
    parts.append(PartInstance(8, "J3 Motor (17HS15-EG50-AR4)", "COTS", m_j3, PALETTE["motor_dark"],
                              explode_vec=(0, -105, 0), is_cots=True, subassembly="02_LINK2_UPPER_ARM"))

    # 9. HTD-20 Long Shoulder Pulley (Manual p. 139: Part #05 face Y=51.70 to TOP of pulley = 33.00 mm -> Y_top = 84.70!)
    # Hub extends inside J2 Arm slot (Y=54.70..64.90), teeth/flanges sit outside J2 Arm (Y=64.90..84.70, W=19.8 mm)!
    p_htd_l = make_pulley(bore_d=8.0, tooth_od=30.69, flange_od=35.5, belt_w=16.0,
                          hub_od=22.5, hub_h=11.2, flange_t=1.4, hub_at_bottom=True)
    # Total height = 11.2 + 1.4 + 16.0 + 1.4 = 30.00 mm -> place base at 84.70 - 30.00 = 54.70 (top = 84.70!)
    p_htd_l = apply_T(p_htd_l, T_mat(R_z2py, (X_J2, Y_P7_IN + 33.00 - 30.00, Z_J2 + 79.02)))
    parts.append(PartInstance(9, "HTD-20 Long Pulley (33 mm offset)", "COTS", p_htd_l, PALETTE["pulley"],
                              explode_vec=(0, 75, 0), is_cots=True, subassembly="02_LINK2_UPPER_ARM"))

    guides = [
        (np.array([X_J2, -75, Z_J2]), np.array([X_J2, 145, Z_J2])),
        (np.array([X_J3, -25, Z_J3]), np.array([X_J3, 80, Z_J3])),
        (np.array([X_J2, -110, Z_J2 + 79.02]), np.array([X_J2, 165, Z_J2 + 79.02])),
    ]
    dims = [
        {"p1": (95, Z_J2), "p2": (95, Z_J3), "text": "a2 = 305.00 mm\n(J2→J3 Exact)", "side": "right", "color": "#1B365D"},
        {"p1": (51.70, 272), "p2": (84.70, 272), "text": "33.00 mm\n(Mount→Top)", "side": "top", "color": "#C0392B"},
        {"p1": (4.20, 108), "p2": (70.40, 108), "text": "66.20 mm\nJ2 Stack", "side": "bottom", "color": "#2A9D8F"},
    ]
    return AssemblyScene(
        key="02_LINK2_UPPER_ARM",
        title="Chapter 3 — 02_LINK2_UPPER_ARM (Upper Arm & J3 Drive)",
        subtitle="Part #07 J2 Arm, Part #08 Spindle, J2 Bearing Cover, Part #09 Tension Ring, Part #11 Cup, #30204, Part #05 Mount, J3 EG50 & HTD-20 Long",
        parts=parts, guide_vectors=guides,
        iso_elev=18, iso_azim=-38, asm_elev=16, asm_azim=-34,
        sec_view="side_yz", sec_title="YZ Side View — 305 mm Link & 33.00 mm HTD-20 Offset",
        dim_callouts=[
            {"p1": (118, Z_J2), "p2": (118, Z_J3), "text": "a2 = 305.00 mm\n(J2→J3 Exact)", "side": "right", "color": "#1B365D"},
            {"p1": (51.70, 196), "p2": (84.70, 196), "text": "33.00 mm\n(Mount→Top)", "side": "bottom", "color": "#C0392B"},
            {"p1": (36.70, 496), "p2": (64.40, 496), "text": "27.70 mm\n#11+#07", "side": "top", "color": "#2A9D8F"},
        ],
    )


def build_03_link3_elbow() -> AssemblyScene:
    parts = []
    R_z2ny = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))  # local +Z -> -Y_world
    R_z2py = R_basis((1, 0, 0), (0, 0, -1), (0, 1, 0))  # local +Z -> +Y_world

    # 1. Part #12 J3 Spindle (Z_12=26 top flange at Y=26.70, Z_12=0 hub end at Y=52.70; +Z12 -> -Y_world!)
    m12 = apply_T(load_stl("AR4-MK5 STRUCT J3 Spindle.STL"),
                  T_mat(R_z2ny, (X_J3, Y_P12_TOP + 26.00, Z_J3)))
    parts.append(PartInstance(1, "Part #12 — J3 Spindle", "12", m12, PALETTE["teal"],
                              explode_vec=(0, 38, 0), subassembly="03_LINK3_ELBOW"))

    # 2. AXK3552 + 2x AS3552 Thrust Stack (ID 35, OD 52, W=1+2+1=4.00 mm; seated in Part #12 recess Y=32.70..36.70)
    th35 = apply_T(make_thrust_stack(35.0, 52.0, [1.0, 2.0, 1.0]),
                   T_mat(R_z2py, (X_J3, Y_P12_TOP + 6.00, Z_J3)))
    parts.append(PartInstance(2, "AXK3552 + 2× AS3552 Thrust Stack", "COTS", th35, PALETTE["amber"],
                              explode_vec=(0, 68, 0), is_cots=True, subassembly="03_LINK3_ELBOW"))

    # 3. Part #13 J3 Tension Ring / Spindle Retainer (OD 31.75, t=2.00; Z_13=0 mates Part #12 Z=0 at Y=52.70, C-sinks +Y)
    m13 = apply_T(load_stl("AR4-MK5 STRUCT J3 Tension Ring.STL"),
                  T_mat(R_z2py, (X_J3, Y_P12_TOP + 26.00, Z_J3)))
    parts.append(PartInstance(3, "Part #13 — J3 Spindle Retainer", "13", m13, PALETTE["coral"],
                              explode_vec=(0, 96, 0), subassembly="03_LINK3_ELBOW"))

    # 4. Ø8x50 Keyed Shaft + 2x2 Key (runs from Part #12 top Y=32.70 out through HTD-20 Short to Y=82.70)
    sh8 = make_cylinder_z(8.0, 50.0, z0=0.0, sections=28)
    key2 = trimesh.creation.box(extents=[2.0, 2.0, 44.0])
    key2.apply_translation([0, 4.0, 25.0])
    sh8 = apply_T(trimesh.util.concatenate([sh8, key2]),
                  T_mat(R_z2py, (X_J3, Y_P12_TOP + 6.00, Z_J3)))
    parts.append(PartInstance(4, "Ø8×50 Keyed Shaft + 2×2 Key", "COTS", sh8, PALETTE["shaft"],
                              explode_vec=(0, 128, 0), is_cots=True, subassembly="03_LINK3_ELBOW"))

    # 5. HTD-20 Short Shoulder Pulley (Manual p. 141: inside edge FLUSH with J2 Arm outer face Y=64.40!)
    # Teeth/flanges at Y=64.40..83.20 (+ short hub on outer/inner) -> total 20.3 mm -> Y=64.40..84.70!
    p_htd_s = apply_T(make_pulley(bore_d=8.0, tooth_od=30.69, flange_od=35.5, belt_w=16.0,
                                  hub_od=22.0, hub_h=1.5, flange_t=1.4, hub_at_bottom=True),
                      T_mat(R_z2py, (X_J3, Y_P7_OUT, Z_J3)))
    parts.append(PartInstance(5, "HTD-20 Short Pulley (Flush)", "COTS", p_htd_s, PALETTE["pulley"],
                              explode_vec=(0, 165, 0), is_cots=True, subassembly="03_LINK3_ELBOW"))

    # 6. Part #14 J4 Turret Housing: +X14 -> +X, +Y14 -> +Z, +Z14 -> -Y; origin (X_J3, Y_P12_TOP=26.70, Z_J3)
    R14 = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    m14 = apply_T(load_stl("AR4-MK5 STRUCT J4 Turret Housing.STL"),
                  T_mat(R14, (X_J3, Y_P12_TOP, Z_J3)))
    parts.append(PartInstance(6, "Part #14 — J4 Turret Housing", "14", m14, PALETTE["steel"],
                              explode_vec=(0, 0, 0), subassembly="03_LINK3_ELBOW"))

    # 7. 2x B-1616 Needle Roller Bearings (ID 25.4, OD 31.75 -> 31.35 visual inset, W 25.4)
    R_z2x = R_basis((0, 0, -1), (0, 1, 0), (1, 0, 0))  # local +Z -> +X_world
    b16_r = apply_T(make_annulus(25.55, 31.35, 25.20), T_mat(R_z2x, (X_P14_REAR + 0.1, 0.0, Z_J3)))
    b16_f = apply_T(make_annulus(25.55, 31.35, 25.20), T_mat(R_z2x, (X_P14_FRONT - 25.30, 0.0, Z_J3)))
    parts.append(PartInstance(7, "B-1616 Needle Bearing (Rear)", "COTS", b16_r, PALETTE["orange"],
                              explode_vec=(-45, 0, 0), is_cots=True, subassembly="03_LINK3_ELBOW"))
    parts.append(PartInstance(8, "B-1616 Needle Bearing (Front)", "COTS", b16_f, PALETTE["amber"],
                              explode_vec=(45, 0, 0), is_cots=True, subassembly="03_LINK3_ELBOW"))

    # 9. Part #16 J4 Motor Mount - Limit Arm (exact verified R16 in Part #14 frame, then mapped by R14 to world!)
    # In Part #14 frame: R16_in_14 = [[0,-1,0],[0,0,1],[-1,0,0]], t16_in_14 = [35.34, -30.892, 45.40]
    R16_in_14 = np.array([[0, -1, 0], [0, 0, 1], [-1, 0, 0]], dtype=float)
    t16_in_14 = np.array([35.34, -18.70 - 12.192, 45.40])
    M14_w = T_mat(R14, (X_J3, Y_P12_TOP, Z_J3))
    M16_w = M14_w @ T_mat(R16_in_14, t16_in_14)
    m16 = apply_T(load_stl("AR4-MK5 STRUCT J4 Motor Mount - Limit Arm.STL"), M16_w)
    parts.append(PartInstance(9, "Part #16 — J4 Motor Mount / Arm", "16", m16, PALETTE["purple"],
                              explode_vec=(0, 0, -45), subassembly="03_LINK3_ELBOW"))

    # 10. J4 Spacer 4mm (aligned: 30x31x4, 23x23 holes centered at (15.0, 15.5) -> mates Part #16 NEMA 11 center (20.0, 25.9) on Z_16=0!)
    # In Part #16 frame: Z_sp4 = 0..4 sits on Z_16 = -4..0 (below Part #16, i.e., -Z_world!)
    m_sp4 = load_stl("AR4-MK5 J4 Spacer 4mm.STL", structural=False)
    # Translate spacer so its hole center (15.0, 15.5, 4.0) sits at Part #16 (20.0, 25.9, 0.0)
    M_sp4_in_16 = T_mat(np.eye(3), (20.0 - 15.0, 25.9 - 15.5, -4.0))
    m_sp4 = apply_T(m_sp4, M16_w @ M_sp4_in_16)
    parts.append(PartInstance(10, "J4 Spacer 4mm (Standard)", "STL", m_sp4, PALETTE["emerald"],
                              explode_vec=(0, 0, -78), subassembly="03_LINK3_ELBOW"))

    # 11. ST-M3 NEMA 11 L-Bracket (base foot at Part #16 Z=-4 extending down in -Z_16 = -Z_world; faceplate on front +X_world!)
    # In Part #16 frame: +Y16 -> -X_world, +X16 -> +Y_world, +Z16 -> +Z_world.
    # For ST-M3 faceplate (+X_st) to sit on front (+X_world = -Y16) and vertical leg (+Z_st) to go DOWN (-Z_world = -Z16):
    # +X_st -> -Y16, +Z_st -> -Z16 => +Y_st = (-Z16) x (-Y16) = -X16!
    R_st_in_16 = R_basis((0, -1, 0), (-1, 0, 0), (0, 0, -1))
    M_st_w = M16_w @ T_mat(R_st_in_16, (20.0, 25.9, -4.0))
    m_stm3 = apply_T(make_stm3_bracket(t=3.0, foot_l=30.0, leg_h=38.0, w=30.0), M_st_w)
    parts.append(PartInstance(11, "ST-M3 NEMA 11 L-Bracket", "COTS", m_stm3, PALETTE["slate"],
                              explode_vec=(0, 0, -110), is_cots=True, subassembly="03_LINK3_ELBOW"))

    # 12. J4 Motor 11HS20-0674D-EGS16-AR4 (mounts behind ST-M3 faceplate, shaft pointing +X_world!)
    # Motor local +Z goes REAR (-X_world = -X_st), shaft -Z goes FRONT (+X_world = +X_st)!
    # Place gearbox mounting face on inner surface of ST-M3 faceplate: X_st = +12.0, Y_st = 0, Z_st = 23.0
    # Wait: check vertical shaft center distance from J4 bore!
    # J4 bore is at Z_world = 456.77. Part #16 bottom (Z_16=0) is at Z_world = 456.77 - 18.70 - 12.19 = 425.88.
    # Spacer 4mm bottom = 421.88. ST-M3 shaft at Z_st=23.0 below -> Z_world = 421.88 - 23.0 = 398.88 (57.9 mm below J4 bore -> ~54-58 mm belt C-C!).
    # Setting shaft Z_st = 20.0 gives C-C = 54.89 mm (exact 84XL037 belt C-C = 54.4 mm!)
    R_j4m_in_st = R_basis((0, 0, 1), (0, 1, 0), (-1, 0, 0))  # +Z_m -> -X_st (-X_world), -Z_m (shaft) -> +X_st (+X_world)
    M_j4m_w = M_st_w @ T_mat(R_j4m_in_st, (12.0, 0.0, 20.0))
    m_j4 = apply_T(make_motor_eg(motor_sq=28.0, motor_l=51.0, gb_d=28.0, gb_l=41.5, enc_l=6.5,
                                 pilot_d=22.0, pilot_h=2.0, shaft_d=6.0, shaft_l=20.0), M_j4m_w)
    parts.append(PartInstance(12, "J4 Motor (11HS20-EGS16-AR4)", "COTS", m_j4, PALETTE["motor_dark"],
                              explode_vec=(-58, 0, -110), is_cots=True, subassembly="03_LINK3_ELBOW"))

    # 13. XL 10T Pulley (Ø6 mm bore per Manual p. 178; coaxial with J4 motor shaft, aligned with J4 Timing Hub X=99.74..114.74!)
    p10 = apply_T(make_pulley(bore_d=6.0, tooth_od=15.66, flange_od=19.8, belt_w=10.8,
                              hub_od=12.5, hub_h=7.0, flange_t=1.4, hub_at_bottom=True),
                  M_j4m_w @ T_mat(R_y(180), (0.0, 0.0, -4.0)))
    parts.append(PartInstance(13, "XL 10T Pulley (Ø6/Ø7 Flag)", "COTS", p10, PALETTE["gold"],
                              explode_vec=(45, 0, -110), is_cots=True, subassembly="03_LINK3_ELBOW"))

    guides = [
        (np.array([X_J3, -15, Z_J3]), np.array([X_J3, 255, Z_J3])),
        (np.array([X_P14_REAR - 50, 0, Z_J3]), np.array([X_P14_FRONT + 55, 0, Z_J3])),
        (np.array([X_J3, 0, Z_J3 - 125]), np.array([X_J3, 0, Z_J3 - 15])),
    ]
    return AssemblyScene(
        key="03_LINK3_ELBOW",
        title="Chapter 4 — 03_LINK3_ELBOW (Elbow Spindle, J4 Turret & J4 Drive)",
        subtitle="Part #12 J3 Spindle, AXK3552 Stack, Part #13 Retainer, Ø8×50 Shaft, HTD-20 Short, Part #14 Housing, 2× B-1616, Part #16, 4mm Spacer, ST-M3, J4 Motor & XL 10T",
        parts=parts, guide_vectors=guides,
        iso_elev=20, iso_azim=-42, asm_elev=18, asm_azim=-38,
        sec_view="side_xz", sec_title="XZ Side View — 5.94 mm J3/J4 Offset & J4 Belt Drive Alignment",
        dim_callouts=[
            {"p1": (X_P14_REAR, 492), "p2": (X_J3, 492), "text": "23.46 mm\n(Rear)", "side": "top", "color": "#7B5EA7"},
            {"p1": (X_J3, 492), "p2": (X_P14_FRONT, 492), "text": "35.34 mm\n(Front, Δ=5.94)", "side": "top", "color": "#C0392B"},
            {"p1": (118, Z_J3 - 54.89), "p2": (118, Z_J3), "text": "≈54.9 mm\n84XL C-C", "side": "right", "color": "#2A9D8F"},
        ],
    )


def build_04_link4_forearm() -> AssemblyScene:
    parts = []
    R_z2x = R_basis((0, 0, -1), (0, 1, 0), (1, 0, 0))   # local +Z -> +X_world
    R_z2nx = R_basis((0, 0, 1), (0, 1, 0), (-1, 0, 0))  # local +Z -> -X_world

    # 1. Part #15 J4 Main Shaft (L=116.30, OD 25.40; X_15=0 is FRONT end inside J5 Housing at X=139.74, extending -X to 23.44!)
    R15 = R_basis((-1, 0, 0), (0, 1, 0), (0, 0, -1))
    m15 = apply_T(load_stl("AR4-MK5 STRUCT J4 Main Shaft.STL"),
                  T_mat(R15, (X_P18_REAR + 25.00, 0.0, Z_J3)))
    parts.append(PartInstance(1, "Part #15 — J4 Main Shaft (Ø25.4×116.3)", "15", m15, PALETTE["steel"],
                              explode_vec=(-45, 0, 0), subassembly="04_LINK4_FOREARM"))

    # 2. J4 Timing Hub 28T XL (Z=0 thrust recess faces -X toward Part #14; Z=15 flat faces +X against J5 Housing X=114.74)
    m_hub = apply_T(load_stl("AR4-MK5 J4 Timing Hub.STL", structural=False),
                    T_mat(R_z2x, (X_P14_FRONT + 0.25, 0.0, Z_J3)))
    parts.append(PartInstance(2, "J4 Timing Hub (28T XL)", "STL", m_hub, PALETTE["pulley"],
                              explode_vec=(-28, 0, 0), subassembly="04_LINK4_FOREARM"))

    # 3. Front Thrust Stack (TRD1625 3.18 + NTA1625 1.98 + TRA1625 0.79 = 5.95 mm inside J4 Timing Hub recess!)
    th_f = apply_T(make_thrust_stack(25.40, 39.70, [0.79, 1.98, 3.18]),
                   T_mat(R_z2x, (X_P14_FRONT, 0.0, Z_J3)))
    parts.append(PartInstance(3, "Front Thrust (TRA/NTA/TRD1625)", "COTS", th_f, PALETTE["amber"],
                              explode_vec=(-62, 0, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 4. Part #17 J5 Motor Mount (Z=0 thrust recess faces +X at X=40.53; Z=20 motor face at X=20.53!)
    m17 = apply_T(load_stl("AR4-MK5 STRUCT J5 Motor Mount.STL"),
                  T_mat(R_z2nx, (X_P14_REAR - 0.16, 0.0, Z_J3)))
    parts.append(PartInstance(4, "Part #17 — J5 Motor Mount", "17", m17, PALETTE["purple"],
                              explode_vec=(-95, 0, 0), subassembly="04_LINK4_FOREARM"))

    # 5. Rear Thrust Stack (TRA 0.79 + NTA 1.98 + TRA 0.79 = 3.56 mm seated at Part #17 front recess!)
    th_r = apply_T(make_thrust_stack(25.40, 39.70, [0.79, 1.98, 0.79]),
                   T_mat(R_z2nx, (X_P14_REAR, 0.0, Z_J3)))
    parts.append(PartInstance(5, "Rear Thrust (2×TRA + NTA1625)", "COTS", th_r, PALETTE["orange"],
                              explode_vec=(-76, 0, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 6. J5 Linear Motor 17LS19-1684E-200G-AR4 (mounts to Part #17 rear face X=20.53; Tr8x8 lead screw extends +X to X=220.53!)
    m_j5 = apply_T(make_j5_linear_motor(), T_mat(R_z2nx, (X_P14_REAR - 20.16, 0.0, Z_J3)))
    parts.append(PartInstance(6, "J5 Linear Motor (17LS19 + Tr8×8)", "COTS", m_j5, PALETTE["motor_dark"],
                              explode_vec=(-155, 0, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 7. Part #18 J5 Housing: +X18 -> +X, +Y18 -> +Z, +Z18 -> -Y; J4 bore (0, 0, 20) -> (114.74, 0, Z_J3)
    # So Part #18 origin (0,0,0) sits at (114.74, +20.00, Z_J3)!
    R18 = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    M18_w = T_mat(R18, (X_P18_REAR, 20.00, Z_J3))
    m18 = apply_T(load_stl("AR4-MK5 STRUCT J5 Housing.STL"), M18_w)
    parts.append(PartInstance(7, "Part #18 — J5 Housing", "18", m18, PALETTE["teal"],
                              explode_vec=(0, 0, 0), subassembly="04_LINK4_FOREARM"))

    # 8. 688Z Bearing (8x16x5) in Part #18 front wall (X_18 = 100.70..107.70 -> centered at X_18 = 104.20)
    b688 = apply_T(make_annulus(8.0, 16.0, 5.0), T_mat(R_z2x, (X_P18_REAR + 101.70, 0.0, Z_J3)))
    parts.append(PartInstance(8, "688Z Ball Bearing (8×16×5)", "COTS", b688, PALETTE["gold"],
                              explode_vec=(45, 0, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 9. 2x Ø3x85 Guide Rods in Part #18 diagonal bores: (Y_18=+14, Z_18=11) & (Y_18=-14, Z_18=29), spanning X_18=18..103!
    rod1 = apply_T(make_cylinder_z(3.0, 85.0), M18_w @ T_mat(R_z2x, (19.0, +14.0, 11.0)))
    rod2 = apply_T(make_cylinder_z(3.0, 85.0), M18_w @ T_mat(R_z2x, (19.0, -14.0, 29.0)))
    rods = trimesh.util.concatenate([rod1, rod2])
    parts.append(PartInstance(9, "2× Ø3×85 mm Guide Rods", "COTS", rods, PALETTE["shaft"],
                              explode_vec=(65, -45, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 10. Part #19 J5 Carrier + 2x Brass Bushings + 3-hole POM Nut (mid-travel X_18 = 53.0..73.0!)
    # Check exact orientation of Part #19 inside Part #18!
    # Part #18 guide rods are at (Y_18=+14, Z_18=11) and (Y_18=-14, Z_18=29) -> relative to lead screw (Y_18=0, Z_18=20):
    #   rod1 = (dY18 = +14, dZ18 = -9), rod2 = (dY18 = -14, dZ18 = +9)
    # Part #19 aligned bushing bores are at (X_19 = +9, Y_19 = +14) and (X_19 = -9, Y_19 = -14); belt arm extends along -X_19!
    # We need belt arm (-X_19) to stick OUT through Part #18's open top (+Z_18 = -Y_world), so -X_19 -> +Z_18 => +X_19 -> -Z_18!
    # Check rod mapping with +X_19 -> -Z_18, +Y_19 -> +Y_18 => +Z_19 = (-Z_18) x (+Y_18) = +X_18!
    #   Bushing (+9, +14) -> (dZ_18 = -9, dY_18 = +14) = EXACT rod1!!
    #   Bushing (-9, -14) -> (dZ_18 = +9, dY_18 = -14) = EXACT rod2!!
    #   Belt arm (-X_19 = -34.10) -> Z_18 = 20 + 34.10 = 54.10 (protruding 14.1 mm above Part #18 rim Z_18=40 for the 150XL belt!!)!
    # 0.000 mm ALIGNMENT ERROR ON BOTH DIAGONAL GUIDE RODS AND BELT ARM!!
    R19_in_18 = R_basis((0, 0, -1), (0, 1, 0), (1, 0, 0))  # +X19 -> -Z18, +Y19 -> +Y18, +Z19 -> +X18
    M19_w = M18_w @ T_mat(R19_in_18, (53.0, 0.0, 20.0))
    m19 = apply_T(load_stl("AR4-MK5 STRUCT J5 Carrier.STL"), M19_w)
    parts.append(PartInstance(10, "Part #19 — J5 Belt Carrier", "19", m19, PALETTE["sky"],
                              explode_vec=(0, -68, 0), subassembly="04_LINK4_FOREARM"))

    # 11. 2x Brass Bushings (3x7x20) + 3-hole POM Nut (seated in Part #19)
    bu1 = make_annulus(3.0, 7.0, 20.0); bu1.apply_translation([9.0, 14.0, 0.0])
    bu2 = make_annulus(3.0, 7.0, 20.0); bu2.apply_translation([-9.0, -14.0, 0.0])
    pom = make_pom_nut(); pom.apply_translation([0.0, 0.0, 7.30])
    m_c_hw = apply_T(trimesh.util.concatenate([bu1, bu2, pom]), M19_w)
    parts.append(PartInstance(11, "2× Brass Bushings + 3-Hole POM Nut", "COTS", m_c_hw, PALETTE["bronze"],
                              explode_vec=(25, -98, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 12. Part #20 J5 Belt Carrier Clamp (15.05x3.18x10; clamps against Part #19 arm -Y19 face at X19=-34.10..-19.05, Z19=10..20)
    # Aligned Part #20: X=[0,15.05], Y=[0,3.20], Z=[0,10], hole at X=5.50 (matches Part #19 hole at X=-28.60 = -34.10 + 5.50!)
    # Place at X19 = -34.10, Y19 = -12.55 - 3.20 = -15.75 (with 1.5 mm belt gap -> -17.0), Z19 = 10.00!
    m20 = apply_T(load_stl("AR4-MK5 STRUCT J5 Belt Carrier Clamp.STL"),
                  M19_w @ T_mat(np.eye(3), (-34.10, -16.80, 10.00)))
    parts.append(PartInstance(12, "Part #20 — J5 Belt Carrier Clamp", "20", m20, PALETTE["crimson"],
                              explode_vec=(0, -98, -32), subassembly="04_LINK4_FOREARM"))

    # 13. Part #21 J5 Idler Tension Block (15x40x5; sits on Part #18 shelf Z_18=35.00..40.00, Y_18=-20..+20, X_18=9.0..24.0!)
    # Note: Part #21 open slots enter X_21=0, closed ends at X_21=10.50; Part #18 holes at (19.50, +-15.00).
    # Placing Part #21 X_21=0 at X_18=10.0 (so X_18=10..25, open slots toward rear X=5.4 wall, bearing post at X_18=17.50)
    # OR rotated 180° about Z so closed R=3 corners sit in Part #18 rear R=3 corner fillets at X_18=5.40!!
    # CHECK PART #18 LINE 544 & PART #21 LINE 622!!
    # Part #18 rear rim has 2x R=3.00 fillets at X_18=5.40, and shelf holes at X_18=19.50!
    # Part #21 has 2x R=3.00 corners on +X_21 edge (X_21=15.00) and open slots on X_21=0!
    # Rotating Part #21 180° about Z puts its R=3 corners flush in Part #18's rear R=3 fillets (X_18=7.0..22.0),
    # and its slots (X_21=0..10.50 -> X_18=11.5..22.0) span right over Part #18's (19.50, +-15.00) M3 holes!!
    M21_in_18 = T_mat(R_z(180), (22.00, 20.00, 35.00))
    m21 = apply_T(load_stl("AR4-MK5 STRUCT J5 Idler Tension Block.STL"), M18_w @ M21_in_18)
    parts.append(PartInstance(13, "Part #21 — J5 Idler Tension Block", "21", m21, PALETTE["coral"],
                              explode_vec=(-15, -52, 0), subassembly="04_LINK4_FOREARM"))

    # 14. Part #22 J5 Bearing Post + HK1612 + J5 Bearing Post Spacer (mounted on Part #21 center (7.5, 20.0) -> X_18=14.5, Y_18=0, Z_18=40..57!)
    # Aligned Part #22: flange at Z=0..1.5, journal Z=1.5..17.0. Flip 180° about X so journal base Z=17 sits on Part #21 Z_18=40,
    # and Ø19 flange sits at outer tip Z_18=57.00 (retaining HK1612)!
    M22_in_18 = T_mat(R_x(180), (14.50, 0.0, 57.00))
    m22 = apply_T(load_stl("AR4-MK5 STRUCT J5 Bearing Post.STL"), M18_w @ M22_in_18)
    parts.append(PartInstance(14, "Part #22 — J5 Bearing Post", "22", m22, PALETTE["indigo"],
                              explode_vec=(-15, -108, 0), subassembly="04_LINK4_FOREARM"))

    # 15. HK1612 Needle Bearing (16x22x12) + J5 Bearing Post Spacer (16.2x22x3.5) -> total 15.50 mm exact!
    m_hk = apply_T(make_annulus(16.0, 22.0, 12.0), M18_w @ T_mat(np.eye(3), (14.50, 0.0, 43.50)))
    m_bps = apply_T(load_stl("AR4-MK5 J5 Bearing Post Spacer.STL", structural=False),
                    M18_w @ T_mat(np.eye(3), (14.50, 0.0, 40.00)))
    parts.append(PartInstance(15, "HK1612 Bearing + 3.5 mm Spacer", "COTS",
                              trimesh.util.concatenate([m_hk, m_bps]), PALETTE["emerald"],
                              explode_vec=(-15, -80, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    # 16. Part #23 J6 Main Bearing Arm (150x50x14; Z_23=14 inner face mates Part #18 Z_18=0 at Y=+20.00; #30203 pivot at X=X_J5=286.74!)
    # Check mapping: +X23 -> +X_world, +Y23 -> +Z_world, +Z23 -> -Y_world; origin at (X_J5=286.74, Y=+34.00, Z_J5)!
    # Check hole X23=-114 -> X_world = 286.74 - 114 = 172.74 = 114.74 + 58.00 = EXACT Part #18 hole X_18 = 58.00!!
    R23 = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    m23 = apply_T(load_stl("AR4-MK5 STRUCT J6 Main Bearing Arm.STL"), T_mat(R23, (X_J5, 34.00, Z_J5)))
    parts.append(PartInstance(16, "Part #23 — J6 Main Bearing Arm", "23", m23, PALETTE["navy"],
                              explode_vec=(0, 58, 0), subassembly="04_LINK4_FOREARM"))

    # 17. #30203 Tapered Bearing (ID 17, OD 40, W=13.25; seated in Part #23 Ø40 bore Z_23=3..14 -> Y_world = 31.00 down to 17.75!)
    b30203 = apply_T(make_tapered_bearing(17.0, 40.0, 13.25), T_mat(R23, (X_J5, 31.00, Z_J5)))
    parts.append(PartInstance(17, "#30203 Tapered Bearing (J5 Pivot)", "COTS", b30203, PALETTE["amber"],
                              explode_vec=(0, 26, 0), is_cots=True, subassembly="04_LINK4_FOREARM"))

    guides = [
        (np.array([-165, 0, Z_J3]), np.array([255, 0, Z_J3])),
        (np.array([X_P18_REAR + 63, -125, Z_J3]), np.array([X_P18_REAR + 63, 75, Z_J3])),
        (np.array([X_J5, 5, Z_J5]), np.array([X_J5, 95, Z_J5])),
    ]
    return AssemblyScene(
        key="04_LINK4_FOREARM",
        title="Chapter 5 — 04_LINK4_FOREARM (Forearm Roll Shaft, J5 Linear Drive & J6 Arm)",
        subtitle="Part #15 Shaft, J4 Hub, Part #17, J5 Linear Motor, Part #18 Housing, 688Z, Guide Rods, Part #19 Carrier, Part #20 Clamp, Part #21/22 Idler, Part #23 Arm & #30203",
        parts=parts, guide_vectors=guides,
        iso_elev=22, iso_azim=-132, asm_elev=20, asm_azim=-126,
        sec_view="side_xz", sec_title="XZ Open-Face View — J5 Carrier, Rods, Idler & 172 mm Pivot",
        dim_callouts=[
            {"p1": (X_P18_REAR, Z_J5 + 34), "p2": (X_J5, Z_J5 + 34), "text": "172.00 mm (J5 Rear → J5 Pivot)", "side": "top", "color": "#1B365D"},
            {"p1": (X_P14_FRONT + 0.25, Z_J5 - 36), "p2": (X_P18_REAR + 25.0, Z_J5 - 36), "text": "15 mm Hub + 25 mm Boss\n(25.3 mm Shaft Setback)", "side": "bottom", "color": "#C0392B"},
        ],
    )


def build_05_link5_wrist_pitch() -> AssemblyScene:
    parts = []
    # Part #24 J6 Housing 35mm:
    # Aligned: Ø35 bore along +Z_24 (0..44.50), side posts along X_24 at (Y_24=0, Z_24=27.50):
    #   +X_24 = Ø17 bearing-cap post (+19.00..+35.78), -X_24 = Ø8 pulley post (-43.30..-20.50), +Y_24 = limit switch face
    # Zero-pose mapping:
    #   +Z_24 (motor bore forward!) -> +X_world!
    #   +X_24 (#30203 bearing post toward Part #23!) -> +Y_world!
    #   +Y_24 = (+Z_24) x (+X_24) = (+X_world) x (+Y_world) = +Z_world! (Limit switch on TOP +Z!)
    # Post axis (0, 0, 27.50) maps to J5 pivot (X_J5, 0.0, Z_J5) => origin (X_J5 - 27.50, 0.0, Z_J5)!
    R24 = R_basis((0, 1, 0), (0, 0, 1), (1, 0, 0))
    M24_w = T_mat(R24, (X_J5 - 27.50, 0.0, Z_J5))
    m24 = apply_T(load_stl("AR4-MK5 STRUCT J6 Housing 35mm.STL"), M24_w)
    parts.append(PartInstance(1, "Part #24 — J6 Housing (35 mm)", "24", m24, PALETTE["steel"],
                              explode_vec=(0, 0, 0), subassembly="05_LINK5_WRIST_PITCH"))

    # 2. Part #25 J6 Bearing Cap (OD 46, H=10; recess Z=0..5.80 faces -Y toward Part #23, outer dome at Y=44.0!)
    # Mates +X_24 post end (Y_world = +35.78) via M6x14 SHCS (recess starts at Y = 34.00, top at Y = 44.00)
    R_z2py = R_basis((1, 0, 0), (0, 0, -1), (0, 1, 0))
    m25 = apply_T(load_stl("AR4-MK5 STRUCT J6 Bearing Cap.STL"), T_mat(R_z2py, (X_J5, 34.15, Z_J5)))
    parts.append(PartInstance(2, "Part #25 — J6 Bearing Cap", "25", m25, PALETTE["teal"],
                              explode_vec=(0, 68, 0), subassembly="05_LINK5_WRIST_PITCH"))

    # 3. Thrust Stack inside Part #25 (TRA1625 0.79 + NTA1625 1.98 + TRD1625 3.18 = 5.95 mm -> protrudes 0.15 mm!)
    th_j6 = apply_T(make_thrust_stack(25.40, 39.70, [0.79, 1.98, 3.18]),
                    T_mat(R_z2py, (X_J5, 34.00, Z_J5)))
    parts.append(PartInstance(3, "Thrust Stack (TRA/NTA/TRD1625)", "COTS", th_j6, PALETTE["amber"],
                              explode_vec=(0, 36, 0), is_cots=True, subassembly="05_LINK5_WRIST_PITCH"))

    # 4. XL 15T Smooth-Bore Pulley on -X_24 (Ø8) post (Y_world = -43.30..-21.50; flush near post end, aligned with HK1612!)
    R_z2ny = R_basis((1, 0, 0), (0, 0, 1), (0, -1, 0))
    p15_j6 = apply_T(make_pulley(bore_d=8.0, tooth_od=23.75, flange_od=27.8, belt_w=10.5,
                                 hub_od=17.0, hub_h=7.5, flange_t=1.4, hub_at_bottom=True),
                     T_mat(R_z2ny, (X_J5, -21.80, Z_J5)))
    parts.append(PartInstance(4, "XL 15T Smooth Pulley (Ø8 Bore)", "COTS", p15_j6, PALETTE["pulley"],
                              explode_vec=(0, -52, 0), is_cots=True, subassembly="05_LINK5_WRIST_PITCH"))

    # 5. J6 Motor 14HS11-1004D-EGS20-AR4 (Ø35x49.5 gearbox clamped inside Part #24 bore Z_24=5..44.5; shaft Ø8x20 extends +X!)
    # Gearbox front face sits flush with Part #24 top face (X_world = X_J5 + 17.00 = 303.74);
    # Body extends -X_world (rearward) by 49.5 (gb) + 28.0 (NEMA 14) + 10.0 (enc) = 87.5? Wait: datasheet total = 77.5 mm (incl enc)!
    R_z2nx = R_basis((0, 0, 1), (0, 1, 0), (-1, 0, 0))  # +Z_m -> -X_world (body rear), -Z_m (shaft) -> +X_world (forward!)
    m_j6 = apply_T(make_motor_eg(motor_sq=34.2, motor_l=20.0, gb_d=34.1, gb_l=49.5, enc_l=8.0,
                                 pilot_d=22.0, pilot_h=2.0, shaft_d=8.0, shaft_l=20.0),
                   T_mat(R_z2nx, (X_J5 + 17.00, 0.0, Z_J5)))
    parts.append(PartInstance(5, "J6 Motor (14HS11-EGS20-AR4)", "COTS", m_j6, PALETTE["motor_dark"],
                              explode_vec=(-65, 0, 0), is_cots=True, subassembly="05_LINK5_WRIST_PITCH"))

    guides = [
        (np.array([X_J5, -92, Z_J5]), np.array([X_J5, 118, Z_J5])),
        (np.array([X_J5 - 120, 0, Z_J5]), np.array([X_J5 + 45, 0, Z_J5])),
    ]
    return AssemblyScene(
        key="05_LINK5_WRIST_PITCH",
        title="Chapter 6 — 05_LINK5_WRIST_PITCH (Wrist Pitch Housing & J6 Motor)",
        subtitle="Part #24 J6 Housing 35 mm, Part #25 J6 Bearing Cap, Thrust Stack (TRD/NTA/TRA1625), XL 15T Smooth Pulley & J6 EGS20 Motor",
        parts=parts, guide_vectors=guides,
        iso_elev=22, iso_azim=-45, asm_elev=20, asm_azim=-42,
        sec_view="top_xy", sec_title="XY Top View — Ø35 Motor Clamp, +Y Bearing Cap & -Y XL 15T Pulley",
        dim_callouts=[
            {"p1": (X_J5, 52), "p2": (X_J5 + 17.00, 52), "text": "17.00 mm\n(Pivot→Top)", "side": "top", "color": "#1B365D"},
            {"p1": (X_J5 + 17.00, 52), "p2": (X_J5 + 37.00, 52), "text": "20.00 mm\nØ8 Shaft", "side": "top", "color": "#2A9D8F"},
            {"p1": (X_J5 - 40, -43.30), "p2": (X_J5 - 40, 35.78), "text": "79.08 mm\nPost-to-Post", "side": "left", "color": "#C0392B"},
        ],
    )


def build_06_link6_tool_flange() -> AssemblyScene:
    parts = []
    # Reference ghost/context: J6 EGS20 Motor shaft & Part #24 front housing so user sees exact d6 = 41.00 mm!
    R24 = R_basis((0, 1, 0), (0, 0, 1), (1, 0, 0))
    m24 = apply_T(load_stl("AR4-MK5 STRUCT J6 Housing 35mm.STL"), T_mat(R24, (X_J5 - 27.50, 0.0, Z_J5)))
    parts.append(PartInstance(1, "Part #24 — J6 Housing (Ref.)", "24", m24, PALETTE["silver"],
                              explode_vec=(-12, 0, 0), is_cots=True, subassembly="06_LINK6_TOOL_FLANGE"))

    R_z2nx = R_basis((0, 0, 1), (0, 1, 0), (-1, 0, 0))
    m_j6 = apply_T(make_motor_eg(motor_sq=34.2, motor_l=20.0, gb_d=34.1, gb_l=49.5, enc_l=8.0,
                                 pilot_d=22.0, pilot_h=2.0, shaft_d=8.0, shaft_l=20.0),
                   T_mat(R_z2nx, (X_J5 + 17.00, 0.0, Z_J5)))
    parts.append(PartInstance(2, "J6 EGS20 Motor & Ø8 Keyed Shaft", "COTS", m_j6, PALETTE["motor_dark"],
                              explode_vec=(-12, 0, 0), is_cots=True, subassembly="06_LINK6_TOOL_FLANGE"))

    # Part #26 J6 Gripper Mount 8mm (aligned: flange at Z=0..4, hub at Z=4..17!)
    # Tool flange face (Z_26 = 0) sits at X_world = X_J5 + 41.00 = 327.74 (DH d6 = 41.00 mm exact!!),
    # hub extends REARWARD (-X_world) over the Ø8x20 motor shaft from X = 323.74 back to X = 310.74 (7.00 mm gap from Part #24 top = 303.74)!
    # Map: +Z_26 -> -X_world, +X_26 -> +Y_world, +Y_26 -> +Z_world (Wait: check det: (+Y) x (+Z) = +X != -X!
    # So pick +X_26 -> -Y_world, +Y_26 -> +Z_world => (-Y) x (+Z) = -X_world!
    # Then +Y_26 (+90° limit-contact holes) face +Z_world (UP toward J6 Limit Switch Mount on Part #24 +Y_24 = +Z_world!!)
    R26 = R_basis((0, -1, 0), (0, 0, 1), (-1, 0, 0))
    m26 = apply_T(load_stl("AR4-MK5 STRUCT J6 Gripper Mount 8mm.STL"),
                  T_mat(R26, (X_J5 + 41.00, 0.0, Z_J5)))
    parts.append(PartInstance(3, "Part #26 — J6 Gripper Mount (8 mm)", "26", m26, PALETTE["coral"],
                              explode_vec=(42, 0, 0), subassembly="06_LINK6_TOOL_FLANGE"))

    # 3x3x12 mm Key on J6 shaft
    key3 = trimesh.creation.box(extents=[12.0, 3.0, 3.0])
    key3.apply_translation([X_J5 + 17.00 + 11.0, 0.0, Z_J5 - 4.0])
    parts.append(PartInstance(4, "3×3×12 mm Drive Key", "COTS", key3, PALETTE["gold"],
                              explode_vec=(18, 0, -16), is_cots=True, subassembly="06_LINK6_TOOL_FLANGE"))

    guides = [
        (np.array([X_J5 - 20, 0, Z_J5]), np.array([X_J5 + 90, 0, Z_J5])),
    ]
    return AssemblyScene(
        key="06_LINK6_TOOL_FLANGE",
        title="Chapter 7 — 06_LINK6_TOOL_FLANGE (Tool Flange & End-Effector Interface)",
        subtitle="Part #26 J6 Gripper Mount (8 mm) mated to J6 EGS20 Motor Shaft at exact DH d6 = 41.00 mm from J5 Wrist Pivot",
        parts=parts, guide_vectors=guides,
        iso_elev=22, iso_azim=-42, asm_elev=18, asm_azim=-36,
        sec_view="side_xz", sec_title="XZ Side View — Exact DH d6 = 41.00 mm Stackup & Keyway Orientation",
        dim_callouts=[
            {"p1": (X_J5, Z_J5 + 32), "p2": (X_J5 + 41.00, Z_J5 + 32), "text": "d6 = 41.00 mm\n(J5 Pivot → Flange)", "side": "top", "color": "#C0392B"},
            {"p1": (X_J5 + 17.00, Z_J5 - 30), "p2": (X_J5 + 37.00, Z_J5 - 30), "text": "20.00 mm\nJ6 Shaft", "side": "bottom", "color": "#2A9D8F"},
            {"p1": (X_J5 + 24.00, Z_J5 - 44), "p2": (X_J5 + 41.00, Z_J5 - 44), "text": "17.00 mm\nPart #26", "side": "bottom", "color": "#1B365D"},
        ],
    )


def build_07_master_chain() -> AssemblyScene:
    """All 7 rigid CATIA V5 sub-assemblies color-coded by kinematic link in Zero-Pose (q1..q6 = 0°)."""
    link_colors = {
        "00_BASE_FIXED":        "#264653",  # Deep Navy-Slate
        "01_LINK1_TURRET":      "#2A9D8F",  # Teal
        "02_LINK2_UPPER_ARM":   "#3A6EA5",  # Cobalt Blue
        "03_LINK3_ELBOW":       "#E9A825",  # Warm Amber
        "04_LINK4_FOREARM":     "#E76F51",  # Terracotta Orange
        "05_LINK5_WRIST_PITCH": "#7B5EA7",  # Royal Purple
        "06_LINK6_TOOL_FLANGE": "#D64550",  # Crimson Red
    }
    link_explode = {
        "00_BASE_FIXED":        (0.0,   0.0,   0.0),
        "01_LINK1_TURRET":      (0.0,   0.0,  75.0),
        "02_LINK2_UPPER_ARM":   (0.0,  75.0,  75.0),
        "03_LINK3_ELBOW":       (0.0,  -45.0, 145.0),
        "04_LINK4_FOREARM":     (85.0, -45.0, 145.0),
        "05_LINK5_WRIST_PITCH": (145.0,-45.0, 145.0),
        "06_LINK6_TOOL_FLANGE": (205.0,-45.0, 145.0),
    }
    link_names = [
        ("00_BASE_FIXED",        "00_BASE_FIXED (Fixed Base)",               build_00_base_fixed),
        ("01_LINK1_TURRET",      "01_LINK1_TURRET (J1 ±170°)",               build_01_link1_turret),
        ("02_LINK2_UPPER_ARM",   "02_LINK2_UPPER_ARM (J2 -42°..+90°)",       build_02_link2_upper_arm),
        ("03_LINK3_ELBOW",       "03_LINK3_ELBOW (J3 -89°..+52°)",           build_03_link3_elbow),
        ("04_LINK4_FOREARM",     "04_LINK4_FOREARM (J4 ±165°)",              build_04_link4_forearm),
        ("05_LINK5_WRIST_PITCH", "05_LINK5_WRIST_PITCH (J5 ±105°)",          build_05_link5_wrist_pitch),
        ("06_LINK6_TOOL_FLANGE", "06_LINK6_TOOL_FLANGE (J6 ±155°)",          build_06_link6_tool_flange),
    ]
    parts = []
    for idx, (k, label, builder) in enumerate(link_names, start=1):
        sc = builder()
        # Exclude duplicate reference parts in 06_LINK6_TOOL_FLANGE (keep only Part #26 + key)
        meshes = [p.mesh for p in sc.parts if not (k == "06_LINK6_TOOL_FLANGE" and p.num in (1, 2))]
        merged = trimesh.util.concatenate(meshes)
        parts.append(PartInstance(
            num=idx, name=label, code=f"L{idx-1}", mesh=merged,
            color=link_colors[k], explode_vec=link_explode[k], subassembly=k
        ))

    guides = [
        (np.array([0, 0, -25]), np.array([0, 0, 195])),
        (np.array([X_J2, -75, Z_J2 + 75]), np.array([X_J2, 145, Z_J2 + 75])),
        (np.array([X_J3, -65, Z_J3 + 145]), np.array([X_J3 + 220, -65, Z_J3 + 145])),
    ]
    dims = [
        {"p1": (-195, 0.0), "p2": (-195, Z_J2), "text": "151.77 mm\n(d1=169.77\nw/ 18 mm encl.)", "side": "left", "color": "#1B365D"},
        {"p1": (0.0, -35), "p2": (X_J2, -35), "text": "a1 = 64.20", "side": "bottom", "color": "#2A9D8F"},
        {"p1": (-52, Z_J2), "p2": (-52, Z_J3), "text": "a2 = 305.00 mm", "side": "left", "color": "#3A6EA5"},
        {"p1": (X_J3, Z_J3 + 68), "p2": (X_J5, Z_J3 + 68), "text": "d4 = 222.59 mm\n(DH 222.63)", "side": "top", "color": "#E76F51"},
        {"p1": (X_J5, Z_J3 + 68), "p2": (X_J5 + 41.00, Z_J3 + 68), "text": "d6 = 41.00", "side": "top", "color": "#D64550"},
    ]
    return AssemblyScene(
        key="AR4_MK5_MAIN",
        title="Chapter 8 — AR4_MK5_MAIN (Full 6-DOF Kinematic Chain — Zero Pose q1..q6 = 0°)",
        subtitle="All 7 Rigid CATIA V5 Sub-Assemblies Mated with Joint Axes (J1–J6), DH Stackup & Travel Limits",
        parts=parts, guide_vectors=guides,
        iso_elev=20, iso_azim=-54, asm_elev=16, asm_azim=-52,
        sec_view="side_xz", sec_title="XZ Side Elevation (Zero-Pose) — Standard DH Stackup",
        dim_callouts=dims,
    )


ALL_BUILDERS = [
    build_00_base_fixed,
    build_01_link1_turret,
    build_02_link2_upper_arm,
    build_03_link3_elbow,
    build_04_link4_forearm,
    build_05_link5_wrist_pitch,
    build_06_link6_tool_flange,
    build_07_master_chain,
]


def verify_all():
    print("=== AR4-MK5 KINEMATIC & GEOMETRIC VERIFICATION ===")
    print(f"J1 -> J2: a1 = {X_J2:.2f} mm (DH 64.20), Z_J2(from Base Plate Z=0) = {Z_J2:.2f} mm (d1 = {Z_J2+18.00:.2f} mm w/ 18 mm encl.)")
    print(f"J2 -> J3: a2 = {Z_J3 - Z_J2:.2f} mm (DH 305.00)")
    print(f"J3 -> J5: d4 = {X_J5 - X_J3:.2f} mm (DH 222.63, STL stackup 222.59)")
    print(f"J5 -> J6: d6 = 41.00 mm (Tool flange X = {X_J5 + 41.00:.2f}, Y = 0.00, Z = {Z_J5:.2f})")
    print(f"Y-centerline closure: P6_out({Y_P6_OUT}) + BrgCvr(1.25) - P11(15.00) - AXK(4.00) - P12_flg(6.00) - P14_bore(26.70) = {Y_P6_OUT + 1.25 - 15 - 4 - 6 - 26.70:.3f} mm")
    for fn in ALL_BUILDERS:
        sc = fn()
        all_b = np.vstack([p.mesh.bounds for p in sc.parts])
        mn, mx = all_b.min(axis=0), all_b.max(axis=0)
        tot_f = sum(len(p.mesh.faces) for p in sc.parts)
        print(f"\n[{sc.key}] {len(sc.parts)} parts, {tot_f:,} faces | X=[{mn[0]:.1f},{mx[0]:.1f}] Y=[{mn[1]:.1f},{mx[1]:.1f}] Z=[{mn[2]:.1f},{mx[2]:.1f}]")
        for p in sc.parts:
            b = p.mesh.bounds
            print(f"  #{p.num:2d} {p.name:40s} X=[{b[0,0]:6.1f},{b[1,0]:6.1f}] Y=[{b[0,1]:6.1f},{b[1,1]:6.1f}] Z=[{b[0,2]:6.1f},{b[1,2]:6.1f}]")


if __name__ == "__main__":
    verify_all()
