#!/usr/bin/env python3
"""Procedural STL mesh generator for the compact X-frame quadcopter."""

import math
import os
import struct
import sys


def write_binary_stl(filepath, triangles):
    """Write a list of ((x1,y1,z1), (x2,y2,z2), (x3,y3,z3)) triangles to binary STL."""
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, "wb") as f:
        header = b"Procedural Quadcopter Mesh".ljust(80, b"\x00")
        f.write(header)
        f.write(struct.pack("<I", len(triangles)))
        for v1, v2, v3 in triangles:
            ux, uy, uz = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
            vx, vy, vz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            norm = math.sqrt(nx * nx + ny * ny + nz * nz)
            if norm > 1e-12:
                nx, ny, nz = nx / norm, ny / norm, nz / norm
            else:
                nx, ny, nz = 0.0, 0.0, 1.0
            f.write(
                struct.pack(
                    "<12fH",
                    nx, ny, nz,
                    v1[0], v1[1], v1[2],
                    v2[0], v2[1], v2[2],
                    v3[0], v3[1], v3[2],
                    0,
                )
            )


def loft_profiles(profiles, close_ends=True):
    """
    Loft a sequence of closed 2D cross-sections along X.
    Each profile is a list of (x, y, z) vertices in CCW order when viewed from +X.
    """
    tris = []
    n_pts = len(profiles[0])
    for i in range(len(profiles) - 1):
        p0 = profiles[i]
        p1 = profiles[i + 1]
        for j in range(n_pts):
            jn = (j + 1) % n_pts
            a, b, c, d = p0[j], p0[jn], p1[jn], p1[j]
            tris.append((a, b, c))
            tris.append((a, c, d))
    if close_ends:
        # Start cap (normal towards -X)
        first = profiles[0]
        cx = sum(p[0] for p in first) / n_pts
        cy = sum(p[1] for p in first) / n_pts
        cz = sum(p[2] for p in first) / n_pts
        center0 = (cx, cy, cz)
        for j in range(n_pts):
            jn = (j + 1) % n_pts
            tris.append((center0, first[jn], first[j]))
        # End cap (normal towards +X)
        last = profiles[-1]
        cx = sum(p[0] for p in last) / n_pts
        cy = sum(p[1] for p in last) / n_pts
        cz = sum(p[2] for p in last) / n_pts
        center1 = (cx, cy, cz)
        for j in range(n_pts):
            jn = (j + 1) % n_pts
            tris.append((center1, last[j], last[jn]))
    return tris


def make_box(cx, cy, cz, lx, ly, lz):
    """Axis-aligned box centered at (cx, cy, cz)."""
    hx, hy, hz = lx / 2.0, ly / 2.0, lz / 2.0
    v = [
        (cx - hx, cy - hy, cz - hz),
        (cx + hx, cy - hy, cz - hz),
        (cx + hx, cy + hy, cz - hz),
        (cx - hx, cy + hy, cz - hz),
        (cx - hx, cy - hy, cz + hz),
        (cx + hx, cy - hy, cz + hz),
        (cx + hx, cy + hy, cz + hz),
        (cx - hx, cy + hy, cz + hz),
    ]
    faces = [
        (0, 3, 2, 1),  # -Z
        (4, 5, 6, 7),  # +Z
        (0, 1, 5, 4),  # -Y
        (2, 3, 7, 6),  # +Y
        (0, 4, 7, 3),  # -X
        (1, 2, 6, 5),  # +X
    ]
    tris = []
    for a, b, c, d in faces:
        tris.append((v[a], v[b], v[c]))
        tris.append((v[a], v[c], v[d]))
    return tris


def make_frustum(cx, cy, z0, z1, r0, r1, segs=24):
    """Vertical frustum/cylinder from z0 (radius r0) to z1 (radius r1)."""
    ring0 = []
    ring1 = []
    for i in range(segs):
        ang = 2.0 * math.pi * i / segs
        ca, sa = math.cos(ang), math.sin(ang)
        ring0.append((cx + r0 * ca, cy + r0 * sa, z0))
        ring1.append((cx + r1 * ca, cy + r1 * sa, z1))
    tris = []
    for i in range(segs):
        inext = (i + 1) % segs
        tris.append((ring0[i], ring0[inext], ring1[inext]))
        tris.append((ring0[i], ring1[inext], ring1[i]))
    c0 = (cx, cy, z0)
    c1 = (cx, cy, z1)
    for i in range(segs):
        inext = (i + 1) % segs
        if r0 > 1e-6:
            tris.append((c0, ring0[inext], ring0[i]))
        if r1 > 1e-6:
            tris.append((c1, ring1[i], ring1[inext]))
    return tris


def transform_tris(tris, tx=0.0, ty=0.0, tz=0.0, yaw=0.0):
    cy, sy = math.cos(yaw), math.sin(yaw)
    out = []
    for tri in tris:
        nt = []
        for x, y, z in tri:
            rx = cy * x - sy * y + tx
            ry = sy * x + cy * y + ty
            rz = z + tz
            nt.append((rx, ry, rz))
        out.append(tuple(nt))
    return out


def build_fuselage_top():
    """Sleek silver-white sculpted top shell matching the reference quadcopter."""
    # Stations: (x, half_w_base, half_w_top, z_bot, z_shoulder, z_top, ridge_w, ridge_h)
    stations = [
        (-0.092, 0.025, 0.017, -0.004, 0.011, 0.016, 0.010, 0.018),
        (-0.075, 0.032, 0.024, -0.005, 0.016, 0.024, 0.015, 0.026),
        (-0.035, 0.039, 0.030, -0.005, 0.018, 0.028, 0.018, 0.030),
        ( 0.015, 0.041, 0.032, -0.005, 0.018, 0.028, 0.019, 0.030),
        ( 0.055, 0.036, 0.026, -0.005, 0.015, 0.023, 0.015, 0.025),
        ( 0.082, 0.030, 0.021, -0.004, 0.009, 0.014, 0.012, 0.015),
        ( 0.094, 0.024, 0.016, -0.002, 0.004, 0.007, 0.009, 0.008),
    ]
    profiles = []
    for x, wb, wt, zb, zs, zt, rw, rh in stations:
        # 8-point symmetric CCW cross-section viewed from +X
        prof = [
            (x, -wb, zb),
            (x,  wb, zb),
            (x,  wb, zs),
            (x,  wt, zt),
            (x,  rw, rh),
            (x, -rw, rh),
            (x, -wt, zt),
            (x, -wb, zs),
        ]
        profiles.append(prof)
    return loft_profiles(profiles, close_ends=True)


def build_fuselage_bottom():
    """Matte dark-graphite lower belly chassis."""
    stations = [
        (-0.088, 0.021, 0.024, -0.016, -0.003),
        (-0.065, 0.028, 0.033, -0.021, -0.003),
        ( 0.020, 0.031, 0.038, -0.022, -0.003),
        ( 0.062, 0.025, 0.033, -0.019, -0.003),
        ( 0.086, 0.018, 0.024, -0.011, -0.002),
    ]
    profiles = []
    for x, wbot, wtop, zbot, ztop in stations:
        prof = [
            (x, -wbot, zbot),
            (x,  wbot, zbot),
            (x,  wtop, ztop),
            (x, -wtop, ztop),
        ]
        profiles.append(prof)
    return loft_profiles(profiles, close_ends=True)


def build_front_led_bar():
    """Glowing cyan-blue wrap-around LED strip across the front nose."""
    # Curved horseshoe arc at the nose
    stations = [
        (0.081, -0.027),
        (0.088, -0.023),
        (0.094, -0.014),
        (0.096,  0.000),
        (0.094,  0.014),
        (0.088,  0.023),
        (0.081,  0.027),
    ]
    tris = []
    z0, z1 = -0.0055, 0.0015
    thick = 0.004
    for i in range(len(stations) - 1):
        x0, y0 = stations[i]
        x1, y1 = stations[i + 1]
        # Outward box segment
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        nx, ny = dy / length, -dx / length  # outward normal (pointing +X / +/-Y)
        p0o = (x0, y0)
        p1o = (x1, y1)
        p0i = (x0 - nx * thick, y0 - ny * thick)
        p1i = (x1 - nx * thick, y1 - ny * thick)
        v = [
            (p0i[0], p0i[1], z0),
            (p0o[0], p0o[1], z0),
            (p1o[0], p1o[1], z0),
            (p1i[0], p1i[1], z0),
            (p0i[0], p0i[1], z1),
            (p0o[0], p0o[1], z1),
            (p1o[0], p1o[1], z1),
            (p1i[0], p1i[1], z1),
        ]
        for a, b, c, d in [
            (1, 2, 6, 5),
            (0, 4, 7, 3),
            (4, 5, 6, 7),
            (0, 3, 2, 1),
            (0, 1, 5, 4),
            (3, 7, 6, 2),
        ]:
            tris.append((v[a], v[b], v[c]))
            tris.append((v[a], v[c], v[d]))
    return tris


def build_arms_and_legs():
    """
    Build all 4 swept silver arms, cylindrical motor pods, and tapered landing pegs,
    plus separate dark vent stripes & dark motor bells.
    """
    silver_tris = []
    dark_tris = []

    # 4 motor endpoints (X-config) and shoulder attachment points
    arms = [
        (( 0.036,  0.032,  0.004), ( 0.115,  0.115,  0.006)),  # Front-Left
        (( 0.036, -0.032,  0.004), ( 0.115, -0.115,  0.006)),  # Front-Right
        ((-0.036,  0.030,  0.004), (-0.115,  0.115,  0.006)),  # Rear-Left
        ((-0.036, -0.030,  0.004), (-0.115, -0.115,  0.006)),  # Rear-Right
    ]

    for (x0, y0, z0), (x1, y1, z1) in arms:
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx)

        # Tapered arm beam along local +X from 0 to length
        arm_stations = [
            (0.0,           0.0115, 0.0085, -0.007, 0.009),
            (length * 0.45, 0.0095, 0.0075, -0.006, 0.008),
            (length * 0.88, 0.0085, 0.0068, -0.0055, 0.007),
            (length,        0.0085, 0.0068, -0.0055, 0.007),
        ]
        profs = []
        for lx, wb, wt, zb, zt in arm_stations:
            profs.append([
                (lx, -wb, zb),
                (lx,  wb, zb),
                (lx,  wt, zt),
                (lx, -wt, zt),
            ])
        beam = loft_profiles(profs, close_ends=True)
        silver_tris.extend(transform_tris(beam, tx=x0, ty=y0, tz=z0, yaw=yaw))

        # 3 small dark vent detail slots near motor end on top of each arm
        for k in range(3):
            vx = length * (0.60 + k * 0.08)
            for vy in (-0.0032, 0.0032):
                slot = make_box(vx, vy, 0.0075, 0.0045, 0.0022, 0.0018)
                dark_tris.extend(transform_tris(slot, tx=x0, ty=y0, tz=z0, yaw=yaw))

        # Cylindrical motor pod at tip
        silver_tris.extend(make_frustum(x1, y1, -0.008, 0.012, 0.0135, 0.0145, segs=24))
        # Dark motor bell on top of motor pod
        dark_tris.extend(make_frustum(x1, y1, 0.012, 0.020, 0.0115, 0.0105, segs=24))
        # Tapered landing leg underneath motor pod (bottom at z = -0.044)
        silver_tris.extend(make_frustum(x1, y1, -0.044, -0.008, 0.0028, 0.0065, segs=16))
        # Dark rubber foot pad at bottom of leg
        dark_tris.extend(make_frustum(x1, y1, -0.046, -0.043, 0.0032, 0.0030, segs=16))

    # Top circular power button ring detail on fuselage
    dark_tris.extend(make_frustum(-0.012, 0.0, 0.029, 0.0315, 0.0075, 0.0075, segs=24))
    silver_tris.extend(make_frustum(-0.012, 0.0, 0.0312, 0.0322, 0.0052, 0.0052, segs=24))

    return silver_tris, dark_tris


def build_camera():
    """Front gimbal camera housing + metallic lens bezel + dark lens."""
    housing = []
    # Gimbal bracket & camera body under front nose
    housing.extend(make_box(0.078, 0.0, -0.016, 0.019, 0.028, 0.017))
    # Side gimbal yoke arms
    housing.extend(make_box(0.076, -0.017, -0.014, 0.012, 0.005, 0.018))
    housing.extend(make_box(0.076,  0.017, -0.014, 0.012, 0.005, 0.018))

    # Lens cylinder facing +X (rotated via manual ring construction)
    lens_tris = []
    cx, cy, cz = 0.0875, 0.0, -0.016
    r0, r1 = 0.0062, 0.0056
    segs = 20
    ring0, ring1 = [], []
    for i in range(segs):
        a = 2.0 * math.pi * i / segs
        ring0.append((cx, cy + r0 * math.cos(a), cz + r0 * math.sin(a)))
        ring1.append((cx + 0.004, cy + r1 * math.cos(a), cz + r1 * math.sin(a)))
    for i in range(segs):
        inext = (i + 1) % segs
        lens_tris.append((ring0[i], ring0[inext], ring1[inext]))
        lens_tris.append((ring0[i], ring1[inext], ring1[i]))
        lens_tris.append(((cx + 0.004, cy, cz), ring1[i], ring1[inext]))
    return housing, lens_tris


def build_propeller(direction=1):
    """
    Build a realistic 2-blade tapered airfoil propeller of radius 0.070 m.
    direction = +1 for CCW, -1 for CW (mirrors blade pitch).
    """
    tris = []
    # Central spinner hub
    tris.extend(make_frustum(0.0, 0.0, -0.003, 0.0055, 0.0070, 0.0050, segs=18))

    # Build 2 opposing blades along +X and -X
    blade_stations = [
        (0.006, 0.0050, 0.0024, 0.24),
        (0.018, 0.0082, 0.0022, 0.26),
        (0.038, 0.0095, 0.0018, 0.20),
        (0.056, 0.0078, 0.0014, 0.14),
        (0.068, 0.0042, 0.0010, 0.10),
        (0.071, 0.0012, 0.0006, 0.08),
    ]
    for side in (0.0, math.pi):
        profs = []
        for r, half_c, half_t, pitch in blade_stations:
            p = pitch * direction
            cp, sp = math.cos(p), math.sin(p)
            # 6-point airfoil-like cross-section in local (y, z)
            local_pts = [
                (-half_c, 0.0),
                (-half_c * 0.35, -half_t),
                ( half_c * 0.50, -half_t * 0.7),
                ( half_c, 0.0),
                ( half_c * 0.50,  half_t * 0.9),
                (-half_c * 0.35,  half_t),
            ]
            prof = []
            for ly, lz in local_pts:
                ry = cp * ly - sp * lz
                rz = sp * ly + cp * lz + 0.0015
                prof.append((r, ry, rz))
            profs.append(prof)
        blade_tris = loft_profiles(profs, close_ends=True)
        tris.extend(transform_tris(blade_tris, yaw=side))
    return tris


def main(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    write_binary_stl(os.path.join(out_dir, "fuselage_top.stl"), build_fuselage_top())
    write_binary_stl(os.path.join(out_dir, "fuselage_bottom.stl"), build_fuselage_bottom())
    write_binary_stl(os.path.join(out_dir, "front_led_bar.stl"), build_front_led_bar())

    arms_silver, arms_dark = build_arms_and_legs()
    write_binary_stl(os.path.join(out_dir, "arms_silver.stl"), arms_silver)
    write_binary_stl(os.path.join(out_dir, "arms_dark.stl"), arms_dark)

    cam_housing, cam_lens = build_camera()
    write_binary_stl(os.path.join(out_dir, "camera_housing.stl"), cam_housing)
    write_binary_stl(os.path.join(out_dir, "camera_lens.stl"), cam_lens)

    write_binary_stl(os.path.join(out_dir, "prop_ccw.stl"), build_propeller(direction=1))
    write_binary_stl(os.path.join(out_dir, "prop_cw.stl"), build_propeller(direction=-1))
    print(f"Generated 9 STL meshes in {out_dir}")


if __name__ == "__main__":
    target = sys.argv[1] if len(sys.argv) > 1 else "./meshes"
    main(target)
