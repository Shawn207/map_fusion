#!/usr/bin/env python3
"""Fuse the Spot and UAV point-cloud maps recorded in two ROS1 bags.

Pipeline
  1. read the registered 1 Hz clouds + odometry of each robot from its bag
  2. bring the UAV cloud into the Spot `map` frame with the static transform
     (taken from /tf_static in either bag, or --uav-init, or the built-in default)
  3. refine that transform with a rigid point-to-plane ICP (UAV -> Spot)
  4. write PCDs, transforms, trajectories and a report
  5. open the merged cloud in CloudCompare

Usage
  fuse_maps.py --spot spot.bag --uav flight.bag [--out DIR] [--no-view]

Only needs numpy + scipy (no ROS installation).
"""
import argparse
import datetime
import os
import shutil
import subprocess
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from minibag import Bag, parse_odometry, parse_pc2_meta, parse_tf  # noqa: E402

# Static transform map -> uav/camera_init used when no bag contains it in /tf_static
# and --uav-init is not given: (x, y, z, yaw_deg). Value from the 2026-12-05 flight.
DEFAULT_UAV_INIT = (0.0, -1.73, 0.125, 0.0)
PC2_DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def log(msg=""):
    print(msg, flush=True)


# ----------------------------------------------------------------- bag reading
def read_robot(path, cloud_topic, odom_topic):
    """Return dict(xyz Nx3, intensity N, frame, n_scans, odom Mx8 [t x y z qx qy qz qw], odom_frame, tf_static)."""
    try:
        bag = Bag(path)
    except Exception as e:
        sys.exit("ERROR: cannot read %s as a ROS1 bag (%s)" % (path, e))
    topics = bag.topics()
    for t in (cloud_topic, odom_topic):
        if t not in topics or topics[t]["n"] == 0:
            pcs = [k for k, v in topics.items() if v["type"] in ("sensor_msgs/PointCloud2", "nav_msgs/Odometry")]
            sys.exit("ERROR: topic %s not found in %s\n       PointCloud2/Odometry topics in this bag: %s"
                     % (t, path, ", ".join(sorted(pcs)) or "none"))
    pts, inten, odom, tfs = [], [], [], []
    frame = odom_frame = None
    for topic, _, raw in bag.messages({cloud_topic, odom_topic, "/tf_static"}):
        if topic == cloud_topic:
            m = parse_pc2_meta(raw)
            frame = frame or m["frame"]
            names = [f[0] for f in m["fields"]]
            dt = np.dtype({"names": names, "formats": [PC2_DTYPES[f[2]] for f in m["fields"]],
                           "offsets": [f[1] for f in m["fields"]], "itemsize": m["point_step"]})
            a = np.frombuffer(raw, dtype=dt, count=m["npts"], offset=m["data_off"])
            p = np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64)
            i = a["intensity"].astype(np.float32) if "intensity" in names else np.zeros(len(p), np.float32)
            ok = np.isfinite(p).all(1)
            pts.append(p[ok])
            inten.append(i[ok])
        elif topic == odom_topic:
            o = parse_odometry(raw)
            odom_frame = odom_frame or o["frame"]
            odom.append((o["stamp"],) + tuple(o["p"]) + tuple(o["q"]))
        else:
            tfs += parse_tf(raw)
    odom = np.array(odom)
    odom = odom[np.argsort(odom[:, 0])]
    return dict(xyz=np.vstack(pts), intensity=np.concatenate(inten), frame=frame, n_scans=len(pts),
                odom=odom, odom_frame=odom_frame, tf_static=tfs)


# ------------------------------------------------------------------- geometry
def make_T(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def apply_T(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def describe_T(T):
    ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3]) - 1) / 2, -1, 1)))
    yaw = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
    return "t=(%.3f, %.3f, %.3f) m  |t|=%.3f m  yaw=%.2f deg  total rot=%.2f deg" % (
        *T[:3, 3], np.linalg.norm(T[:3, 3]), yaw, ang)


def lookup_static(tfs, parent, child):
    """Direct static transform parent -> child (or inverse) from a list of tf dicts, else None."""
    for x in tfs:
        T = make_T(Rotation.from_quat(x["q"]).as_matrix(), x["p"])
        if x["frame"].strip("/") == parent and x["child"].strip("/") == child:
            return T
        if x["frame"].strip("/") == child and x["child"].strip("/") == parent:
            return np.linalg.inv(T)
    return None


def voxel_down(p, size):
    _, idx = np.unique(np.floor(p / size).astype(np.int64), axis=0, return_index=True)
    return p[idx]


def planar_normals(p, k=20, planarity=0.05):
    """Normals from k-NN PCA; mask marks points lying on a locally planar surface."""
    _, idx = cKDTree(p).query(p, k=k, workers=-1)
    q = p[idx]
    q = q - q.mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", q, q) / k)
    return v[:, :, 0], w[:, 0] < planarity * w[:, 1]


def rodrigues(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def icp_point_to_plane(src, tgt, voxel, max_src=150000, seed=0):
    """Rigid T such that T*src aligns with tgt. Robust (Cauchy) point-to-plane, coarse-to-fine."""
    normals, planar = planar_normals(tgt)
    if planar.sum() < 1000:
        sys.exit("ERROR: too few planar points in the reference map for ICP (%d)" % planar.sum())
    tp, tn = tgt[planar], normals[planar]
    tree = cKDTree(tp)
    rng = np.random.default_rng(seed)
    s0 = src[rng.choice(len(src), min(len(src), max_src), replace=False)]
    R, t = np.eye(3), np.zeros(3)
    rms = np.nan
    for max_corr, iters in ((0.5, 15), (0.25, 20), (0.10, 40)):
        for _ in range(iters):
            s = s0 @ R.T + t
            d, i = tree.query(s, workers=-1)
            m = d < max_corr
            if m.sum() < 500:
                sys.exit("ERROR: ICP lost overlap (only %d correspondences within %.2f m). "
                         "The initial transform is probably wrong; pass --uav-init." % (m.sum(), max_corr))
            p, n = s[m], tn[i[m]]
            r = ((p - tp[i[m]]) * n).sum(1)
            w = 1.0 / (1.0 + (r / voxel) ** 2)
            J = np.hstack([np.cross(p, n), n])
            x = np.linalg.solve((J * w[:, None]).T @ J + 1e-9 * np.eye(6), -(J * w[:, None]).T @ r)
            dR = rodrigues(x[:3])
            R, t = dR @ R, dR @ t + x[3:]
            rms = float(np.sqrt((w * r * r).sum() / w.sum()))
            if np.linalg.norm(x) < 1e-6:
                break
        log("    max corr %.2f m: %5.1f%% correspondences, weighted point-to-plane rms %.1f mm"
            % (max_corr, 100 * m.mean(), 1000 * rms))
    return make_T(R, t), rms


def overlap_stats(a, b):
    d, _ = cKDTree(b).query(a, workers=-1)
    return dict(median=float(np.median(d)), lt5=float((d < 0.05).mean()), lt10=float((d < 0.10).mean()),
                lt30=float((d < 0.30).mean()))


def fmt_stats(s):
    return "median NN dist %.3f m | within 5 cm: %4.1f%% | 10 cm: %4.1f%% | 30 cm: %4.1f%%" % (
        s["median"], 100 * s["lt5"], 100 * s["lt10"], 100 * s["lt30"])


# ---------------------------------------------------------------------- output
def write_pcd(path, xyz, intensity, label):
    n = len(xyz)
    a = np.zeros(n, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("label", "<u4")])
    a["x"], a["y"], a["z"] = xyz.T
    a["intensity"] = intensity
    a["label"] = label
    with open(path, "wb") as f:
        f.write(("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity label\n"
                 "SIZE 4 4 4 4 4\nTYPE F F F F U\nCOUNT 1 1 1 1 1\nWIDTH %d\nHEIGHT 1\n"
                 "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n" % (n, n)).encode())
        f.write(a.tobytes())


def write_tum(path, odom, T=None):
    """odom: Mx8 [t x y z qx qy qz qw]; optionally left-multiply every pose by T."""
    out = odom.copy()
    if T is not None:
        out[:, 1:4] = apply_T(T, odom[:, 1:4])
        out[:, 4:8] = (Rotation.from_matrix(T[:3, :3]) * Rotation.from_quat(odom[:, 4:8])).as_quat()
    np.savetxt(path, out, fmt="%.6f " + " ".join(["%.6f"] * 7), header="timestamp x y z qx qy qz qw (map frame)")


def find_cloudcompare():
    for c in ("CloudCompare", "cloudcompare", os.path.expanduser("~/.local/bin/CloudCompare")):
        p = shutil.which(c)
        if p:
            return p
    return None


# ------------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description="Fuse Spot + UAV point-cloud maps from two ROS1 bags (rigid ICP).")
    ap.add_argument("--spot", required=True, help="Spot bag (reference map, stays fixed)")
    ap.add_argument("--uav", required=True, help="UAV bag (gets aligned to the Spot map)")
    ap.add_argument("--out", help="output directory (default: ./map_fusion_out/<timestamp>)")
    ap.add_argument("--spot-cloud", default="/spot/cloud_registered_1hz")
    ap.add_argument("--spot-odom", default="/spot/odom")
    ap.add_argument("--uav-cloud", default="/uav/cloud_registered_1hz")
    ap.add_argument("--uav-odom", default="/uav/Odometry")
    ap.add_argument("--map-frame", default="map", help="world frame of the Spot cloud")
    ap.add_argument("--uav-init", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW_DEG"),
                    help="initial transform map -> UAV cloud frame; overrides /tf_static")
    ap.add_argument("--voxel", type=float, default=0.05, help="voxel size [m] used for ICP and metrics")
    ap.add_argument("--no-icp", action="store_true", help="only apply the initial transform")
    ap.add_argument("--no-view", action="store_true", help="do not open CloudCompare")
    args = ap.parse_args()

    out = args.out or os.path.join("map_fusion_out", datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    report = []

    def say(msg=""):
        log(msg)
        report.append(msg)

    say("[1/5] reading bags")
    spot = read_robot(args.spot, args.spot_cloud, args.spot_odom)
    uav = read_robot(args.uav, args.uav_cloud, args.uav_odom)
    for name, path, r in (("Spot", args.spot, spot), ("UAV", args.uav, uav)):
        say("  %-4s %s" % (name, os.path.abspath(path)))
        say("       %d scans, %d points, cloud frame '%s', %d odom poses (frame '%s')"
            % (r["n_scans"], len(r["xyz"]), r["frame"], len(r["odom"]), r["odom_frame"]))

    say("[2/5] initial transform into '%s'" % args.map_frame)
    tfs = spot["tf_static"] + uav["tf_static"]

    def init_for(name, frame, cli):
        frame = (frame or "").strip("/")
        if cli is not None:
            src = "--%s-init" % name.lower()
            T = make_T(Rotation.from_euler("z", cli[3], degrees=True).as_matrix(), cli[:3])
        elif frame == args.map_frame:
            return np.eye(4), "identity (cloud already in map frame)"
        else:
            T = lookup_static(tfs, args.map_frame, frame)
            src = "/tf_static %s -> %s" % (args.map_frame, frame)
            if T is None:
                d = DEFAULT_UAV_INIT
                T = make_T(Rotation.from_euler("z", d[3], degrees=True).as_matrix(), d[:3])
                src = "BUILT-IN DEFAULT (no /tf_static %s -> %s in either bag)" % (args.map_frame, frame)
                say("  WARNING: using the built-in default initial transform %s for %s. "
                    "If the robots started elsewhere, pass --uav-init." % (d, name))
        return T, src

    T_spot, src_spot = init_for("Spot", spot["frame"], None)
    T_init, src_uav = init_for("UAV", uav["frame"], args.uav_init)
    if not np.allclose(T_spot, np.eye(4)):
        spot["xyz"] = apply_T(T_spot, spot["xyz"])
    say("  Spot: %s" % src_spot)
    say("  UAV : %s" % src_uav)
    say("        %s" % describe_T(T_init))
    uav_init_xyz = apply_T(T_init, uav["xyz"])

    S = voxel_down(spot["xyz"], args.voxel)
    U = voxel_down(uav_init_xyz, args.voxel)
    before = overlap_stats(U, S)
    say("  UAV->Spot before ICP: %s" % fmt_stats(before))

    T_icp = np.eye(4)
    if args.no_icp:
        say("[3/5] ICP skipped (--no-icp)")
        after = before
    else:
        say("[3/5] rigid point-to-plane ICP (UAV -> Spot), %d -> %d voxel points" % (len(U), len(S)))
        T_icp, _ = icp_point_to_plane(U, S, args.voxel)
        after = overlap_stats(apply_T(T_icp, U), S)
        say("  ICP correction (in map frame): %s" % describe_T(T_icp))
        say("  UAV->Spot after  ICP: %s" % fmt_stats(after))
        ang = np.degrees(np.arccos(np.clip((np.trace(T_icp[:3, :3]) - 1) / 2, -1, 1)))
        if after["lt5"] <= before["lt5"]:
            say("  WARNING: ICP did not improve the overlap. Inspect the result before using it.")
        if np.linalg.norm(T_icp[:3, 3]) > 1.0 or ang > 15.0:
            say("  WARNING: large ICP correction; it may have converged to a wrong alignment. "
                "Check visually and consider --uav-init.")
        if after["lt30"] < 0.3:
            say("  WARNING: less than 30%% of the UAV map overlaps the Spot map after alignment.")
    T_final = T_icp @ T_init
    uav_final_xyz = apply_T(T_final, uav["xyz"])

    say("[4/5] writing results to %s" % os.path.abspath(out))
    zs, zu = np.zeros(len(spot["xyz"])), np.ones(len(uav["xyz"]))
    write_pcd(os.path.join(out, "spot_map.pcd"), spot["xyz"], spot["intensity"], zs)
    write_pcd(os.path.join(out, "uav_before_icp.pcd"), uav_init_xyz, uav["intensity"], zu)
    write_pcd(os.path.join(out, "uav_aligned.pcd"), uav_final_xyz, uav["intensity"], zu)
    merged = os.path.join(out, "merged_aligned.pcd")
    write_pcd(merged, np.vstack([spot["xyz"], uav_final_xyz]),
              np.concatenate([spot["intensity"], uav["intensity"]]), np.concatenate([zs, zu]))
    np.savetxt(os.path.join(out, "T_map_from_uav_cloud_frame.txt"), T_final, fmt="%.8f",
               header="4x4: p_map = T * p_('%s')  (initial transform followed by ICP correction)" % uav["frame"])
    np.savetxt(os.path.join(out, "T_icp_correction_in_map.txt"), T_icp, fmt="%.8f",
               header="4x4 ICP correction, applied in the map frame after the initial transform")
    write_tum(os.path.join(out, "spot_traj_tum.txt"), spot["odom"],
              None if spot["odom_frame"].strip("/") == args.map_frame else T_spot)
    uav_odom_in_cloud_frame = uav["odom_frame"].strip("/") == (uav["frame"] or "").strip("/")
    write_tum(os.path.join(out, "uav_traj_aligned_tum.txt"), uav["odom"],
              T_final if uav_odom_in_cloud_frame else T_icp)
    if not uav_odom_in_cloud_frame:
        say("  NOTE: UAV odom frame '%s' differs from its cloud frame '%s'; only the ICP correction "
            "was applied to the UAV trajectory." % (uav["odom_frame"], uav["frame"]))
    for f in ("merged_aligned.pcd   Spot + aligned UAV; scalar field 'label': 0 = Spot, 1 = UAV",
              "spot_map.pcd         Spot map (reference, unchanged)",
              "uav_aligned.pcd      UAV map after initial transform + ICP",
              "uav_before_icp.pcd   UAV map with the initial transform only",
              "T_map_from_uav_cloud_frame.txt / T_icp_correction_in_map.txt   4x4 transforms",
              "spot_traj_tum.txt / uav_traj_aligned_tum.txt   trajectories in the map frame (TUM format)"):
        say("  " + f)
    with open(os.path.join(out, "report.txt"), "w") as f:
        f.write("\n".join(report) + "\n")

    if args.no_view:
        log("[5/5] viewer skipped (--no-view)")
        return
    cc = find_cloudcompare()
    if cc is None:
        log("[5/5] CloudCompare not found on PATH; open %s manually" % merged)
    elif not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        log("[5/5] no display available; open %s in CloudCompare manually" % merged)
    else:
        log("[5/5] opening CloudCompare (in Properties set Scalar Field -> Active = 'label': 0 Spot, 1 UAV)")
        subprocess.Popen([cc, os.path.abspath(merged)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True)


if __name__ == "__main__":
    main()
