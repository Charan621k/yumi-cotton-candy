"""Single source of truth for the scene geometry and task poses.

    python3 gen_scene.py --machine bartscher_b5000 --out ../include/yumi_candy_task/scene_generated.hpp

Writes the C++ header used by candy_task, plus scene.json / task_poses.json in the
current directory (used by the offline collision checker). Needs numpy + scipy.

World frame: table top is z = 0, robot faces +x, left arm on +y.
"""
import argparse, json, math, sys

import numpy as np
from scipy.spatial.transform import Rotation as Rot

# ------------------------------------------------------------------------------ machines
# Outer dimensions come from datasheets / shop pages. Bowl depth, head size and head height
# are NOT published for any of these machines: they are assumptions (marked "assumed") –
# measure the real machine and update them.
MACHINES = {
    # small model used in the first simulation
    "tabletop_small": dict(width=0.36, height=0.18, bowl_r=0.16, bowl_depth=0.13,
                           head_r=0.035, head_h=0.06, label="Generic small machine (first simulation)"),
    # Bartscher B5000: 520 x 520 x 480 mm, inner bowl 500 mm (datasheet)
    "bartscher_b5000": dict(width=0.52, height=0.48, bowl_r=0.25, bowl_depth=0.19,   # depth assumed
                            head_r=0.05, head_h=0.10,                                 # assumed
                            label="Bartscher B5000"),
    # Royal Catering RCZK-1030-W: 515 x 515 x 420 mm, bowl 52 cm (listing title)
    "royal_rczk1030": dict(width=0.515, height=0.42, bowl_r=0.26, bowl_depth=0.19,    # depth assumed
                           head_r=0.05, head_h=0.10,                                  # assumed
                           label="Royal Catering RCZK-1030-W"),
}

BOWL_T = 0.01          # bowl wall thickness
FLOSS_MAX_R = 0.05     # final floss sphere radius
DOWN = Rot.from_matrix(np.diag([1., -1., -1.]))
SIDE = Rot.from_matrix(np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float))
UP = Rot.identity()
POUR_YAW = math.radians(60)   # approach direction of the pouring arm (commercial machines)


def build(machine="bartscher_b5000", xc=None, stick_len=None, tilt_deg=30.0):
    m = MACHINES[machine]
    small = machine == "tabletop_small"
    xc = xc if xc is not None else (0.40 if small else 0.45)
    M = dict(x=xc, y=0.0)
    stick_len = stick_len if stick_len is not None else (0.25 if small else 0.30)

    rim = m["height"]
    floor = rim - m["bowl_depth"]
    head_top = floor + m["head_h"]
    R = m["bowl_r"]

    # cup and stick holder sit on the table beside the machine, clear of its housing
    side_y = 0.26 if small else m["width"] / 2 + 0.07
    CUP = dict(x=0.32 if small else 0.28, y=-side_y, r=0.018, h=0.08)
    HOLD = dict(x=0.30 if small else 0.26, y=side_y, h=0.08, gap=0.020, wall=0.008)   # 20 mm tube for a 7 mm stick: leaves room for IK orientation tolerance
    HOLDER_BASE_H = 0.02
    STICK = dict(r=0.0035, L=stick_len, z0=0.023)

    objs = {}
    objs["table"] = dict(type="box", size=[1.0, 1.4, 0.04], pos=[0.30, 0.0, -0.023])
    objs["machine_base"] = dict(type="box", size=[m["width"], m["width"], floor], pos=[M["x"], M["y"], floor / 2])
    n = 16 if small else 24
    seg = 2 * (R + BOWL_T) * math.tan(math.pi / n) + 0.004
    for i in range(n):
        a = 2 * math.pi * i / n
        objs[f"bowl_wall_{i:02d}"] = dict(type="box", size=[BOWL_T, seg, m["bowl_depth"]],
            pos=[M["x"] + (R + BOWL_T / 2) * math.cos(a), M["y"] + (R + BOWL_T / 2) * math.sin(a),
                 floor + m["bowl_depth"] / 2], yaw=a)
    objs["spinner_head"] = dict(type="cylinder", r=m["head_r"], h=m["head_h"], pos=[M["x"], M["y"], floor + m["head_h"] / 2])
    objs["sugar_cup"] = dict(type="cylinder", r=CUP["r"], h=CUP["h"], pos=[CUP["x"], CUP["y"], CUP["h"] / 2])
    g, w, h = HOLD["gap"], HOLD["wall"], HOLD["h"]
    objs["holder_base"] = dict(type="box", size=[g + 2 * w, g + 2 * w, HOLDER_BASE_H], pos=[HOLD["x"], HOLD["y"], HOLDER_BASE_H / 2])
    for k, (dx, dy, sx, sy) in enumerate([(1, 0, w, g + 2 * w), (-1, 0, w, g + 2 * w), (0, 1, g, w), (0, -1, g, w)]):
        objs[f"holder_wall_{k}"] = dict(type="box", size=[sx, sy, h],
            pos=[HOLD["x"] + dx * (g / 2 + w / 2), HOLD["y"] + dy * (g / 2 + w / 2), h / 2])
    objs["stick"] = dict(type="cylinder", r=STICK["r"], h=STICK["L"], pos=[HOLD["x"], HOLD["y"], STICK["z0"] + STICK["L"] / 2])

    # ---------------------------------------------------------------- task poses
    tilt = Rot.from_rotvec([-math.radians(tilt_deg), 0, 0]) * DOWN
    beyond = STICK["L"] - 0.02                       # gripped 2 cm below the top of the stick
    tip = np.array([M["x"], M["y"] + (0.06 if small else 0.08), head_top + (0.01 if small else 0.04)])
    ztool = tilt.as_matrix()[:, 2]
    spin_tcp = tip - beyond * ztool
    grasp_z = STICK["z0"] + STICK["L"] - 0.02
    # floss collects near the tip; sphere centre 6 cm back from the tip
    floss_c = beyond - 0.06
    # straight retreat along the stick axis until the full-size floss (r = 5 cm) and the tip are 3 cm above the rim
    rise = -ztool[2]                                   # height gained per metre of retreat
    floss_bottom = (spin_tcp + floss_c * ztool)[2] - FLOSS_MAX_R
    exit_d = max(0.05, (rim + 0.03 - floss_bottom) / rise, (rim + 0.03 - tip[2]) / rise)
    above_tcp = spin_tcp - exit_d * ztool
    over_z = (0.26 if small else rim + 0.10)
    poses = {
        "L_PREGRASP": ([HOLD["x"], HOLD["y"], grasp_z + 0.11], DOWN),
        "L_GRASP":    ([HOLD["x"], HOLD["y"], grasp_z], DOWN),
        "L_LIFT":     ([HOLD["x"], HOLD["y"], grasp_z + (0.22 if small else 0.12)], DOWN),
        "L_ABOVE":    (above_tcp.tolist(), tilt),
        "L_SPIN":     (spin_tcp.tolist(), tilt),
        # Commercial machines: hand over beside the machine, stick tilted 45° forward toward the customer
        # (upright at the old spot drove the left elbow into the bowl wall).
        "L_SERVE":    ([0.36, 0.32, 0.40], UP) if small else ([0.25, 0.40, 0.50], Rot.from_euler("y", math.radians(45))),
        "R_PREGRASP": ([CUP["x"] - 0.08, CUP["y"], 0.05], SIDE),
        "R_GRASP":    ([CUP["x"], CUP["y"], 0.05], SIDE),
        "R_LIFT":     ([CUP["x"], CUP["y"], over_z], SIDE),
        # Commercial machines: the right arm comes in from its own side with the tool yawed 60° toward the
        # bowl centre. Pointing straight forward at rim height folds the arm onto itself (link 2 vs link 4).
        "R_OVER":     ([M["x"] - 0.02, M["y"] - 0.03, over_z], SIDE) if small else
                      ((np.array([M["x"], M["y"], rim + 0.06]) - 0.03 * np.array([math.cos(POUR_YAW), math.sin(POUR_YAW), 0])).tolist(),
                       Rot.from_euler("z", POUR_YAW) * SIDE),
    }
    consts = dict(stick_r=STICK["r"], stick_L=STICK["L"], beyond=beyond, floss_c=floss_c, exit_d=exit_d,
                  cup_r=CUP["r"], cup_h=CUP["h"], spin_tip=tip.tolist(), rim=rim, head_top=head_top)
    return objs, poses, consts, m


def write_header(path, objs, poses, c, label):
    def cpp_pose(name, p, r):
        q = r.as_quat()  # x y z w
        return (f"inline const PoseSpec {name}{{{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}, "
                f"{q[0]:.6f}, {q[1]:.6f}, {q[2]:.6f}, {q[3]:.6f}}};")
    L = ["// AUTO-GENERATED by tools/gen_scene.py -- edit that script, not this file.",
         f"// Machine: {label}",
         "// World frame: table top is z = 0, robot faces +x, left arm on +y.",
         "#pragma once", "#include <array>", "#include <string>", "#include <vector>", "",
         "namespace candy {", "",
         "struct ObjSpec { std::string id; bool is_box; std::array<double, 3> dims; std::array<double, 3> pos; double yaw; };",
         "struct PoseSpec { double x, y, z, qx, qy, qz, qw; };", "",
         "inline const std::vector<ObjSpec> kSceneObjects = {"]
    for name, o in objs.items():
        d, isb = (o["size"], "true") if o["type"] == "box" else ([o["h"], o["r"], 0.0], "false")
        p = o["pos"]
        L.append(f'  {{"{name}", {isb}, {{{d[0]:.4f}, {d[1]:.4f}, {d[2]:.4f}}}, {{{p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}}}, {o.get("yaw", 0.0):.6f}}},')
    L += ["};", "",
          f"inline constexpr double kStickRadius = {c['stick_r']};",
          f"inline constexpr double kStickLength = {c['stick_L']};",
          f"inline constexpr double kStickBeyondTcp = {c['beyond']:.4f};  // m of stick past the TCP",
          f"inline constexpr double kFlossCentre = {c['floss_c']:.4f};   // floss sphere centre, m along TCP z",
          f"inline constexpr double kFlossMaxRadius = {FLOSS_MAX_R};",
          f"inline constexpr double kExitDistance = {c['exit_d']:.4f};  // straight retreat along the stick out of the bowl",
          f"inline constexpr double kCupRadius = {c['cup_r']};",
          f"inline constexpr double kCupHeight = {c['cup_h']};",
          "inline constexpr double kGripOpen = 0.025;     // gripper joint [m]; finger gap = 2 * value",
          f"inline constexpr double kGripStick = {c['stick_r']:.4f};",
          f"inline constexpr double kGripCup = {c['cup_r']:.4f};", ""]
    L += [cpp_pose(k, p, r) for k, (p, r) in poses.items()]
    L += ["", "}  // namespace candy", ""]
    open(path, "w").write("\n".join(L))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--machine", default="bartscher_b5000", choices=sorted(MACHINES))
    ap.add_argument("--xc", type=float, default=None, help="machine centre distance in front of the robot [m]")
    ap.add_argument("--stick", type=float, default=None, help="stick length [m]")
    ap.add_argument("--out", default="scene_generated.hpp")
    a = ap.parse_args()
    objs, poses, consts, m = build(a.machine, a.xc, a.stick)
    json.dump(dict(objects=objs, consts=consts), open("scene.json", "w"), indent=1)
    json.dump({k: (list(p), r.as_matrix().tolist()) for k, (p, r) in poses.items()}, open("task_poses.json", "w"), indent=1)
    write_header(a.out, objs, poses, consts, m["label"])
    print(f"{m['label']}: {len(objs)} objects, rim {consts['rim']:.3f} m, head top {consts['head_top']:.3f} m, "
          f"exit {consts['exit_d']:.3f} m -> {a.out}")
