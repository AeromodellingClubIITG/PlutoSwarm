#!/usr/bin/env python3
"""
Generate a Pluto 1.2 SDF for one drone instance from templates/pluto.sdf.jinja.

  generate_pluto_sdf.py --name pluto_1 --backend magis_sitl --sitl-port 9101 [-o out.sdf]

Backends:
  gz_velocity : Gazebo MulticopterVelocityControl (TEMPORARY baseline, not Magis V2)
  magis_sitl  : real Magis V2 firmware SITL via the pluto_sitl_bridge plugin
Only the selected backend's plugin is present in the generated SDF.

Geometry, mass, inertia, collision, rotor poses, rotor numbering and meshes are READ from the
company-supplied model models/pluto_1_2/model.sdf (kept byte-identical to the supplied ZIP), so
that file is the single source of truth. Not in the company model and therefore defined here:
rotor spin directions (ROTOR_SPIN) and the firmware->rotor motor map (pluto_physical.yaml).
"""
import argparse
import os
import sys
import xml.etree.ElementTree as ET

import jinja2
import yaml

BACKENDS = ("gz_velocity", "magis_sitl")
COMPANY_MODEL = os.path.join("models", "pluto_1_2", "model.sdf")

# Company numbering (+X forward, +Y left): rotor_0 (+X,-Y) front-right, rotor_1 (+X,+Y) front-left,
# rotor_2 (-X,+Y) rear-left, rotor_3 (-X,-Y) rear-right.
# Spin is NOT given by the company model. [ASSUMED] Each rotor keeps the spin Magis V2 mixerQuadX
# expects at that physical position (front-right CCW, front-left CW, rear-left CCW, rear-right CW);
# diagonal pairs 0/2 and 1/3 share a prop mesh (mirrored inertia), consistent with this.
ROTOR_SPIN = {0: "ccw", 1: "cw", 2: "ccw", 3: "cw"}
ROTOR_POSITION = {0: "front-right", 1: "front-left", 2: "rear-left", 3: "rear-right"}
INERTIA_KEYS = ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")


def share_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    for cand in (os.path.join(here, ".."), os.path.join(here, "..", "..", "..", "share", "pluto_description")):
        if os.path.isdir(os.path.join(cand, "templates")):
            return os.path.abspath(cand)
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("pluto_description")
    except Exception:
        raise RuntimeError("cannot locate pluto_description share directory")


def _txt(el, path, default="0 0 0 0 0 0"):
    e = el.find(path)
    return " ".join(e.text.split()) if e is not None and e.text else default


def _inertial(link):
    i = link.find("inertial")
    return {"inertial_pose": _txt(i, "pose"), "mass": float(i.find("mass").text),
            "inertia": {k: float(i.find(f"inertia/{k}").text) for k in INERTIA_KEYS}}


def load_company_model(share=None):
    """Parse the company SDF -> dict(base=..., rotors=[...], ground_offset=...)."""
    path = os.path.join(share or share_dir(), COMPANY_MODEL)
    model = ET.parse(path).getroot().find("model")
    base = model.find("link[@name='base_link']")
    coll = base.find("collision")
    size = [float(v) for v in coll.find("geometry/box/size").text.split()]
    cpose = [float(v) for v in _txt(coll, "pose").split()]
    out = {
        "source": path,
        "base": dict(_inertial(base), mesh=base.find("visual/geometry/mesh/uri").text.strip(),
                     collision_pose=" ".join(f"{v:g}" for v in cpose), collision_size=" ".join(f"{v:g}" for v in size)),
        # height of base_link origin above the lowest point of the collision box (= landing pads)
        "ground_offset": size[2] / 2.0 - cpose[2],
        "rotors": [],
    }
    for i in range(4):
        link = model.find(f"link[@name='rotor_{i}']")
        joint = model.find(f"joint[@name='rotor_{i}_joint']")
        if link is None or joint is None:
            raise RuntimeError(f"{path}: rotor_{i} / rotor_{i}_joint missing")
        if joint.find("parent").text.strip() != "base_link" or joint.find("child").text.strip() != f"rotor_{i}":
            raise RuntimeError(f"{path}: rotor_{i}_joint does not connect base_link -> rotor_{i}")
        out["rotors"].append(dict(_inertial(link), i=i, pose=_txt(link, "pose"), axis=_txt(joint, "axis/xyz"),
                                  mesh=link.find("visual/geometry/mesh/uri").text.strip(),
                                  dir=ROTOR_SPIN[i], position=ROTOR_POSITION[i]))
    return out


def marker_geometry(marker_cfg, base=None):
    """
    ArUco plate pose on base_link: centred on the frame, 2 mm above the top of the base collision box.
    marker_cfg: dict(id, dict="DICT_4X4_50", marker_size=0.05, plate_size=0.06, yaw=0, x=0, y=0).
    Returns the template dict (also used by the camera pose estimator: z = marker height above base_link).
    """
    if not marker_cfg:
        return None
    if base is None:
        base = load_company_model()["base"]
    cz = float(base["collision_pose"].split()[2])
    sz = float(base["collision_size"].split()[2])
    dict_name = str(marker_cfg.get("dict", "DICT_4X4_50"))
    mid = int(marker_cfg["id"])
    return dict(id=mid, dict=dict_name,
                marker=float(marker_cfg.get("marker_size", 0.05)), plate=float(marker_cfg.get("plate_size", 0.06)),
                x=float(marker_cfg.get("x", 0.0)), y=float(marker_cfg.get("y", 0.0)),
                z=round(cz + sz / 2.0 + 0.002, 5), yaw=float(marker_cfg.get("yaw", 0.0)),
                texture=f"model://aruco_markers/materials/textures/{dict_name.lower()}_id{mid}.png")


DEFAULT_DISTURBANCES = {"motor_gains": "1 1 1 1", "wind_sigma_mps2": 0.0, "wind_corr_s": 1.0, "wind_z_ratio": 0.3,
                        "wind_seed": 1, "tau_up": None, "tau_down": None, "soc_start": None}


def generate(name, backend, sitl_port=9100, ns=None, params_file=None, visuals=True, lockstep_mode="strict",
             marker=None, disturbances=None, tof_enabled=False, firmware_tof=False):
    """disturbances: optional per-drone overrides from a noise profile (see DEFAULT_DISTURBANCES)."""
    if backend not in BACKENDS:
        raise ValueError(f"backend must be one of {BACKENDS}, got {backend!r}")
    share = share_dir()
    with open(params_file or os.path.join(share, "config", "pluto_physical.yaml")) as f:
        p = yaml.safe_load(f)
    motor_map = [int(v) for v in str(p.get("motor_map", "0 1 2 3")).split()]
    if sorted(motor_map) != [0, 1, 2, 3]:
        raise ValueError(f"motor_map must be a permutation of 0 1 2 3, got {motor_map}")
    m = load_company_model(share)
    env = jinja2.Environment(loader=jinja2.FileSystemLoader(os.path.join(share, "templates")),
                             undefined=jinja2.StrictUndefined, keep_trailing_newline=True)

    class Obj(dict):
        __getattr__ = dict.__getitem__

    def wrap(d):
        if isinstance(d, dict):
            return Obj({k: wrap(v) for k, v in d.items()})
        if isinstance(d, list):
            return [wrap(v) for v in d]
        return d

    return env.get_template("pluto.sdf.jinja").render(
        name=name, ns=ns or name, backend=backend, sitl_port=sitl_port, p=wrap(p),
        base=wrap(m["base"]), rotors=wrap(m["rotors"]), motor_map=" ".join(map(str, motor_map)),
        visuals=visuals, lockstep_mode=lockstep_mode, dist=wrap(dict(DEFAULT_DISTURBANCES, **(disturbances or {}))),
        marker=wrap(marker_geometry(marker, m["base"])) if (marker and visuals) else None,
        tof_enabled=tof_enabled, firmware_tof=firmware_tof)


def ground_offset():
    """z of base_link above the ground when the landing pads touch it (add to the spawn height)."""
    return load_company_model()["ground_offset"]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="pluto_1")
    ap.add_argument("--namespace", default=None)
    ap.add_argument("--backend", default="magis_sitl", choices=BACKENDS)
    ap.add_argument("--sitl-port", type=int, default=9100)
    ap.add_argument("--params", default=None)
    ap.add_argument("--no-visuals", action="store_true")
    ap.add_argument("--lockstep-mode", default="strict", choices=("strict", "pipelined"))
    ap.add_argument("-o", "--output", default="-")
    a = ap.parse_args(argv)
    sdf = generate(a.name, a.backend, a.sitl_port, a.namespace, a.params, not a.no_visuals, a.lockstep_mode)
    if a.output == "-":
        sys.stdout.write(sdf)
    else:
        with open(a.output, "w") as f:
            f.write(sdf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
