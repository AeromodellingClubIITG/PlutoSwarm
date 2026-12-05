# Build a Gazebo (gz-sim) model of the Pluto X drone from the tessellated STEP parts.
# usage: build_model.py meshes.pkl <out_model_dir>
import sys, os, pickle, numpy as np, trimesh, fast_simplification

src, out = sys.argv[1], sys.argv[2]
os.makedirs(f"{out}/meshes", exist_ok=True)
d = pickle.load(open(src, "rb"))

TOTAL_MASS = 0.054          # kg, Drona spec sheet (battery included)

# --- frame: CAD front is +Y; Gazebo front is +X. Rotate -90 deg about Z: (x, y) -> (y, -x)
motors = {k: v for k, v in d.items() if k.startswith("pluto motor")}
mc = np.array([(v[0].max(0) + v[0].min(0)) / 2 for v in motors.values()])
zmin = min(v[0][:, 2].min() for v in d.values())
origin = np.array([mc[:, 0].mean(), mc[:, 1].mean(), zmin])   # centre of motors, bottom of landing pads
def to_model(V):
    p = V - origin
    return np.column_stack([p[:, 1], -p[:, 0], p[:, 2]])

# --- densities (g/cm^3) per part kind, rough but physical; total is rescaled to TOTAL_MASS after
def density(nm):
    n = nm.lower()
    if nm == "SOLID": return 2.0          # 1S LiPo cell
    if "motor" in n: return 5.0           # coreless motor (copper + magnet)
    if nm == "COMPOUND": return 2.2       # flight controller PCB + components
    if "screw" in n: return 2.0
    if "connector" in n and "board" not in n and "battery" not in n: return 2.0
    return 1.1                             # plastics: frame, guards, canopy, props, pads, wires

parts = []
for nm, (V, F, col, vol) in d.items():
    Vm = to_model(V)
    m = vol * 1e-3 * density(nm) * 1e-3   # mm^3 -> cm^3 -> g -> kg
    lo, hi = Vm.min(0), Vm.max(0)
    parts.append(dict(name=nm, V=Vm, F=F, col=col, m=m, c=(lo + hi) / 2, ext=hi - lo))
scale = TOTAL_MASS / sum(p["m"] for p in parts)
for p in parts: p["m"] *= scale
# shift the model origin in XY onto the vehicle centre of mass: the velocity controller assumes rotor arms
# are measured from the base_link origin, so any offset becomes a constant disturbance torque.
_com = sum(p["m"] * p["c"] for p in parts) / TOTAL_MASS
_sh = np.array([_com[0], _com[1], 0.0])
for p in parts: p["V"] = p["V"] - _sh; p["c"] = p["c"] - _sh

def box_inertia(m, e):
    x, y, z = e
    return np.diag([m * (y*y + z*z), m * (x*x + z*z), m * (x*x + y*y)]) / 12.0

def combine(ps, about=None):
    M = sum(p["m"] for p in ps)
    C = sum(p["m"] * p["c"] for p in ps) / M if about is None else about
    I = np.zeros((3, 3))
    for p in ps:
        r = p["c"] - C
        I += box_inertia(p["m"], p["ext"]) + p["m"] * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    return M, C, I

props = [p for p in parts if "propeller" in p["name"]]
body = [p for p in parts if "propeller" not in p["name"]]
Mb, Cb, Ib = combine(body)
Mall, Call, Iall = combine(parts)

# --- rotors: hub = prop bbox centre; spin direction measured from blade pitch (CAD analysis)
rotors = []
for p in props:
    hub = p["c"]
    # blade pitch -> spin (same method as analyze.py, applied in model frame; rotation about Z keeps handedness)
    q = p["V"] - hub; r = np.hypot(q[:, 0], q[:, 1]); s = (r > 0.010) & (r < 0.016)
    phi = np.arctan2(q[s, 1], q[s, 0]); A = np.angle(np.exp(2j * phi).mean()) / 2
    dphi = np.angle(np.exp(1j * (phi - A)))
    dphi = np.where(np.abs(dphi) > np.pi / 2, np.angle(np.exp(1j * (dphi - np.pi))), dphi)
    ccw = np.polyfit(dphi, q[s, 2], 1)[0] > 0
    rotors.append(dict(p=p, hub=hub, ccw=ccw))
# order like Cleanflight/MagisV2 QUAD-X: 0 rear-right, 1 front-right, 2 rear-left, 3 front-left
def quad(h): return (h[0] > 0, h[1] > 0)
order = {(False, False): 0, (True, False): 1, (False, True): 2, (True, True): 3}
rotors.sort(key=lambda R: order[quad(R["hub"])])

def save(V, F, path, target=None):
    if target and len(F) > target:
        V, F = fast_simplification.simplify(V.astype(np.float32), F.astype(np.int32), 1 - target / len(F))
    tm = trimesh.Trimesh(V, F, process=True)
    tm.export(path)
    return len(tm.faces)

# --- body visuals grouped by colour
def group(p):
    c = p["col"]
    if c is None: return "dark"
    if min(c) > 0.85: return "white" if max(c) > 0.95 else "silver"
    if c[0] > 0.4 and c[1] < 0.2: return "red"
    return "dark"
groups = {}
for p in body: groups.setdefault(group(p), []).append(p)
COLORS = {"dark": "0.05 0.05 0.05 1", "white": "0.85 0.85 0.85 1", "silver": "0.7 0.7 0.72 1", "red": "0.6 0.05 0.03 1"}
vis = []
def decimate(p):
    # per-part budget scaled by part size, so tiny-but-dense parts (wires) don't eat the budget
    target = int(np.clip(4000 * np.linalg.norm(p["ext"]) / 0.05, 400, 12000))
    V, F = p["V"], p["F"]
    if len(F) > target:
        V, F = fast_simplification.simplify(V.astype(np.float32), F.astype(np.int32), 1 - target / len(F))
    return np.asarray(V, float), np.asarray(F, np.int64)
for g, ps in groups.items():
    dm = [decimate(p) for p in ps]
    V = np.vstack([v for v, _ in dm]); offs = np.cumsum([0] + [len(v) for v, _ in dm])
    F = np.vstack([f + o for (_, f), o in zip(dm, offs)])
    n = save(V, F, f"{out}/meshes/body_{g}.stl")
    vis.append(g); print(f"body_{g}.stl: {n} tris")
for i, R in enumerate(rotors):
    p = R["p"]; V = p["V"] - R["hub"]
    n = save(V, p["F"], f"{out}/meshes/prop_{i}.stl", target=3000)
    print(f"prop_{i}.stl: {n} tris, hub={np.round(R['hub']*1000,1)} mm, {'ccw' if R['ccw'] else 'cw'}")

# --- collision: flat box covering frame + guards (pads to prop tops) and a box for the canopy
allV = np.vstack([p["V"] for p in body])
lo, hi = allV.min(0), allV.max(0)
prop_top = max(R["hub"][2] for R in rotors) + 0.003
canopy = next(p for p in body if p["name"].startswith("canopy"))
clo, chi = canopy["V"].min(0), canopy["V"].max(0)

# --- motor/rotor physics (estimates for 7x20 mm coreless motor + 45 mm prop; see README)
NS = "pluto"
KF = 3.9e-8        # N/(rad/s)^2   -> max thrust ~0.35 N (~36 g) per motor at 3000 rad/s
KM = 0.006         # m             yaw torque / thrust
WMAX = 3000.0      # rad/s         (~28,600 rpm)
prop_m = props[0]["m"]
Lp = 0.045
Wc, Tp = 0.006, 0.004   # blade chord, hub thickness -> solid-box inertia (satisfies triangle inequality)
prop_I = (prop_m * (Wc**2 + Tp**2) / 12, prop_m * (Lp**2 + Tp**2) / 12, prop_m * (Lp**2 + Wc**2) / 12)

# controller gains: gz's Lee controller produces moment = gain * error (force = gain * vel_err for velocity),
# so the X3 gains are scaled by Pluto/X3 mass and inertia to keep the same closed-loop response.
X3_M, X3_I = 1.5 + 4 * 0.005, np.array([0.0347563, 0.07, 0.0977])
Iv = np.diag(Iall)
vel_gain = 2.7 * Mall / X3_M
# x4 attitude / x2 rate = 2x the X3's attitude bandwidth at the same damping ratio (nano quads are snappier)
att_gain = 4 * np.array([2, 3, 0.15]) * Iv / X3_I
rate_gain = 2 * np.array([0.4, 0.52, 0.18]) * Iv / X3_I

f = lambda a: " ".join(f"{x:.6g}" for x in np.atleast_1d(a))
def inertial(m, c, I):
    return f"""      <inertial>
        <pose>{f(c)} 0 0 0</pose>
        <mass>{m:.6g}</mass>
        <inertia><ixx>{I[0,0]:.6g}</ixx><ixy>{I[0,1]:.6g}</ixy><ixz>{I[0,2]:.6g}</ixz><iyy>{I[1,1]:.6g}</iyy><iyz>{I[1,2]:.6g}</iyz><izz>{I[2,2]:.6g}</izz></inertia>
      </inertial>"""

visuals = "\n".join(f"""      <visual name="body_{g}">
        <geometry><mesh><uri>model://pluto/meshes/body_{g}.stl</uri></mesh></geometry>
        <material><ambient>{COLORS[g]}</ambient><diffuse>{COLORS[g]}</diffuse><specular>0.3 0.3 0.3 1</specular></material>
      </visual>""" for g in vis)

base = f"""    <link name="base_link">
{inertial(Mb, Cb, Ib)}
      <collision name="frame_collision">
        <pose>{f((lo + hi) / 2 * [1, 1, 0] + [0, 0, (lo[2] + prop_top) / 2])} 0 0 0</pose>
        <geometry><box><size>{f(np.r_[hi[:2] - lo[:2], prop_top - lo[2]])}</size></box></geometry>
      </collision>
      <collision name="canopy_collision">
        <pose>{f((clo + chi) / 2)} 0 0 0</pose>
        <geometry><box><size>{f(chi - clo)}</size></box></geometry>
      </collision>
{visuals}
      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on>
        <update_rate>250</update_rate>
      </sensor>
    </link>"""

rot_xml, plug_xml, ctl_rotors = [], [], []
for i, R in enumerate(rotors):
    rot_xml.append(f"""    <link name="rotor_{i}">
      <pose>{f(R['hub'])} 0 0 0</pose>
      <inertial>
        <mass>{prop_m:.6g}</mass>
        <inertia><ixx>{prop_I[0]:.6g}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{prop_I[1]:.6g}</iyy><iyz>0</iyz><izz>{prop_I[2]:.6g}</izz></inertia>
      </inertial>
      <collision name="collision">
        <geometry><cylinder><radius>0.0225</radius><length>0.004</length></cylinder></geometry>
        <surface><contact><collide_bitmask>0</collide_bitmask></contact></surface>
      </collision>
      <visual name="visual">
        <geometry><mesh><uri>model://pluto/meshes/prop_{i}.stl</uri></mesh></geometry>
        <material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material>
      </visual>
    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent>
      <child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>""")
    plug_xml.append(f"""    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <robotNamespace>{NS}</robotNamespace>
      <jointName>rotor_{i}_joint</jointName>
      <linkName>rotor_{i}</linkName>
      <turningDirection>{'ccw' if R['ccw'] else 'cw'}</turningDirection>
      <timeConstantUp>0.01</timeConstantUp>
      <timeConstantDown>0.02</timeConstantDown>
      <maxRotVelocity>{WMAX}</maxRotVelocity>
      <motorConstant>{KF}</motorConstant>
      <momentConstant>{KM}</momentConstant>
      <commandSubTopic>gazebo/command/motor_speed</commandSubTopic>
      <actuator_number>{i}</actuator_number>
      <rotorDragCoefficient>1.0e-06</rotorDragCoefficient>
      <rollingMomentCoefficient>1.0e-09</rollingMomentCoefficient>
      <motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic>
      <rotorVelocitySlowdownSim>20</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>""")
    ctl_rotors.append(f"""        <rotor><jointName>rotor_{i}_joint</jointName><forceConstant>{KF}</forceConstant><momentConstant>{KM}</momentConstant><direction>{1 if R['ccw'] else -1}</direction></rotor>""")

nl = "\n"
sdf = f"""<?xml version="1.0"?>
<!--
  Pluto X [Primus V5] - Drona Aviation nano quadcopter, generated from "Pluto1.2 [Primus V5].step".
  Frame: +X forward, +Y left, +Z up (REP-103). Origin: centre of the four motors, bottom of landing pads.
  Mass {Mall*1000:.1f} g (spec sheet), wheelbase 130 mm, props 45 mm.
  Rotor numbering follows MagisV2/Cleanflight QUAD-X: 0 rear-right (CW), 1 front-right (CCW), 2 rear-left (CCW), 3 front-left (CW).
  Motor constants are estimates for a 7x20 mm coreless motor; tune motorConstant/maxRotVelocity if you measure thrust.
-->
<sdf version="1.9">
  <model name="pluto">
{base}
{nl.join(rot_xml)}
{nl.join(plug_xml)}
    <plugin filename="gz-sim-multicopter-control-system" name="gz::sim::systems::MulticopterVelocityControl">
      <robotNamespace>{NS}</robotNamespace>
      <commandSubTopic>gazebo/command/twist</commandSubTopic>
      <enableSubTopic>enable</enableSubTopic>
      <comLinkName>base_link</comLinkName>
      <velocityGain>{f([vel_gain]*3)}</velocityGain>
      <attitudeGain>{f(att_gain)}</attitudeGain>
      <angularRateGain>{f(rate_gain)}</angularRateGain>
      <maximumLinearAcceleration>2 2 2</maximumLinearAcceleration>
      <rotorConfiguration>
{nl.join(ctl_rotors)}
      </rotorConfiguration>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
"""
open(f"{out}/model.sdf", "w").write(sdf)
open(f"{out}/model.config", "w").write("""<?xml version="1.0"?>
<model>
  <name>pluto</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Drona Aviation Pluto X [Primus V5] nano quadcopter, generated from the official STEP CAD.</description>
</model>
""")
print(f"total mass {Mall*1000:.1f} g, body {Mb*1000:.1f} g, prop {prop_m*1000:.2f} g each")
print("COM (mm):", np.round(Call * 1000, 1), " I diag:", np.diag(Iall))
print("bbox (mm):", np.round(lo * 1000, 1), np.round(hi * 1000, 1))
print("hover: w =", round(np.sqrt(Mall * 9.81 / 4 / KF)), "rad/s  T/W =", round(4 * KF * WMAX**2 / (Mall * 9.81), 2))
print("gains vel", round(vel_gain, 4), "att", att_gain, "rate", rate_gain)
