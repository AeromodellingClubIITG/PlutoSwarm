import sys, glob, os, trimesh, numpy as np, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import xml.etree.ElementTree as ET
m = sys.argv[1]; root = ET.parse(f"{m}/model.sdf").getroot()
hubs = {l.get("name"): np.array([float(x) for x in l.find("pose").text.split()[:3]]) for l in root.iter("link") if l.get("name").startswith("rotor")}
col = {"dark": (0.25,0.25,0.25), "white": (0.9,0.9,0.9), "silver": (0.7,0.7,0.75), "red": (0.8,0.1,0.05)}
fig = plt.figure(figsize=(14, 7))
for k, (e, a, t) in enumerate([(90, -90, "Top: +X (front) right, +Y (left) up"), (20, -130, "Iso")]):
    ax = fig.add_subplot(1, 2, k+1, projection="3d")
    for f in glob.glob(f"{m}/meshes/*.stl"):
        n = os.path.basename(f)[:-4]; tm = trimesh.load(f)
        V = tm.vertices.copy(); c = (0.1, 0.3, 0.9)
        if n.startswith("prop"): V += hubs["rotor_" + n.split("_")[1]]
        else: c = col[n.split("_")[1]]
        ax.add_collection3d(Poly3DCollection(V[tm.faces], facecolor=c, edgecolor="none"))
    for nm, h in hubs.items(): ax.text(*(h + [0, 0, 0.012]), nm, color="m", fontsize=10)
    ax.quiver(0, 0, 0.06, 0.08, 0, 0, color="g"); ax.text(0.085, 0, 0.06, "FRONT +X", color="g")
    ax.set_xlim(-.09, .09); ax.set_ylim(-.09, .09); ax.set_zlim(-0.04, 0.14); ax.set_box_aspect((1, 1, 1)); ax.view_init(e, a); ax.set_title(t)
plt.tight_layout(); plt.savefig(sys.argv[2], dpi=85)
