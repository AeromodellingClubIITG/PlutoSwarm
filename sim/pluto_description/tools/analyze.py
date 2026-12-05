import sys, pickle, numpy as np
d = pickle.load(open(sys.argv[1], "rb"))
V = d["canopy for draft final 3.12"][0]
print("canopy profile along Y (y_mm: width_mm, top_z_mm):")
for y in np.arange(V[:,1].min(), V[:,1].max(), 0.008):
    s = V[(V[:,1] >= y) & (V[:,1] < y+0.008)]
    if len(s): print(f"  {y*1000:6.1f}: w={1000*(s[:,0].max()-s[:,0].min()):5.1f} top={1000*s[:,2].max():6.1f}")
# Prop handedness: for each blade point, angular position phi around the hub and height z.
# For a blade, the leading edge is higher (it bites into air) on the side it moves toward.
# d(z)/d(phi) across chord > 0  => leading edge at +phi => blade moves +phi (CCW seen from above).
for nm, (V, F, c, vol) in d.items():
    if "propeller" not in nm: continue
    ctr = (V.max(0) + V.min(0)) / 2
    p = V - ctr; r = np.hypot(p[:,0], p[:,1])
    m = (r > 0.010) & (r < 0.016)          # mid-span band
    phi = np.arctan2(p[m,1], p[m,0]); z = p[m,2]
    # unwrap per blade: rotate so blade direction ~0
    s = 0
    for b in range(2):
        ang = np.angle(np.exp(1j*phi).mean()) if b == 0 else None
    # use local fit: z vs tangential coordinate t = -sin(phi)*x + cos(phi)*y relative to blade axis
    xb, yb = p[m,0], p[m,1]
    # blade axis per point = radial unit; tangential coordinate along CCW direction relative to mean angle of its blade
    A = np.angle(np.exp(2j*phi).mean())/2   # blade axis (2-fold symmetric)
    dphi = np.angle(np.exp(1j*(phi - A)))
    dphi = np.where(np.abs(dphi) > np.pi/2, np.angle(np.exp(1j*(dphi - np.pi))), dphi)
    slope = np.polyfit(dphi, z, 1)[0]
    print(f"{nm[:40]:40s} hub=({ctr[0]*1000:6.1f},{ctr[1]*1000:6.1f},{ctr[2]*1000:5.1f})mm  dz/dphi={slope*1000:+.2f}  -> spins {'CCW' if slope>0 else 'CW'} (from above)")
