"""3D capture: nadir grid + crosshatch + oblique passes in one mission, camera pitch in every export."""
import os, sys, re, csv, math, zipfile, tempfile
from collections import Counter
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
from dronemapper_core import *                                   # noqa
from dronemapper_core import exporters, editing
from pyproj import Transformer
t = Transformer.from_crs(32750, 4326, always_xy=True)
to84 = lambda x, y: t.transform(x, y)
x0, y0 = 381000, 6426000
blk = [[(x0, y0), (x0 + 300, y0), (x0 + 300, y0 + 200), (x0, y0 + 200)]]
out = tempfile.mkdtemp()
d = get_drone("DJI Matrice 4E")

# plain missions are unchanged: no camera changes anywhere
m0 = plan_mission(MissionParams(gsd_cm=1.5, crosshatch=True), d, Conditions(), blk, (x0 - 30, y0 - 30))
assert all(w.gimbal is None for f in m0.flights for w in f.waypoints) and not m0.passes
assert "3D capture" not in m0.report()

P3 = dict(gsd_cm=1.5, crosshatch=True, oblique=True, oblique_pitch_deg=-45, heading_mode="manual", heading_deg=0)
m = plan_mission(MissionParams(**P3), d, Conditions(), blk, (x0 - 30, y0 - 30))
print("passes:", [(p["label"], round(p["heading_deg"]), p["pitch_deg"], p["segments"]) for p in m.passes])
assert [p["label"] for p in m.passes] == ["nadir", "nadir crosshatch", "oblique", "oblique crosshatch"]
assert all(p["segments"] > 0 for p in m.passes)
assert "3D capture" in m.report()

# passes flown in order (all nadir, then all oblique) and every survey point has its pitch
seq = [w.gimbal for f in m.flights for w in f.waypoints if w.kind.startswith("line")]
assert set(seq) == {-90.0, -45.0} and seq.index(-45.0) > 0 and -90.0 not in seq[seq.index(-45.0):]
# oblique lines run past the boundary by about the flying height (camera looks ahead at -45)
ys = [w.y for f in m.flights for w in f.waypoints if w.gimbal == -45.0 and w.kind.startswith("line")]
yn = [w.y for f in m.flights for w in f.waypoints if w.gimbal == -90.0 and w.kind.startswith("line")]
ext = (max(ys) - max(yn))
print("oblique run-out beyond nadir lines: %.1f m (height %.1f m)" % (ext, m.height_m))
assert abs(ext - m.height_m) < 2.0

# photos: nadir and oblique, oblique footprints are ahead of the aircraft
fps = m.photo_footprints()
cnt = Counter(round(f["pitch_deg"]) for f in fps)
print("photos by camera angle:", dict(cnt))
assert cnt[-90] > 0 and cnt[-45] > 0
ob = next(f for f in fps if f["pitch_deg"] == -45)
cx = sum(p[0] for p in ob["ring"][:4]) / 4; cy = sum(p[1] for p in ob["ring"][:4]) / 4
ahead = (cx - ob["x"]) * math.sin(math.radians(ob["heading_deg"])) + (cy - ob["y"]) * math.cos(math.radians(ob["heading_deg"]))
print("oblique footprint centre %.0f m ahead (height %.0f m), GSD %.2f cm" % (ahead, ob["agl_m"], ob["gsd_cm"]))
assert 0.6 * ob["agl_m"] < ahead < 2.0 * ob["agl_m"] and ob["gsd_cm"] > m.gsd_cm
cov_nadir = plan_mission(MissionParams(gsd_cm=1.5, crosshatch=True, heading_mode="manual", heading_deg=0), d,
                         Conditions(), blk, (x0 - 30, y0 - 30)).coverage["area_m2"]
assert abs(m.coverage["area_m2"] - cov_nadir) / cov_nadir < 0.05, "coverage is the nadir footprint"

# DJI: gimbal turns at the start of the oblique pass, per-point angles in both files
files = exporters.export(m, "dji_kmz", os.path.join(out, "m4e.kmz"), to84)
rot = []
for f in files:
    assert not exporters.check_dji_kmz(f), exporters.check_dji_kmz(f)
    z = zipfile.ZipFile(f)
    tk, wl = z.read("wpmz/template.kml").decode(), z.read("wpmz/waylines.wpml").decode()
    rot += re.findall(r"gimbalPitchRotateAngle>([-\d.]+)<", wl)
    assert re.findall(r"gimbalPitchRotateAngle>([-\d.]+)<", tk) == re.findall(r"gimbalPitchRotateAngle>([-\d.]+)<", wl)
    tpa = [float(v) for v in re.findall(r"<wpml:gimbalPitchAngle>([-\d.]+)<", tk)]
    wpa = [float(v) for v in re.findall(r"<wpml:waypointGimbalPitchAngle>([-\d.]+)<", wl)]
    assert tpa == wpa and set(tpa) <= {-90.0, -45.0}
print("DJI gimbal rotations:", rot)
assert "-90.0" in rot and "-45.0" in rot

# MAVLink: a mount command for each change of angle
items = exporters.mavlink_items(m, to84, 0)
mounts = [it[2] for it in items if it[0] == exporters.MAV_CMD_DO_MOUNT_CONTROL]
print("MAVLink mount pitches (flight 1):", mounts)
assert mounts[0] == -90.0 and (len(m.flights) > 1 or -45.0 in mounts)

# Litchi and CSV carry the angle per waypoint
lf = exporters.write_litchi_csv(m, os.path.join(out, "l.csv"), to84, None)
pit = {r["gimbalpitchangle"] for fn in lf for r in csv.DictReader(open(fn))}
cf = os.path.join(out, "w.csv"); exporters.write_csv(m, cf, to84)
cp = {r["camera_pitch_deg"] for r in csv.DictReader(open(cf))}
assert {"-90.0", "-45.0"} <= pit and {"-90", "-45"} <= cp, (pit, cp)

# multi-station + stop & shoot: still pass by pass, angles kept on every photo point
m2 = plan_mission(MissionParams(photo_trigger="stop", **P3), d, Conditions(), blk, (x0 - 30, y0 - 30),
                  stations=[(x0 + 330, y0 + 230)])
f2 = exporters.export(m2, "dji_kmz", os.path.join(out, "stop.kmz"), to84)
assert all(not exporters.check_dji_kmz(f) for f in f2)
body = exporters.stop_points(m2, exporters._flight_wps(m2, 0)[1:])
assert any(w.shoot and w.gimbal == -45.0 for f in range(len(m2.flights))
           for w in exporters.stop_points(m2, exporters._flight_wps(m2, f)[1:])) or len(m2.flights) == 1
print("stations:", len(m2.stations), "flights:", len(m2.flights))

# DJI Fly / Pilot 2 pattern keeps per-point angles
tpl = os.path.join(out, "tpl.kmz")
exporters.write_dji_kmz(m0, tpl, to84, 0)
dst = os.path.join(out, "into_tpl.kmz")
exporters.write_dji_kmz(m, dst, to84, 0, template=tpl)
wl = zipfile.ZipFile(dst).read("wpmz/waylines.wpml").decode()
assert not exporters.check_dji_kmz(dst) and {"-90.0", "-45.0"} <= set(re.findall(r"waypointGimbalPitchAngle>([-\d.]+)<", wl))

# editing keeps the angles; new points take the angle of the point before
rows = editing.waypoint_rows(m)
k = next(i for i, r in enumerate(rows) if r["gimbal"] == -45.0 and r["kind"] == "line_start")
editing.insert_after(rows, k)
res = editing.apply_edits(m, rows)
assert any(w.kind == "added" and w.gimbal == -45.0 for f in m.flights for w in f.waypoints), res.changes

# Google Earth shows the angle per photo
ge = os.path.join(out, "ge.kmz"); exporters.export(m, "google_earth", ge, to84)
assert "camera -45 deg" in zipfile.ZipFile(ge).read("doc.kml").decode()
print("3D capture OK")
