"""3D orbits (circles around the site facing its centre) and the Google Earth camera view."""
import os, sys, re, csv, math, zipfile, tempfile
import xml.etree.ElementTree as ET
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
from dronemapper_core import *                                   # noqa
from dronemapper_core import exporters, editing
from dronemapper_core.footprints import photo_positions_pitch
from pyproj import Transformer
t = Transformer.from_crs(32750, 4326, always_xy=True)
to84 = lambda x, y: t.transform(x, y)
x0, y0 = 381000, 6426000
blk = [[(x0, y0), (x0 + 120, y0), (x0 + 120, y0 + 80), (x0, y0 + 80)]]
cx, cy = x0 + 60, y0 + 40
out = tempfile.mkdtemp()
K = "{http://www.opengis.net/kml/2.2}"
d = get_drone("DJI Matrice 4E")
P3 = dict(gsd_cm=1.5, oblique=True, orbit=True, orbit_rings=3, orbit_photos=24)
m = plan_mission(MissionParams(**P3), d, Conditions(), blk, (x0 - 30, y0 - 30))
orb = [p for p in m.passes if p["label"].startswith("orbit")]
print("orbits:", [(p["label"], round(p["height_m"]), round(p["radius_m"]), round(p["pitch_deg"])) for p in orb])
assert len(orb) == 3
hs = [p["height_m"] for p in orb]
assert hs == sorted(hs, reverse=True) and abs(hs[0] - m.height_m) < 0.1 and abs(hs[-1] - m.height_m / 2) < 0.1
assert orb[0]["pitch_deg"] < orb[1]["pitch_deg"] < orb[2]["pitch_deg"]          # lower = more sideways
site_r = math.hypot(60, 40)
assert orb[0]["radius_m"] > site_r
for p in orb:                                                                   # camera aims at the centre
    assert abs(math.degrees(math.atan2(p["height_m"], p["radius_m"])) + p["pitch_deg"]) < 0.5

# orbit waypoints: on the circle at their height, facing the centre; one waypoint per vertex
ow = [w for f in m.flights for w in f.waypoints if w.poi is not None]
assert ow and all(abs(math.hypot(w.x - cx, w.y - cy) - orb[0]["radius_m"]) < 0.5 for w in ow)
assert {round(w.alt, 1) for w in ow} == {round(h, 1) for h in hs}
assert len(ow) == 3 * 25, len(ow)
# photos on the orbits face the centre, at the circle heights
pos = [p for p in photo_positions_pitch(m) if any(abs(p[6] - o["pitch_deg"]) < 0.01 for o in orb)]
assert len(pos) == 3 * 24, len(pos)
for fi, x, y, hd, alt, zr, pt in pos:
    want = math.atan2(cx - x, cy - y)
    assert abs((hd - want + math.pi) % (2 * math.pi) - math.pi) < 1e-6
assert sorted({round(p[4], 1) for p in pos}) == sorted(round(h, 1) for h in hs)

# DJI: smooth turns to face the centre on orbit points, follow the route elsewhere
files = exporters.export(m, "dji_kmz", os.path.join(out, "o.kmz"), to84)
for f in files:
    assert not exporters.check_dji_kmz(f), exporters.check_dji_kmz(f)
z = zipfile.ZipFile(files[0])
wl, tk = z.read("wpmz/waylines.wpml").decode(), z.read("wpmz/template.kml").decode()
modes = re.findall(r"waypointHeadingMode>(\w+)<", wl)
assert modes.count("smoothTransition") == len(ow) and "followWayline" in modes
assert tk.count("<wpml:useGlobalHeadingParam>0<") == len(ow) and tk.count("smoothTransition") == len(ow)
# first orbit point is north of the centre -> faces south (180 / -180)
ang = [float(a) for a in re.findall(r"<wpml:waypointHeadingAngle>([-\d.]+)<", wl)]
assert any(abs(abs(a) - 180.0) < 0.5 for a in ang)
print("DJI: %d orbit points turn to face the centre" % modes.count("smoothTransition"))

# MAVLink: ROI at the centre for the orbits, cleared afterwards
items = exporters.mavlink_items(m, to84, 0)
roi = [it for it in items if it[0] == exporters.MAV_CMD_DO_SET_ROI_LOCATION]
clr = [i for i, it in enumerate(items) if it[0] == exporters.MAV_CMD_DO_SET_ROI_NONE]
clon, clat = to84(cx, cy)
assert roi and all(abs(it[6] - clat) < 1e-7 and abs(it[7] - clon) < 1e-7 for it in roi) and clr
# Litchi: heading per row + POI; CSV: heading column
lf = exporters.write_litchi_csv(m, os.path.join(out, "l.csv"), to84, None)
rows = [r for fn in lf for r in csv.DictReader(open(fn))]
poi_rows = [r for r in rows if r["poi_latitude"] not in ("0", "0.0")]
assert poi_rows and len({r["heading(deg)"] for r in poi_rows}) > 10
cf = os.path.join(out, "w.csv"); exporters.write_csv(m, cf, to84)
assert sum(1 for r in csv.DictReader(open(cf)) if r["heading_deg"]) == len(ow)

# written into a DJI Fly / Pilot 2 file: headings kept
tpl = os.path.join(out, "tpl.kmz")
exporters.write_dji_kmz(plan_mission(MissionParams(gsd_cm=1.5), d, Conditions(), blk, (x0 - 30, y0 - 30)), tpl, to84, 0)
dst = os.path.join(out, "into.kmz"); exporters.write_dji_kmz(m, dst, to84, 0, template=tpl)
assert not exporters.check_dji_kmz(dst)
assert zipfile.ZipFile(dst).read("wpmz/waylines.wpml").decode().count("smoothTransition") == len(ow)

# editing: an inserted orbit point keeps facing the centre
rows = editing.waypoint_rows(m)
k = next(i for i, r in enumerate(rows) if r["kind"] == "line_mid" and r["gimbal"] == orb[1]["pitch_deg"])
editing.insert_after(rows, k)
editing.apply_edits(m, rows)
assert any(w.kind == "added" and w.poi is not None for f in m.flights for w in f.waypoints)

# Google Earth: photos at their flying height, arrow heading, KML camera, view lines to the ground
m = plan_mission(MissionParams(**P3), d, Conditions(), blk, (x0 - 30, y0 - 30))
ge = os.path.join(out, "ge.kmz"); exporters.export(m, "google_earth", ge, to84)
root = ET.fromstring(zipfile.ZipFile(ge).read("doc.kml"))
photos = [p for p in root.iter(K + "Placemark") if (p.findtext(K + "styleUrl") or "").startswith("#p")]
allpos = photo_positions_pitch(m)
assert len(photos) == len(allpos)
for p, q in zip(photos, allpos):
    zc = float(p.find(K + "Point/" + K + "coordinates").text.split(",")[2])
    assert abs(zc - q[4]) < 0.01                                      # z = flying height
    assert p.find(K + "Point/" + K + "altitudeMode").text == "relativeToGround"
    cam = p.find(K + "Camera")
    assert abs(float(cam.findtext(K + "tilt")) - (90 + q[6])) < 0.1
    assert abs(float(cam.findtext(K + "heading")) - math.degrees(q[3]) % 360) < 0.1
    assert abs(float(p.find(K + "Style/" + K + "IconStyle/" + K + "heading").text) - math.degrees(q[3]) % 360) < 0.1
views = [p for p in root.iter(K + "Placemark") if (p.findtext(K + "styleUrl") or "").startswith("#v")
         and p.find(K + "LineString") is not None]
assert len(views) == len(allpos)
# an orbit photo's view line ends at the site centre on the ground
oi = next(i for i, q in enumerate(allpos) if q[6] == orb[0]["pitch_deg"])
c = views[oi].find(".//" + K + "coordinates").text.split()
lo, la, gz = map(float, c[1].split(","))
gx, gy = Transformer.from_crs(4326, 32750, always_xy=True).transform(lo, la)
assert math.hypot(gx - cx, gy - cy) < 1.0 and gz == 0.0
print("Google Earth: %d photos at flying height with camera heading/tilt and view lines" % len(photos))

# with a DEM: absolute heights = launch-station ground + height above it
dem = lambda x, y: 100.0 + 0.05 * (x - x0)
md = plan_mission(MissionParams(gsd_cm=1.5, orbit=True, orbit_rings=2), d, Conditions(), blk, (x0 - 30, y0 - 30),
                  ground_elevation=dem)
ge2 = os.path.join(out, "ge_dem.kmz"); exporters.export(md, "google_earth", ge2, to84)
r2 = ET.fromstring(zipfile.ZipFile(ge2).read("doc.kml"))
p0 = next(p for p in r2.iter(K + "Placemark") if (p.findtext(K + "styleUrl") or "").startswith("#p"))
q0 = photo_positions_pitch(md)[0]
assert p0.find(K + "Point/" + K + "altitudeMode").text == "absolute"
assert abs(float(p0.find(K + "Point/" + K + "coordinates").text.split(",")[2]) - (md.flights[0].z_ref + q0[4])) < 0.01
print("orbits OK")
