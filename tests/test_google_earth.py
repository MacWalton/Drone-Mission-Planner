"""Google Earth export: flights, every photo position and footprint, for viewing the mission."""
import os, sys, zipfile, tempfile
import xml.etree.ElementTree as ET
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
from dronemapper_core import *                      # noqa
from dronemapper_core import exporters, editing
from pyproj import Transformer
t = Transformer.from_crs(32750, 4326, always_xy=True)
to84 = lambda x, y: t.transform(x, y)
x0, y0 = 381000, 6426000
blk = [[(x0, y0), (x0 + 700, y0), (x0 + 700, y0 + 500), (x0, y0 + 500)]]
K = "{http://www.opengis.net/kml/2.2}"
out = tempfile.mkdtemp()


def load(f):
    z = zipfile.ZipFile(f)
    assert z.namelist() == ["doc.kml"], z.namelist()
    return ET.fromstring(z.read("doc.kml"))


for name, trig in (("DJI Matrice 350 RTK + P1", "distance"), ("DJI Mini 5 Pro", "timed"), ("DJI Mini 5 Pro", "stop")):
    m = plan_mission(MissionParams(gsd_cm=1.5, photo_trigger=trig), get_drone(name), Conditions(), blk, (x0 - 30, y0 - 30))
    files = exporters.export(m, "google_earth", os.path.join(out, "ge_%s.kmz" % trig), to84)
    assert len(files) == 1 and files[0].endswith(".kmz")
    root = load(files[0])
    pms = list(root.iter(K + "Placemark"))
    photos = [p for p in pms if (p.findtext(K + "styleUrl") or "").startswith("#p")]
    fps = [p for p in pms if (p.findtext(K + "styleUrl") or "").startswith("#fp")]
    routes = [p for p in pms if (p.findtext(K + "styleUrl") or "").startswith("#f") and p.find(K + "LineString") is not None]
    pos = m.photo_points()
    assert len(photos) == len(pos) == len(fps) > 0, (len(photos), len(pos), len(fps))
    assert len(routes) == len(m.flights)
    # first photo sits where the planner puts it
    lo, la = map(float, photos[0].find(".//" + K + "coordinates").text.split(",")[:2])
    elo, ela = to84(*pos[0])
    assert abs(lo - elo) < 1e-7 and abs(la - ela) < 1e-7
    print("  %-26s %-8s %d flights, %d photo positions, %d footprints" % (name, trig, len(routes), len(photos), len(fps)))

# big jobs: positions always, footprints left out above the limit
m = plan_mission(MissionParams(gsd_cm=1.5), get_drone("DJI Matrice 350 RTK + P1"), Conditions(), blk, (x0 - 30, y0 - 30))
f = os.path.join(out, "big.kmz")
exporters.write_google_earth(m, f, to84, max_footprints=10)
root = load(f)
names = [e.text for e in root.iter(K + "name")]
assert any(n and n.startswith("Photo footprints not included") for n in names)
assert sum(1 for p in root.iter(K + "Placemark") if (p.findtext(K + "styleUrl") or "").startswith("#p")) == len(m.photo_points())

# an edited mission shows the edited flights and photos
rows = [r for r in editing.waypoint_rows(m) if not (r["flight"] == 1 and r["kind"] == "line_start" and r["seq"] > 5)]
editing.apply_edits(m, rows)
f = os.path.join(out, "edited.kmz")
exporters.export(m, "google_earth", f, to84)
n = sum(1 for p in load(f).iter(K + "Placemark") if (p.findtext(K + "styleUrl") or "").startswith("#p"))
assert n == len(m.photo_points())
print("  limit / edited mission OK")
print("google earth OK")
