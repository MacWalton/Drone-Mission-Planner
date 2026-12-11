"""ArcGIS Pro: plan, edit the _waypoints output, run again with it as 'Edited waypoints'."""
import os, re, zipfile, tempfile
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_arcgis.py")).read().split('print("\\n== Area (drawn')[0])

gdb = tempfile.mkdtemp(); out = tempfile.mkdtemp()
base = dict(in_features="boundary", takeoff="tk", out_gdb=gdb, gsd=2.0, aircraft="DJI Matrice 350 RTK + P1")
d = run(T.AreaMission(), **base)
wfc = d["out_waypoints"].value
rows = arcpy.FCS[wfc]["rows"]; sr = arcpy.FCS[wfc]["sr"]
print("plan:", len(rows), "waypoints ->", os.path.basename(wfc))
assert [m for l, m in arcpy.MSGS if "Edited waypoints" in m], "tells the user how to edit"

def as_input(name, rows, change=None):
    geoms, attrs = [], []
    for r in rows:
        (x, y), fl, seq, kind, alt, spd, ph, wp, pid = r[:9]
        a = dict(flight=fl, seq=seq, kind=kind, alt_m=alt, speed_ms=spd, photo_m=ph, wp=wp, plan_id=pid)
        if change:
            x, y, a = change(x, y, a)
            if a is None:
                continue
        geoms.append(arcpy.PointGeometry(arcpy.Point(x, y), sr)); attrs.append(a)
    arcpy.INPUTS[name] = {"shapeType": "Point", "sr": sr, "geoms": geoms, "attrs": attrs}

# user edits in ArcGIS Pro: +15 m on survey points of flight 1, delete one point, move another
def edit(x, y, a):
    if a["flight"] == 1 and a["kind"].startswith("line"):
        a["alt_m"] += 15
    if a["flight"] == 1 and a["seq"] == 3:
        return x, y, None
    if a["flight"] == 1 and a["seq"] == 5:
        x += 20
    return x, y, a
as_input("edited", rows, edit)
d2 = run(T.AreaMission(), edited_waypoints="edited", export_folder=out,
         formats=[T.exporters.FORMATS["dji_kmz"][0], T.exporters.FORMATS["brief"][0]], **base)
msgs = [m for l, m in arcpy.MSGS if m.startswith("Edited")]
print("messages:", msgs)
assert msgs and "_edited" in d2["out_waypoints"].value
kmz = sorted(f for f in os.listdir(out) if f.endswith(".kmz"))
assert kmz and all("_edited" in f for f in kmz), kmz
wl = zipfile.ZipFile(os.path.join(out, kmz[0])).read("wpmz/waylines.wpml").decode()
eh = [float(v) for v in re.findall(r"<wpml:executeHeight>([\d.-]+)<", wl)]
planned = max(r[4] for r in rows if r[1] == 1 and r[3].startswith("line"))
assert max(eh) >= planned + 14.9, (max(eh), planned)
assert not T.exporters.check_dji_kmz(os.path.join(out, kmz[0]))
html = [f for f in os.listdir(out) if f.endswith(".html")][0]
assert "Edited after planning" in open(os.path.join(out, html), encoding="utf-8").read()
print("exported:", kmz, "| max height %.1f (planned %.1f)" % (max(eh), planned))

# edits never land on a different plan
try:
    run(T.AreaMission(), edited_waypoints="edited", **dict(base, gsd=2.4))
    raise AssertionError("expected a plan mismatch error")
except arcpy.ExecuteError as e:
    print("changed settings ->", str(e)[:70], "...")
# the edited result can't be fed back in
as_input("again", arcpy.FCS[d2["out_waypoints"].value]["rows"])
try:
    run(T.AreaMission(), edited_waypoints="again", **base)
    raise AssertionError("expected an error for an edited result")
except arcpy.ExecuteError as e:
    print("edited result as input ->", str(e)[:70], "...")
# DJI Fly aircraft without a template: a clear error instead of a broken file
try:
    run(T.AreaMission(), export_folder=out, formats=[T.exporters.FORMATS["dji_kmz"][0]],
        **dict(base, aircraft="DJI Mini 5 Pro"))
    raise AssertionError("expected DJI template error")
except arcpy.ExecuteError as e:
    print("Mini 5 Pro without template ->", str(e)[:60], "...")
# 3D capture: nadir crosshatch + oblique passes
d3 = run(T.AreaMission(), crosshatch=True, oblique=True, oblique_pitch=-40.0, **dict(base, gsd=2.5))
rows3 = arcpy.FCS[d3["out_waypoints"].value]["rows"]
angles = sorted({r[-1] for r in rows3})
assert angles == [-90, -40], angles
assert [m for l, m in arcpy.MSGS if m.startswith("3D capture")]
print("3D capture in ArcGIS: camera angles", angles)
d4 = run(T.AreaMission(), oblique=True, orbit=True, orbit_rings=3, orbit_photos=24, **dict(base, gsd=2.5))
msg = " ".join(m for l, m in arcpy.MSGS if m.startswith("3D capture"))
assert msg.count("circle") == 3, msg
print("orbits in ArcGIS:", len(sorted({r[-1] for r in arcpy.FCS[d4["out_waypoints"].value]["rows"]})), "camera angles")
print("\nArcGIS edit round trip OK")
