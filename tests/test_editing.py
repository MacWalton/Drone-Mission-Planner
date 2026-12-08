"""DJI WPML structure (DJI's element rules) and editing a mission before export."""
import os
import re
import sys
import tempfile
import zipfile
import xml.etree.ElementTree as ET

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
from dronemapper_core import *                                   # noqa
from dronemapper_core import exporters, editing
from pyproj import Transformer

t = Transformer.from_crs(32750, 4326, always_xy=True)
to84 = lambda x, y: t.transform(x, y)
x0, y0 = 381000, 6426000
blk = [[(x0, y0), (x0 + 600, y0), (x0 + 600, y0 + 450), (x0, y0 + 450)]]
out = tempfile.mkdtemp()
W = "{http://www.dji.com/wpmz/1.0.2}"
K = "{http://www.opengis.net/kml/2.2}"


def placemarks(path, name):
    root = ET.fromstring(zipfile.ZipFile(path).read(name))
    return root.find(K + "Document").find(K + "Folder").findall(K + "Placemark")


print("== DJI WPML structure, every DJI Enterprise profile and photo mode")
tpl = os.path.join(out, "pilot2.kmz")
with zipfile.ZipFile(tpl, "w") as z:
    z.writestr("wpmz/template.kml",
               '<kml xmlns:wpml="http://www.dji.com/wpmz/1.0.6"><wpml:droneEnumValue>103</wpml:droneEnumValue>'
               '<wpml:droneSubEnumValue>0</wpml:droneSubEnumValue><wpml:payloadEnumValue>84</wpml:payloadEnumValue>'
               '<wpml:imageFormat>visable</wpml:imageFormat></kml>')
n = 0
for name in drone_names():
    d = get_drone(name)
    if d.platform != "dji_wpml" or name == "DJI Phantom 4 RTK":
        continue
    for mode in ("distance", "stop"):
        m = plan_mission(MissionParams(gsd_cm=2.5, photo_trigger=mode), d, Conditions(), blk, (x0 - 30, y0 - 30))
        f = os.path.join(out, "%d.kmz" % n)
        n += 1
        exporters.write_dji_kmz(m, f, to84, 0, template=tpl if d.needs_dji_template else None)
        probs = exporters.check_dji_kmz(f)
        assert not probs, (name, mode, probs)
        tp, wl = placemarks(f, "wpmz/template.kml"), placemarks(f, "wpmz/waylines.wpml") if not d.needs_dji_template else None
        tk = zipfile.ZipFile(f).read("wpmz/template.kml").decode()
        wk = zipfile.ZipFile(f).read("wpmz/waylines.wpml").decode()
        # photo actions are in BOTH files (Pilot 2 rebuilds the route from template.kml)
        assert tk.count(">takePhoto<") == wk.count(">takePhoto<") > 0, (name, mode)
        # heights: template uses wpml:height (not executeHeight) and they match the route
        th = re.findall(r"<wpml:height>([\d.-]+)<", tk)
        eh = re.findall(r"<wpml:executeHeight>([\d.-]+)<", wk)
        assert th == eh and len(th) == tk.count("<Placemark>"), name
        assert "executeHeight" not in tk
        # aircraft codes in both files
        assert re.findall(r"droneEnumValue>(\d+)<", tk) == re.findall(r"droneEnumValue>(\d+)<", wk), name
        if d.needs_dji_template:
            assert 'wpmz/1.0.6"' in tk and ">visable<" in tk, "template namespace/lens not copied"
print("  %d files OK (template.kml + waylines.wpml, heights, codes, photo actions)" % n)

# no codes and no template -> clear error instead of a file Pilot 2 refuses
m400 = plan_mission(MissionParams(gsd_cm=2.5), get_drone("DJI Matrice 400 + P1"), Conditions(), blk, (x0 - 30, y0 - 30))
try:
    exporters.write_dji_kmz(m400, os.path.join(out, "x.kmz"), to84, 0)
    raise AssertionError("expected DJIExportError")
except exporters.DJIExportError as e:
    print("  M400 without template ->", str(e)[:70], "...")
assert not os.path.exists(os.path.join(out, "x.kmz"))


print("\n== DJI Fly / Pilot 2 file used as the pattern (replace-a-mission workflow)")
NS6 = "http://www.dji.com/wpmz/1.0.6"
cfg = ('<wpml:missionConfig><wpml:flyToWaylineMode>safely</wpml:flyToWaylineMode><wpml:finishAction>goHome</wpml:finishAction>'
       '<wpml:exitOnRCLost>executeLostAction</wpml:exitOnRCLost><wpml:executeRCLostAction>goBack</wpml:executeRCLostAction>'
       '<wpml:globalTransitionalSpeed>10</wpml:globalTransitionalSpeed><wpml:takeOffRefPoint>-32.0,115.0,10.0</wpml:takeOffRefPoint>'
       '<wpml:droneInfo><wpml:droneEnumValue>101</wpml:droneEnumValue><wpml:droneSubEnumValue>0</wpml:droneSubEnumValue></wpml:droneInfo>'
       '<wpml:payloadInfo><wpml:payloadEnumValue>0</wpml:payloadEnumValue><wpml:payloadPositionIndex>0</wpml:payloadPositionIndex></wpml:payloadInfo>'
       '</wpml:missionConfig>')
pm_t = ('<Placemark><Point><coordinates>115.0,-32.0</coordinates></Point><wpml:index>%d</wpml:index>'
        '<wpml:useGlobalHeight>1</wpml:useGlobalHeight><wpml:useGlobalSpeed>1</wpml:useGlobalSpeed>'
        '<wpml:useGlobalHeadingParam>1</wpml:useGlobalHeadingParam><wpml:useGlobalTurnParam>1</wpml:useGlobalTurnParam>'
        '<wpml:gimbalPitchAngle>0</wpml:gimbalPitchAngle><wpml:appSpecific>7</wpml:appSpecific>'
        '<wpml:actionGroup><wpml:actionGroupId>0</wpml:actionGroupId><wpml:actionGroupStartIndex>0</wpml:actionGroupStartIndex>'
        '<wpml:actionGroupEndIndex>0</wpml:actionGroupEndIndex><wpml:actionGroupMode>sequence</wpml:actionGroupMode>'
        '<wpml:actionTrigger><wpml:actionTriggerType>reachPoint</wpml:actionTriggerType></wpml:actionTrigger></wpml:actionGroup>'
        '</Placemark>')
tk = ('<?xml version="1.0" encoding="UTF-8"?><kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="%s"><Document>'
      '<wpml:author>fly</wpml:author>%s<Folder><wpml:templateType>waypoint</wpml:templateType><wpml:templateId>0</wpml:templateId>'
      '<wpml:waylineCoordinateSysParam><wpml:coordinateMode>WGS84</wpml:coordinateMode><wpml:heightMode>EGM96</wpml:heightMode>'
      '</wpml:waylineCoordinateSysParam><wpml:autoFlightSpeed>5</wpml:autoFlightSpeed><wpml:globalHeight>60</wpml:globalHeight>'
      '<wpml:gimbalPitchMode>usePointSetting</wpml:gimbalPitchMode>%s%s'
      '<wpml:payloadParam><wpml:payloadPositionIndex>0</wpml:payloadPositionIndex><wpml:imageFormat>visable</wpml:imageFormat></wpml:payloadParam>'
      '</Folder></Document></kml>') % (NS6, cfg, pm_t % 0, pm_t % 1)
pm_w = ('<Placemark><Point><coordinates>115.0,-32.0</coordinates></Point><wpml:index>%d</wpml:index>'
        '<wpml:executeHeight>60</wpml:executeHeight><wpml:waypointSpeed>5</wpml:waypointSpeed>'
        '<wpml:waypointHeadingParam><wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode></wpml:waypointHeadingParam>'
        '<wpml:waypointTurnParam><wpml:waypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:waypointTurnMode>'
        '<wpml:waypointTurnDampingDist>0</wpml:waypointTurnDampingDist></wpml:waypointTurnParam>'
        '<wpml:waypointGimbalHeadingParam><wpml:waypointGimbalPitchAngle>0</wpml:waypointGimbalPitchAngle>'
        '<wpml:waypointGimbalYawAngle>0</wpml:waypointGimbalYawAngle></wpml:waypointGimbalHeadingParam></Placemark>')
wl = ('<?xml version="1.0" encoding="UTF-8"?><kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="%s"><Document>%s'
      '<Folder><wpml:templateId>0</wpml:templateId><wpml:executeHeightMode>WGS84</wpml:executeHeightMode>'
      '<wpml:waylineId>0</wpml:waylineId><wpml:distance>10</wpml:distance><wpml:duration>10</wpml:duration>'
      '<wpml:autoFlightSpeed>5</wpml:autoFlightSpeed>%s%s</Folder></Document></kml>') % (NS6, cfg, pm_w % 0, pm_w % 1)
fly = os.path.join(out, "6F3C7D10-0B1B-4E0E-9C5B-123456789ABC.kmz")
with zipfile.ZipFile(fly, "w") as z:
    z.writestr("wpmz/template.kml", tk)
    z.writestr("wpmz/waylines.wpml", wl)
    z.writestr("wpmz/res/thumb.txt", "keep me")
for mode in ("timed", "stop", "distance"):
    mm = plan_mission(MissionParams(gsd_cm=1.5, photo_trigger=mode), get_drone("DJI Mini 5 Pro"), Conditions(),
                      blk, (x0 - 30, y0 - 30))
    try:
        exporters.write_dji_kmz(mm, os.path.join(out, "nofly.kmz"), to84, 0)
        raise AssertionError("Mini 5 Pro without a template must not write a file")
    except exporters.DJIExportError:
        pass
    f = os.path.join(out, "fly_%s.kmz" % mode)
    if mode == "distance":                  # DJI Fly can't shoot by distance: refuse, don't fly blind
        try:
            exporters.write_dji_kmz(mm, f, to84, 0, template=fly)
            raise AssertionError("distance trigger must be refused for DJI Fly")
        except exporters.DJIExportError as e:
            print("  distance -> refused:", str(e)[:60], "...")
        mm.drone = get_drone("DJI Matrice 4E")        # same file as a Pilot 2 pattern
        mm.drone.drone_enum = ""
    exporters.write_dji_kmz(mm, f, to84, 0, template=fly)
    probs = exporters.check_dji_kmz(f)
    assert not probs, (mode, probs)
    z = zipfile.ZipFile(f)
    assert z.read("wpmz/res/thumb.txt") == b"keep me"
    tkn, wln = z.read("wpmz/template.kml").decode(), z.read("wpmz/waylines.wpml").decode()
    body, _, _ = exporters.dji_route(mm, 0)
    assert tkn.count("<Placemark>") == wln.count("<Placemark>") == len(body)
    assert tkn.count("<wpml:appSpecific>") == len(body), "app's own elements must be kept"
    assert ">relativeToStartPoint<" in tkn and ">relativeToStartPoint<" in wln
    assert ">101<" in tkn and 'wpmz/1.0.6"' in tkn and ">visable<" in tkn
    assert "-32.0,115.0,10.0" not in tkn                    # take-off reference updated
    th = re.findall(r"<wpml:height>([\d.-]+)<", tkn)
    eh = re.findall(r"<wpml:executeHeight>([\d.-]+)<", wln)
    assert th == eh and len(th) == len(body)
    photos = tkn.count(">takePhoto<")
    print("  %-8s %3d waypoints, %3d photo actions, codes/namespace/lens copied, app elements kept"
          % (mode, len(body), photos))
    assert (photos > 0) == (mode != "timed")

# ArcGIS "Upload > Replace a mission file": an exported KMZ written into DJI Fly's own file
from dronemapper_core import uploader
import shutil
mm = plan_mission(MissionParams(gsd_cm=1.5, photo_trigger="stop"), get_drone("DJI Mini 5 Pro"), Conditions(),
                  blk, (x0 - 30, y0 - 30))
src = os.path.join(out, "export_stop.kmz")
exporters.write_dji_kmz(mm, src, to84, 0, template=fly)
target = os.path.join(out, "ON_RC2.kmz"); shutil.copy(fly, target)
uploader.replace_dji_mission(src, target, log=lambda *_: None)
assert not exporters.check_dji_kmz(target) and os.path.exists(target + ".bak")
tkn = zipfile.ZipFile(target).read("wpmz/template.kml").decode()
assert tkn.count("<wpml:appSpecific>") == tkn.count("<Placemark>") == len(exporters.dji_route(mm, 0)[0])
assert tkn.count(">takePhoto<") > 0
print("  replace-on-controller: route written into the app's own file (%d waypoints)" % tkn.count("<Placemark>"))

print("\n== editing before export")
d = get_drone("DJI Matrice 350 RTK + P1")
m = plan_mission(MissionParams(gsd_cm=2.0, front_overlap_pct=80, side_overlap_pct=70), d,
                 Conditions(), [[(x0, y0), (x0 + 1400, y0), (x0 + 1400, y0 + 900), (x0, y0 + 900)]],
                 (x0 - 30, y0 - 30))
print("  planned:", "; ".join(editing.summary(m.flights, m)))
assert len(m.flights) >= 2
rows = editing.waypoint_rows(m)

# a round trip with nothing changed changes nothing
r0 = editing.build_flights(m, [dict(r) for r in rows])
assert not r0.changed and not r0.warnings, (r0.changes, r0.warnings)

# 1. raise survey heights on flight 1 by 10 m
editing.offset_heights(rows, 10.0, flights={1})
# 2. move a waypoint of flight 1 by 15 m
f1 = [r for r in rows if r["flight"] == 1]
mid = f1[len(f1) // 2]
mid["x"] += 15.0
# 3. delete one waypoint of flight 2 and insert a new one
f2_idx = [i for i, r in enumerate(rows) if r["flight"] == 2]
del rows[f2_idx[3]]
k = editing.insert_after(rows, f2_idx[5] - 1)
assert rows[k]["wp"] is None and rows[k]["flight"] == 2
# 4. try to delete flight 1's take-off (kept with a warning)
rows = [r for r in rows if not (r["flight"] == 1 and r["kind"] == "takeoff")]

old_alts = [w.alt for w in m.flights[0].waypoints]
res = editing.apply_edits(m, rows)
print("  changes :", res.changes)
print("  warnings:", res.warnings)
assert m.edits and m.planned_flights is not None
new_alts = [w.alt for w in m.flights[0].waypoints]
assert m.flights[0].waypoints[0].kind == "takeoff" and m.flights[0].waypoints[-1].kind == "landing"
assert any("take-off" in w or "takeoff" in w for w in res.warnings)
surv = [(a, b) for a, b, w in zip(old_alts, new_alts, m.flights[0].waypoints) if w.kind in editing.SURVEY_KINDS]
assert all(abs(b - a - 10.0) < 0.06 for a, b in surv), surv[:3]
assert any(w.kind == "added" for w in m.flights[1].waypoints)
assert "Edited after planning" in m.report()

# the edited mission is what gets exported
f = os.path.join(out, "edited.kmz")
files = exporters.export(m, "dji_kmz", f, to84, per_flight=True)
assert not exporters.check_dji_kmz(files[0])
wk = zipfile.ZipFile(files[0]).read("wpmz/waylines.wpml").decode()
eh = [float(v) for v in re.findall(r"<wpml:executeHeight>([\d.-]+)<", wk)]
assert max(eh) >= max(new_alts) - 0.01
exporters.export(m, "qgc_plan", os.path.join(out, "edited.plan"), to84)
exporters.export(m, "litchi_csv", os.path.join(out, "edited.csv"), to84)
exporters.export(m, "brief", os.path.join(out, "edited.html"), to84)
print("  exports from the edited mission OK; DJI max height %.1f m" % max(eh))

# remove a whole flight
rows = [r for r in editing.waypoint_rows(m) if r["flight"] != 2]
n_before = len(m.flights)
editing.apply_edits(m, rows)
assert len(m.flights) == n_before - 1 and [f.index for f in m.flights] == list(range(n_before - 1))
print("  flight removed:", n_before, "->", len(m.flights))

# speeds above the aircraft maximum are flagged; heights above 120 m too
rows = editing.waypoint_rows(m)
editing.set_speed(rows, 30.0, flights={1})
editing.offset_heights(rows, 200.0, flights={1})
res = editing.build_flights(m, rows)
assert any("maximum" in w for w in res.warnings) and any("120 m" in w for w in res.warnings), res.warnings

# reset
assert editing.reset_edits(m) and not m.edits and len(m.flights) == n_before
print("  reset to plan OK")
print("\nediting OK")
