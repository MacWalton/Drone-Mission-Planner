"""QGIS: review & edit the mission before export (editor dialog, map edits, protection of edits)."""
import os, sys, time, tempfile, zipfile, re
import os as _os; REPO = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))
os.environ["QT_QPA_PLATFORM"] = "offscreen"
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else REPO + "/qgis"); sys.path.insert(0, REPO + "/tests")
from qgis.core import *
app = QgsApplication([], True); app.initQgis()
from qgis.PyQt.QtCore import QSettings as _QS
_QS().remove('dmp')
from fake_iface import FakeIface
iface = FakeIface(); canvas = iface.mapCanvas(); canvas.resize(900, 600)
c3857 = QgsCoordinateReferenceSystem("EPSG:3857"); canvas.setDestinationCrs(c3857)
import drone_mission_planner as pkg
pl = pkg.classFactory(iface); pl.initGui(); pl.toggle(True); d = pl.dock
from qgis.core import QgsPointXY as P
from qgis.PyQt.QtWidgets import QFileDialog, QMessageBox
from drone_mission_planner import layers as L
from dronemapper_core import exporters
QMessageBox.information = staticmethod(lambda *a, **k: None)
ANS = {"q": QMessageBox.StandardButton.Yes}
QMessageBox.question = staticmethod(lambda *a, **k: ANS["q"])
out = tempfile.mkdtemp()
QFileDialog.getSaveFileName = staticmethod(lambda *a, **k: (os.path.join(out, "edited.kmz"), ""))
QFileDialog.getOpenFileName = staticmethod(lambda *a, **k: ("", ""))


def pump(ms=800):
    t = time.time()
    while time.time() - t < ms / 1000:
        app.processEvents()


xf = QgsCoordinateTransform(QgsCoordinateReferenceSystem("EPSG:4326"), c3857, QgsProject.instance())
ll = [(115.735, -32.300), (115.745, -32.300), (115.745, -32.294), (115.735, -32.294)]
pts = [xf.transform(P(*p)) for p in ll]
canvas.setExtent(QgsGeometry.fromPolygonXY([pts]).boundingBox())
d.drone_cb.setCurrentText("DJI Matrice 350 RTK + P1"); pump(300)
d.start_draw(); tool = canvas.mapTool(); tool.points = pts; tool._finish(); pump(1500)
m = d.mission
assert m is not None, d.report.toPlainText()
print("planned:", len(m.flights), "flights,", sum(len(f.waypoints) for f in m.flights), "waypoints")
assert d.review_cb.isChecked(), "review before export is on by default"

# ---- Export opens the editor first
d.fmt_cb.setCurrentIndex(d.fmt_cb.findData("dji_kmz"))
d.export(); pump(300)
ed = d._editor
assert ed is not None and ed.isVisible() and "export" in ed.ok_btn.text().lower()
assert not [f for f in os.listdir(out) if f.endswith(".kmz")], "nothing written before the review"
print("editor rows:", ed.tbl.rowCount(), "| summary:", ed.summary.text()[:60])

# bulk: survey heights +10 m on this flight; delete a waypoint; insert one; edit a cell
ed.dh.setValue(10); ed._bulk_height()
ed.tbl.selectRow(4); ed._delete()
ed.tbl.selectRow(2); ed._insert()
it = ed.tbl.item(6, 5); it.setText("6.5")                       # speed of waypoint 6
pump(200)
assert "Changes" in ed.summary.text(), ed.summary.text()
print("preview:", re.sub("<[^>]+>", " ", ed.summary.text())[:160])
planned_max = max(w.alt for w in m.flights[0].waypoints)
ed._apply(); pump(500)
files = sorted(f for f in os.listdir(out) if f.endswith(".kmz"))
print("exported after review:", files)
assert files and m.edits, (files, m.edits)
for f in files:
    assert not exporters.check_dji_kmz(os.path.join(out, f)), exporters.check_dji_kmz(os.path.join(out, f))
wl = zipfile.ZipFile(os.path.join(out, files[0])).read("wpmz/waylines.wpml").decode()
eh = [float(v) for v in re.findall(r"<wpml:executeHeight>([\d.-]+)<", wl)]
assert max(eh) > planned_max + 9.0, (max(eh), planned_max)
assert "6.50" in wl
assert "Edited after planning" in d.report.toPlainText() and "Mission edited" in d.edit_lbl.text()
# the map shows the edited flights
wl_lyr = L.find(L.WAYPOINTS)
assert wl_lyr.featureCount() == sum(len(f.waypoints) for f in m.flights)
print("map layer updated:", wl_lyr.featureCount(), "waypoints; report lists", len(m.edits), "change(s)")

# ---- Live update is paused while the mission is edited
n_ed = len(m.edits)
d.front.setValue(d.front.value() + 2); pump(1500)
assert d.mission is m and len(m.edits) == n_ed, "edits must survive a parameter change"
assert "paused" in d.edit_lbl.text()
print("live update paused:", re.sub("<[^>]+>", "", d.edit_lbl.text())[:70])

# ---- Map edits: move a waypoint of the layer with QGIS editing, the editor picks it up
wl_lyr.startEditing()
ft = [f for f in wl_lyr.getFeatures() if f["flight"] == 1 and f["kind"] == "line_mid" or
      (f["flight"] == 1 and f["seq"] == 3)][0]
g = ft.geometry(); p0 = g.asPoint()
wl_lyr.changeGeometry(ft.id(), QgsGeometry.fromPointXY(P(p0.x() + 25, p0.y())))
wl_lyr.commitChanges()
d.open_editor(); pump(300)
ed = d._editor
assert "moved" in ed.summary.text(), ed.summary.text()
ed._apply(); pump(300)
print("map edit applied:", m.edits[-1])

# ---- Reset to plan
d.open_editor(); pump(200)
ed = d._editor
ed._reset_to_plan(); ed._apply(); pump(300)
assert not m.edits and d.edit_lbl.text() == ""
print("reset to plan OK")

# ---- Plan again asks before discarding edits
d.open_editor(); ed = d._editor; ed.dh.setValue(-5); ed.scope_all.setChecked(True); ed._bulk_height(); ed._apply(); pump(200)
assert m.edits
ANS["q"] = QMessageBox.StandardButton.No
d.plan(quiet=False); pump(300)
assert d.mission is m and m.edits, "No keeps the edits"
ANS["q"] = QMessageBox.StandardButton.Yes
d.plan(quiet=False); pump(800)
assert d.mission is not m and not d.mission.edits
print("plan again: confirmation honoured")

# ---- DJI Fly aircraft without a template: clear message, no file
for f in os.listdir(out):
    os.remove(os.path.join(out, f))
d.review_cb.setChecked(False)
d.drone_cb.setCurrentText("DJI Mini 5 Pro"); pump(1500)
seen = {}
QMessageBox.warning = staticmethod(lambda *a, **k: seen.setdefault("w", a[2]))
d.fmt_cb.setCurrentIndex(d.fmt_cb.findData("dji_kmz"))
d.export(); pump(300)
assert "template" in seen.get("w", "") and not os.listdir(out), seen
print("Mini 5 Pro without template ->", seen["w"][:70], "...")
# ---- 3D capture option
d.review_cb.setChecked(False)
d.drone_cb.setCurrentText("DJI Matrice 4E"); pump(800)
assert not d.oblique_pitch.isEnabled()
d.crosshatch.setChecked(True); d.oblique.setChecked(True); d.oblique_pitch.setValue(-50); pump(1500)
assert d.oblique_pitch.isEnabled() and d.mission.passes and "3D capture" in d.report.toPlainText()
cams = {f["camera_deg"] for f in L.find(L.WAYPOINTS).getFeatures()}
assert {-90.0, -50.0} <= cams, cams
print("3D capture in QGIS:", [p_["label"] for p_ in d.mission.passes], sorted(cams))
assert not d.orbit_box.isEnabled()
d.orbit.setChecked(True); d.orbit_n.setValue(3); d.orbit_ph.setValue(24); pump(1500)
orb = [p_ for p_ in d.mission.passes if p_["label"].startswith("orbit")]
assert d.orbit_box.isEnabled() and len(orb) == 3 and "circle" in d.report.toPlainText()
print("orbits in QGIS:", [(p_["label"], round(p_["height_m"]), round(p_["pitch_deg"])) for p_ in orb])
print("\neditor UI OK")
pl.unload()
