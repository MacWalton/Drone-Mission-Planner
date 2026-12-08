# SPDX-License-Identifier: GPL-2.0-only
"""Mission editor: review and change the planned flights before any file is written."""
from qgis.PyQt.QtCore import Qt, QSettings
from qgis.PyQt.QtGui import QColor, QBrush
from qgis.PyQt.QtWidgets import (
    QDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QLabel, QComboBox, QTableWidget, QTableWidgetItem,
    QPushButton, QDoubleSpinBox, QCheckBox, QDialogButtonBox, QMessageBox, QHeaderView, QGroupBox,
    QAbstractItemView)
from qgis.core import QgsGeometry, QgsPointXY
from qgis.gui import QgsRubberBand, QgsVertexMarker

import dronemapper_core as core
from dronemapper_core import editing
from . import layers as L
from .maptools import PointTool, LINE_T

COLS = ["#", "Type", "X / Easting", "Y / Northing", "Height", "Speed (m/s)", "Photo every (m)"]
C_X, C_Y, C_ALT, C_SPD, C_PHOTO = 2, 3, 4, 5, 6
KIND_LABEL = {"takeoff": "Take-off", "landing": "Landing", "line_start": "Line start", "line_end": "Line end",
              "line_mid": "Line", "resume": "Resume", "transit": "Transit", "photo": "Photo", "added": "Added"}


class MissionEditorDialog(QDialog):
    def __init__(self, dock, then=None, action_label=None):
        super().__init__(dock)
        self.dock = dock
        self.m = dock.mission
        self.then = then
        self.unit = getattr(dock, "_unit", "m")
        self._reset = False
        self._loading = False
        self.setWindowTitle("Edit mission – %s" % (self.m.params.mission_name or "mission"))
        self.setWindowModality(Qt.WindowModality.NonModal)
        self.resize(820, 640)
        self.rows = self._initial_rows()

        lay = QVBoxLayout(self)
        intro = QLabel("Check and change the flights before the files are written. Edit cells directly, "
                       "or select a waypoint and use the buttons. Heights are above the flight's launch "
                       "station. You can also move points of the <i>Waypoints</i> layer on the map with QGIS "
                       "editing tools – save the layer and open this editor again.")
        intro.setWordWrap(True)
        lay.addWidget(intro)

        top = QHBoxLayout()
        top.addWidget(QLabel("Flight"))
        self.flight_cb = QComboBox()
        self.flight_cb.currentIndexChanged.connect(self._show_flight)
        top.addWidget(self.flight_cb, 1)
        self.skip_cb = QCheckBox("Don't fly this flight")
        self.skip_cb.toggled.connect(self._skip_toggled)
        top.addWidget(self.skip_cb)
        lay.addLayout(top)

        self.tbl = QTableWidget(0, len(COLS))
        h = list(COLS)
        h[C_ALT] = "Height (%s)" % ("ft" if self.unit == "ft" else "m")
        self.tbl.setHorizontalHeaderLabels(h)
        self.tbl.verticalHeader().setVisible(False)
        self.tbl.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.tbl.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl.itemChanged.connect(self._cell_changed)
        self.tbl.itemSelectionChanged.connect(self._mark_selected)
        lay.addWidget(self.tbl, 1)

        row = QHBoxLayout()
        for label, fn, tip in (("Insert after", self._insert, "Add a waypoint half-way to the next one"),
                               ("Delete", self._delete, "Delete the selected waypoint(s)"),
                               ("Move up", lambda: self._move(-1), ""), ("Move down", lambda: self._move(1), ""),
                               ("Pick position on map", self._pick, "Click the map to move the selected waypoint")):
            b = QPushButton(label)
            b.setToolTip(tip)
            b.clicked.connect(fn)
            row.addWidget(b)
        lay.addLayout(row)

        g = QGroupBox("Change several waypoints at once")
        gl = QGridLayout(g)
        self.scope_all = QCheckBox("All flights (otherwise this flight)")
        self.dh = QDoubleSpinBox(); self.dh.setRange(-500, 500); self.dh.setDecimals(1)
        self.dh.setSuffix(" ft" if self.unit == "ft" else " m")
        self.v = QDoubleSpinBox(); self.v.setRange(0.5, 30); self.v.setDecimals(1); self.v.setSuffix(" m/s")
        self.v.setValue(round(self.m.speed_ms, 1))
        self.ph = QDoubleSpinBox(); self.ph.setRange(0.5, 500); self.ph.setDecimals(1); self.ph.setSuffix(" m")
        self.ph.setValue(round(self.m.trigger_m, 1))
        bh = QPushButton("Raise / lower survey heights by"); bh.clicked.connect(self._bulk_height)
        bv = QPushButton("Set survey speed"); bv.clicked.connect(self._bulk_speed)
        bp = QPushButton("Set photo spacing"); bp.clicked.connect(self._bulk_photo)
        gl.addWidget(bh, 0, 0); gl.addWidget(self.dh, 0, 1)
        gl.addWidget(bv, 1, 0); gl.addWidget(self.v, 1, 1)
        gl.addWidget(bp, 2, 0); gl.addWidget(self.ph, 2, 1)
        gl.addWidget(self.scope_all, 0, 2)
        lay.addWidget(g)

        self.summary = QLabel()
        self.summary.setWordWrap(True)
        self.summary.setTextFormat(Qt.TextFormat.RichText)
        lay.addWidget(self.summary)

        bb = QDialogButtonBox()
        self.reset_btn = bb.addButton("Reset to plan", QDialogButtonBox.ButtonRole.ResetRole)
        self.reset_btn.clicked.connect(self._reset_to_plan)
        bb.addButton(QDialogButtonBox.StandardButton.Cancel)
        self.ok_btn = bb.addButton(action_label or "Apply", QDialogButtonBox.ButtonRole.AcceptRole)
        bb.rejected.connect(self.reject)
        self.ok_btn.clicked.connect(self._apply)
        lay.addWidget(bb)

        self.band = QgsRubberBand(dock.canvas, LINE_T)
        self.band.setColor(QColor(255, 0, 200, 220))
        self.band.setWidth(3)
        self.marker = QgsVertexMarker(dock.canvas)
        self.marker.setColor(QColor(255, 0, 200))
        self.marker.setIconSize(14)
        self.marker.setPenWidth(3)
        self.marker.setIconType(QgsVertexMarker.IconType.ICON_CIRCLE if hasattr(QgsVertexMarker, "IconType")
                                else QgsVertexMarker.ICON_CIRCLE)
        self.marker.hide()
        self._fill_flights()
        self._refresh_summary()

    # ------------------------------------------------------------ data
    def _initial_rows(self):
        lyr = L.find(L.WAYPOINTS)
        if lyr is not None and lyr.isEditable() and lyr.isModified():
            ans = QMessageBox.question(self.dock, "Edit mission",
                                       "The Waypoints layer has unsaved map edits. Save them and use them?")
            if ans == QMessageBox.StandardButton.Yes:
                lyr.commitChanges()
            else:
                lyr.rollBack()
        rows = self.dock.waypoint_rows_from_layer()
        if rows:
            try:
                if editing.build_flights(self.m, rows).changed:
                    self.dock.msg("Using your map edits of the Waypoints layer.")
                    return rows
            except ValueError:
                pass
        return editing.waypoint_rows(self.m)

    def _flight_rows(self, fl):
        return [r for r in self.rows if r["flight"] == fl]

    def _fill_flights(self):
        cur = self.flight_cb.currentData()
        self._loading = True
        self.flight_cb.clear()
        for f in self.m.flights:
            fl = f.index + 1
            n = len(self._flight_rows(fl))
            self.flight_cb.addItem("Flight %d  –  %d waypoints%s" % (fl, n, "" if n else "  (not flown)"), fl)
        self._loading = False
        if cur is not None and self.flight_cb.findData(cur) >= 0:
            self.flight_cb.setCurrentIndex(self.flight_cb.findData(cur))
        self._show_flight()

    def _show_flight(self, *_):
        if self._loading:
            return
        fl = self.flight_cb.currentData()
        if fl is None:
            return
        self._loading = True
        rows = self._flight_rows(fl)
        self.skip_cb.setChecked(not rows and getattr(self, "_skipped", {}).get(fl) is not None)
        self.tbl.setRowCount(len(rows))
        fu = core.units.from_m
        for i, r in enumerate(rows):
            vals = [str(i), KIND_LABEL.get(r.get("kind"), r.get("kind") or "Added"),
                    "%.2f" % r["x"], "%.2f" % r["y"], "%.1f" % fu(float(r["alt"]), self.unit),
                    "%.1f" % float(r["speed"]), "%.1f" % float(r.get("photo_m") or 0)]
            for c, v in enumerate(vals):
                it = QTableWidgetItem(v)
                if c < 2 or (r.get("kind") in ("takeoff", "landing") and c in (C_X, C_Y)) or \
                        (r.get("kind") == "takeoff" and c == C_ALT):
                    it.setFlags(it.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    it.setForeground(QBrush(QColor(120, 120, 120)))
                if r.get("wp") is None:
                    it.setBackground(QBrush(QColor(255, 240, 200)))
                self.tbl.setItem(i, c, it)
        self._loading = False
        self._draw_route()

    def _cell_changed(self, it):
        if self._loading:
            return
        rows = self._flight_rows(self.flight_cb.currentData())
        r = rows[it.row()]
        try:
            v = float(it.text().replace(",", "."))
        except ValueError:
            self._show_flight()
            return
        key = {C_X: "x", C_Y: "y", C_ALT: "alt", C_SPD: "speed", C_PHOTO: "photo_m"}.get(it.column())
        if key == "alt":
            v = round(core.units.to_m(v, self.unit), 2)
        if key:
            r[key] = v
        self._draw_route()
        self._refresh_summary()

    # ------------------------------------------------------------ actions
    def _selected(self):
        return sorted({i.row() for i in self.tbl.selectedIndexes()})

    def _abs_index(self, local):
        fl = self.flight_cb.currentData()
        idx = [k for k, r in enumerate(self.rows) if r["flight"] == fl]
        return idx[local] if 0 <= local < len(idx) else None

    def _changed(self, select=None):
        editing.renumber(self.rows)
        self._fill_flights()
        if select is not None:
            self.tbl.selectRow(select)
        self._refresh_summary()

    def _insert(self):
        sel = self._selected()
        if not sel:
            return
        k = self._abs_index(sel[-1])
        if self.rows[k].get("kind") == "landing":
            QMessageBox.information(self, "Insert", "Insert new waypoints before the landing point.")
            return
        editing.insert_after(self.rows, k)
        self._changed(sel[-1] + 1)

    def _delete(self):
        sel = self._selected()
        ks = [self._abs_index(i) for i in sel]
        keep = [k for k in ks if self.rows[k].get("kind") in ("takeoff", "landing")]
        if keep:
            QMessageBox.information(self, "Delete", "The take-off and landing points stay – move the launch "
                                                    "station on the map and plan again to change them.")
        for k in sorted(set(ks) - set(keep), reverse=True):
            del self.rows[k]
        self._changed(min(sel) if sel else None)

    def _move(self, step):
        sel = self._selected()
        if len(sel) != 1:
            return
        a = self._abs_index(sel[0])
        b = self._abs_index(sel[0] + step)
        if b is None or {self.rows[a].get("kind"), self.rows[b].get("kind")} & {"takeoff", "landing"}:
            return
        self.rows[a], self.rows[b] = self.rows[b], self.rows[a]
        self._changed(sel[0] + step)

    def _pick(self):
        sel = self._selected()
        if len(sel) != 1:
            QMessageBox.information(self, "Pick on map", "Select one waypoint first.")
            return
        k = self._abs_index(sel[0])
        if self.rows[k].get("kind") in ("takeoff", "landing"):
            return
        tool = PointTool(self.dock.canvas)

        def picked(pt):
            g = QgsGeometry.fromPointXY(QgsPointXY(pt))
            g.transform(L.transform(self.dock.canvas.mapSettings().destinationCrs(), self.dock.work_crs))
            p = g.asPoint()
            self.rows[k]["x"], self.rows[k]["y"] = p.x(), p.y()
            self.dock._restore_tool()
            self._changed(sel[0])
        tool.picked.connect(picked)
        self.dock._set_tool(tool)
        self.dock.msg("Click the new position of waypoint %d on the map." % sel[0])

    def _scope(self):
        return None if self.scope_all.isChecked() else {self.flight_cb.currentData()}

    def _bulk_height(self):
        editing.offset_heights(self.rows, core.units.to_m(self.dh.value(), self.unit), self._scope())
        self._changed()

    def _bulk_speed(self):
        editing.set_speed(self.rows, self.v.value(), self._scope())
        self._changed()

    def _bulk_photo(self):
        editing.set_photo_spacing(self.rows, self.ph.value(), self._scope())
        self._changed()

    def _skip_toggled(self, on):
        if self._loading:
            return
        fl = self.flight_cb.currentData()
        self._skipped = getattr(self, "_skipped", {})
        if on:
            self._skipped[fl] = self._flight_rows(fl)
            self.rows = [r for r in self.rows if r["flight"] != fl]
        elif fl in self._skipped:
            back = self._skipped.pop(fl)
            pos = next((k for k, r in enumerate(self.rows) if r["flight"] > fl), len(self.rows))
            self.rows[pos:pos] = back
        self._changed()

    def _reset_to_plan(self):
        src = self.m.planned_flights if self.m.planned_flights is not None else self.m.flights
        fake = type("M", (), {"flights": src})
        self.rows = editing.waypoint_rows(fake)
        self._reset = self.m.planned_flights is not None
        self._skipped = {}
        self._fill_flights()
        self._refresh_summary()

    # ------------------------------------------------------------ preview
    def _draw_route(self):
        fl = self.flight_cb.currentData()
        self.band.reset(LINE_T)
        xf = L.transform(self.dock.work_crs, self.dock.canvas.mapSettings().destinationCrs())
        for r in self._flight_rows(fl):
            self.band.addPoint(xf.transform(QgsPointXY(r["x"], r["y"])), False)
        self.band.show()
        self.band.updatePosition()
        self._mark_selected()

    def _mark_selected(self):
        sel = self._selected()
        rows = self._flight_rows(self.flight_cb.currentData())
        if len(sel) == 1 and sel[0] < len(rows):
            xf = L.transform(self.dock.work_crs, self.dock.canvas.mapSettings().destinationCrs())
            self.marker.setCenter(xf.transform(QgsPointXY(rows[sel[0]]["x"], rows[sel[0]]["y"])))
            self.marker.show()
        else:
            self.marker.hide()

    def _preview(self):
        """(EditResult on the mission as it will be applied, error text)."""
        if self._reset:
            m = core.planner.Mission.__new__(core.planner.Mission)
            m.__dict__.update(self.m.__dict__)
            m.flights = self.m.planned_flights
            return editing.build_flights(m, self.rows), None
        return editing.build_flights(self.m, self.rows), None

    def _refresh_summary(self):
        try:
            res, _ = self._preview()
        except ValueError as e:
            self.summary.setText("<span style='color:#c00'><b>%s</b></span>" % e)
            self.ok_btn.setEnabled(False)
            return
        self.ok_btn.setEnabled(True)
        lines = editing.summary(res.flights, self.m)
        txt = "<b>%s</b><br>%s" % ("Changes: " + "; ".join(res.changes) if res.changes else
                                   ("Back to the plan." if self._reset else "No changes yet."),
                                   "<br>".join(lines))
        if res.warnings:
            txt += "<br><span style='color:#b35c00'>" + "<br>".join("⚠ " + w for w in res.warnings) + "</span>"
        self.summary.setText(txt)

    # ------------------------------------------------------------ finish
    def _apply(self):
        try:
            res = self.dock.apply_edits(self.rows, reset=self._reset)
        except ValueError as e:
            QMessageBox.warning(self, "Edit mission", str(e))
            return
        if res.changed:
            self.dock.msg("Mission edited: %s" % "; ".join(res.changes))
        then = self.then
        self.accept()
        if then is not None:
            then()

    def done(self, r):
        self.band.reset(LINE_T)
        self.dock.canvas.scene().removeItem(self.marker)
        super().done(r)
