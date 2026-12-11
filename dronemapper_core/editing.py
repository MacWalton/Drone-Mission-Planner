# SPDX-License-Identifier: GPL-2.0-only
"""Edit a planned mission before the files are written.

The planner's result is a list of flights, each a list of waypoints. Both front ends show
those waypoints as rows (a table in QGIS, a feature class in ArcGIS Pro) that the user can
change: move a waypoint, change its height, speed or photo spacing, delete it, insert new
ones, reorder them or drop a whole flight. ``apply_edits`` takes the edited rows back,
rebuilds the flights and re-estimates flight time, battery use and photos, so every export
(DJI, MAVLink, Litchi, KML, report) writes the edited mission.

A row is a dict:
    flight   1-based flight number (rows of a flight number that no longer exists are refused)
    seq      order within the flight (any numbers; rows are sorted by it)
    wp       0-based index of the planned waypoint this row came from, or None for a new one
    x, y     position in the planning coordinate system (metres)
    alt      height above the flight's launch station (m)
    speed    m/s
    photo_m  distance between photos from this waypoint to the next (0 = no photos)
    kind     optional; new rows get "added"

Values are compared with the planned ones at the precision the front ends show (0.1 m,
0.1 m/s), so a round trip through a table or a feature class changes nothing by itself.
"""
import copy
import math
from dataclasses import dataclass, field
from typing import List

from .planner import Waypoint

CHECK_PREFIXES = ("TERRAIN:", "OBSTACLES:", "AIRSPACE:")
SURVEY_KINDS = ("line_start", "line_mid", "line_end", "resume", "photo", "added")
VERT_SPEED_MS = 3.0            # climb/descent rate used to compare edited and planned flights


@dataclass
class EditResult:
    changes: List[str] = field(default_factory=list)      # what was changed, for the report
    warnings: List[str] = field(default_factory=list)     # problems the edits introduce
    flights: list = None                                  # the rebuilt flights

    @property
    def changed(self):
        return bool(self.changes)


# --------------------------------------------------------------- rows
def waypoint_rows(mission):
    """The mission's waypoints as editable rows (see the module docstring)."""
    rows = []
    for f in mission.flights:
        for i, w in enumerate(f.waypoints):
            rows.append({"flight": f.index + 1, "seq": i, "wp": i, "kind": w.kind,
                         "x": w.x, "y": w.y, "alt": round(w.alt, 1), "speed": round(w.speed, 1),
                         "photo_m": round(w.photo_dist, 1), "gimbal": w.gimbal})
    return rows


def offset_heights(rows, delta_m, flights=None, survey_only=True):
    """Raise (or lower, delta < 0) waypoint heights. flights: set of flight numbers, None = all."""
    for r in rows:
        if flights is not None and r["flight"] not in flights:
            continue
        if r.get("kind") == "takeoff":
            continue
        if survey_only and r.get("kind") not in SURVEY_KINDS:
            continue
        r["alt"] = round(float(r["alt"]) + delta_m, 1)
    return rows


def set_speed(rows, speed_ms, flights=None, survey_only=True):
    for r in rows:
        if flights is not None and r["flight"] not in flights:
            continue
        if survey_only and r.get("kind") not in SURVEY_KINDS:
            continue
        r["speed"] = round(float(speed_ms), 1)
    return rows


def set_photo_spacing(rows, spacing_m, flights=None):
    """Change the distance between photos wherever photos are taken."""
    for r in rows:
        if flights is not None and r["flight"] not in flights:
            continue
        if float(r.get("photo_m") or 0) > 0:
            r["photo_m"] = round(float(spacing_m), 1)
    return rows


def insert_after(rows, i):
    """New row half-way between rows[i] and the next row of the same flight (or 20 m past the
    last). Returns its index in rows."""
    a = rows[i]
    nxt = next((r for r in rows[i + 1:] if r["flight"] == a["flight"]), None)
    if nxt is None:
        x, y, alt = a["x"] + 20.0, a["y"], a["alt"]
        seq = a["seq"] + 1
    else:
        x, y = (a["x"] + nxt["x"]) / 2.0, (a["y"] + nxt["y"]) / 2.0
        alt = round((float(a["alt"]) + float(nxt["alt"])) / 2.0, 1)
        seq = (a["seq"] + nxt["seq"]) / 2.0
    row = {"flight": a["flight"], "seq": seq, "wp": None, "kind": "added", "x": x, "y": y,
           "alt": alt, "speed": a["speed"], "photo_m": a.get("photo_m") or 0.0}
    rows.insert(i + 1, row)
    return i + 1


def renumber(rows):
    """seq = 0, 1, 2 ... within each flight, in the current row order."""
    n = {}
    for r in rows:
        r["seq"] = n.get(r["flight"], 0)
        n[r["flight"]] = r["seq"] + 1
    return rows


def plan_fingerprint(mission):
    """Short id of the planned flights. A table of edited waypoints remembers it, so edits made to
    one plan are never applied to a different one (changed settings or inputs)."""
    import hashlib
    flights = mission.planned_flights if mission.planned_flights is not None else mission.flights
    h = hashlib.sha1()
    for f in flights:
        h.update(("F%d|" % f.index).encode())
        for w in f.waypoints:
            h.update(("%.1f,%.1f,%.1f,%s|" % (w.x, w.y, w.alt, w.kind)).encode())
    return h.hexdigest()[:12]


# --------------------------------------------------------------- estimates
def _seg_time(a, b, speed):
    d = math.hypot(b.x - a.x, b.y - a.y)
    return d / max(speed, 0.5) + abs(b.alt - a.alt) / VERT_SPEED_MS


def _est_time(wps, mission):
    t = 0.0
    for a, b in zip(wps[:-1], wps[1:]):
        t += _seg_time(a, b, a.speed or b.speed or mission.speed_ms)
    if getattr(mission.params, "photo_trigger", "distance") == "stop":
        t += _est_photos(wps) * (mission.params.stop_hover_s + 2.0)
    return t


def _est_photos(wps):
    n = 0.0
    for a, b in zip(wps[:-1], wps[1:]):
        if a.photo_dist > 0:
            n += math.hypot(b.x - a.x, b.y - a.y) / a.photo_dist
    return n


def _dist(wps):
    return sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(wps[:-1], wps[1:]))


# --------------------------------------------------------------- rebuild
def _num(v, default=None):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return default
    return f if f == f else default


def build_flights(mission, rows, tol_m=0.05):
    """Flights rebuilt from edited rows, without changing the mission. Returns an EditResult."""
    res = EditResult()
    by_flight = {}
    for k, r in enumerate(rows):
        fl = int(_num(r.get("flight"), 0))
        if not 1 <= fl <= len(mission.flights):
            res.warnings.append("Waypoint row %d has flight %s, which isn't in the plan - ignored."
                                % (k + 1, r.get("flight")))
            continue
        by_flight.setdefault(fl, []).append((k, r))
    if not by_flight:
        raise ValueError("No waypoints left - the mission would be empty.")
    unit = getattr(mission.params, "height_unit", "m")
    max_v = mission.drone.max_speed_ms
    flights, was = [], {}
    for f in mission.flights:
        fl = f.index + 1
        if fl not in by_flight:
            res.changes.append("Flight %d removed" % fl)
            continue
        orig = f.waypoints
        items = sorted(by_flight[fl], key=lambda kr: (_num(kr[1].get("seq"), 1e12), kr[0]))
        new, moved, height, speed, photo, added = [], 0, 0, 0, 0, 0
        used, order = set(), []
        for _, r in items:
            wp = r.get("wp")
            wp = int(wp) if _num(wp) is not None else None
            if wp is not None and 0 <= wp < len(orig) and wp not in used:
                used.add(wp)
                order.append(wp)
                o = orig[wp]
                w = copy.copy(o)
                x, y = _num(r.get("x"), o.x), _num(r.get("y"), o.y)
                if math.hypot(x - o.x, y - o.y) > tol_m:
                    if o.kind in ("takeoff", "landing"):
                        res.warnings.append("Flight %d: the %s point can't be moved here - move the launch "
                                            "station on the map and plan again."
                                            % (fl, "take-off" if o.kind == "takeoff" else o.kind))
                    else:
                        w.x, w.y = x, y
                        moved += 1
                a = _num(r.get("alt"))
                if a is not None and abs(a - round(o.alt, 1)) > 0.051 and o.kind != "takeoff":
                    w.alt = a
                    height += 1
                v = _num(r.get("speed"))
                if v is not None and abs(v - round(o.speed, 1)) > 0.051:
                    w.speed = v
                    speed += 1
                pm = _num(r.get("photo_m"))
                if pm is not None and abs(pm - round(o.photo_dist, 1)) > 0.051:
                    w.photo_dist = max(0.0, pm)
                    photo += 1
            else:
                prev = new[-1] if new else orig[0]
                x, y = _num(r.get("x")), _num(r.get("y"))
                if x is None or y is None:
                    res.warnings.append("Flight %d: a new waypoint without a position was ignored." % fl)
                    continue
                w = Waypoint(x, y, _num(r.get("alt"), prev.alt), r.get("kind") or "added",
                             _num(r.get("speed"), prev.speed or mission.speed_ms),
                             max(0.0, _num(r.get("photo_m"), prev.photo_dist if prev.kind != "line_end" else 0.0)),
                             prev.line_id, f.index, gimbal=getattr(prev, "gimbal", None),
                             poi=getattr(prev, "poi", None))
                added += 1
            new.append(w)
        deleted = len(orig) - len(used)
        # take-off first and landing last, always
        for end, kind, label in ((0, "takeoff", "take-off"), (-1, "landing", "landing")):
            o = orig[end]
            have = [w for w in new if w.kind == kind]
            if not have:
                new.insert(0 if end == 0 else len(new), copy.copy(o))
                deleted -= 1
                res.warnings.append("Flight %d: the %s point can't be deleted - kept." % (fl, label))
            else:
                w = have[0]
                if (new[0] is not w) if end == 0 else (new[-1] is not w):
                    new.remove(w)
                    new.insert(0 if end == 0 else len(new), w)
                    res.warnings.append("Flight %d: the %s point was moved back to the %s of the flight."
                                        % (fl, label, "start" if end == 0 else "end"))
        if len(new) < 3:
            res.warnings.append("Flight %d has no waypoints left between take-off and landing - removed." % fl)
            res.changes.append("Flight %d removed" % fl)
            continue
        reordered = any(b < a for a, b in zip(order[:-1], order[1:]))
        parts = []
        for n_, what in ((moved, "moved"), (height, "new height"), (speed, "new speed"),
                         (photo, "new photo spacing"), (added, "added"), (deleted, "deleted")):
            if n_:
                parts.append("%d %s" % (n_, what))
        if reordered:
            parts.append("order changed")
        nf = copy.copy(f)
        nf.waypoints = new
        if parts:
            res.changes.append("Flight %d: %s" % (fl, ", ".join(parts)))
            t_old, t_new = _est_time(orig, mission), _est_time(new, mission)
            ratio = t_new / t_old if t_old > 0 else 1.0
            nf.duration_s = f.duration_s * ratio
            nf.battery_fraction = f.battery_fraction * ratio
            nf.distance_m = f.distance_m + (_dist(new) - _dist(orig))
            p_old, p_new = _est_photos(orig), _est_photos(new)
            nf.photos = int(round(f.photos * p_new / p_old)) if p_old > 0 else int(round(p_new))
        for w in new[1:-1]:
            if w.alt < 2.0:
                res.warnings.append("Flight %d: a waypoint is %s above the launch station - check it."
                                    % (fl, _hfmt(w.alt, unit)))
                break
        if any(w.speed <= 0 for w in new[1:]):
            for w in new[1:]:
                if w.speed <= 0:
                    w.speed = mission.speed_ms
            res.warnings.append("Flight %d: speeds of 0 were set to the mission speed (%.1f m/s)."
                                % (fl, mission.speed_ms))
        if max_v and any(w.speed > max_v + 0.05 for w in new):
            res.warnings.append("Flight %d: speed above the %s maximum of %.1f m/s."
                                % (fl, mission.drone.name, max_v))
        flights.append(nf)
        was[id(nf)] = f.battery_fraction
    for k, nf in enumerate(flights):
        nf.index = k
        for w in nf.waypoints:
            w.flight = k
        if nf.battery_fraction > 1.005 and nf.battery_fraction > was[id(nf)] + 0.005:
            res.warnings.append("Flight %d now needs %.0f%% of a battery - shorten it or keep more reserve."
                                % (k + 1, nf.battery_fraction * 100))
    top = max((w.alt for nf in flights for w in nf.waypoints), default=0.0)
    planned_top = max((w.alt for f in mission.flights for w in f.waypoints), default=0.0)
    if top > 120.5 and top > planned_top + 0.5:
        res.warnings.append("Edited heights reach %s above the launch station - above the 120 m (400 ft) "
                            "limit used in most places without an approval." % _hfmt(top, unit))
    res.flights = flights
    return res


def _hfmt(m, unit):
    from . import units as U
    return U.fmt(m, unit, 0, True)


def apply_edits(mission, rows, tol_m=0.05):
    """Rebuild the mission's flights from edited rows (in place). Returns the EditResult.
    Front ends should run their terrain / obstacle / airspace / daylight checks again afterwards,
    because those reports describe the planned flights."""
    res = build_flights(mission, rows, tol_m)
    if not res.changed:
        return res
    if getattr(mission, "planned_flights", None) is None:
        mission.planned_flights = copy.deepcopy(mission.flights)
        mission.plan_warnings = [w for w in mission.warnings if not w.startswith(CHECK_PREFIXES)]
    mission.flights = res.flights
    mission.photos = sum(f.photos for f in mission.flights)
    mission.edits = list(getattr(mission, "edits", None) or []) + res.changes
    base = [w for w in mission.plan_warnings if not w.startswith("Flight ") or "needs" not in w]
    mission.warnings = base + res.warnings
    mission.terrain = mission.daylight = mission.airspace = None
    mission.profile = []
    mission._cov_key = None                                  # coverage cache
    if mission.schedule is not None:
        from .logistics import build_schedule
        mission.schedule, labels = build_schedule(mission.flights, mission.stations, mission.schedule.params,
                                                  mission.landing if tuple(mission.landing) not in
                                                  [tuple(s) for s in mission.stations] else None)
        for k, v in labels.items():
            mission.station_labels.setdefault(k, v)
    return res


def reset_edits(mission):
    """Back to the planned flights."""
    if getattr(mission, "planned_flights", None) is None:
        return False
    mission.flights = copy.deepcopy(mission.planned_flights)
    mission.photos = sum(f.photos for f in mission.flights)
    mission.warnings = list(mission.plan_warnings)
    mission.edits = []
    mission.terrain = mission.daylight = mission.airspace = None
    mission.profile = []
    mission._cov_key = None
    return True


def summary(flights, mission):
    """One line per flight: minutes, battery, photos, waypoints."""
    return ["Flight %d: %.1f min, %.0f%% battery, %d photos, %d waypoints"
            % (f.index + 1, f.duration_s / 60, f.battery_fraction * 100, f.photos, len(f.waypoints))
            for f in flights]
