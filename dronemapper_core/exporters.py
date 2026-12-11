# SPDX-License-Identifier: GPL-2.0-only
"""Mission file writers for the main drone ecosystems.

Format                     | Flies on
---------------------------|---------------------------------------------------
DJI WPML .kmz              | DJI Pilot 2 (M350/M300, M30, Mavic 3E/3T/3M, M4E/T),
                           | DJI FlightHub 2, DJI Fly waypoint missions*
QGroundControl .plan       | PX4 and ArduPilot (QGC), Auterion, Skydio X10 via QGC
Mission Planner .waypoints | ArduPilot (Mission Planner, MAVProxy, APM Planner)
Litchi .csv                | DJI consumer drones via Litchi (Mini/Air/Mavic/Phantom)
Google Earth .kmz          | viewing only: flights, every photo position and footprint
KML / GeoJSON / CSV        | Autel Explorer/Smart Controller, UgCS, Google Earth,
                           | any GIS, Pix4Dcapture & DroneDeploy boundary import
* DJI Fly support depends on firmware.

Every writer takes ``to_wgs84(x, y) -> (lon, lat)`` because the planner works
in projected metres.
"""
import csv
import io
import json
import os
import time
import uuid
import zipfile
from xml.sax.saxutils import escape
from . import units

FORMATS = {
    "dji_kmz": ("DJI WPML (.kmz)", ".kmz"),
    "qgc_plan": ("QGroundControl plan (.plan)", ".plan"),
    "mp_waypoints": ("Mission Planner (.waypoints)", ".waypoints"),
    "litchi_csv": ("Litchi mission (.csv)", ".csv"),
    "kml": ("KML route + boundary (.kml)", ".kml"),
    "google_earth": ("Google Earth – flights, photo positions & footprints (.kmz)", ".kmz"),
    "geojson": ("GeoJSON (.geojson)", ".geojson"),
    "csv": ("Waypoint CSV (.csv)", ".csv"),
    "brief": ("Field brief & battery plan (.html)", ".html"),
    "brief_pdf": ("Mission report / field brief (.pdf)", ".pdf"),
}

DEFAULT_FORMAT_FOR_PLATFORM = {
    "dji_wpml": "dji_kmz",
    "dji_fly": "dji_kmz",
    "litchi": "litchi_csv",
    "mavlink": "qgc_plan",
    "autel": "kml",
    "generic": "kml",
}


def camera_pitches(mission, wps):
    """Camera pitch at each waypoint of a route (3D capture changes it between passes)."""
    cur = float(mission.params.gimbal_pitch_deg)
    first = next((w.gimbal for w in wps if getattr(w, "gimbal", None) is not None), None)
    if first is not None:
        cur = float(first)
    out = []
    for w in wps:
        g = getattr(w, "gimbal", None)
        if g is not None:
            cur = float(g)
        out.append(max(-90.0, min(35.0, cur)))
    return out


def camera_yaws(wps):
    """Heading the aircraft (and camera) must face at each waypoint, degrees from north (0-360), or
    None where it simply faces along the route. Orbits face their centre."""
    import math
    out = []
    for w in wps:
        poi = getattr(w, "poi", None)
        if poi is None or (abs(poi[0] - w.x) < 1e-6 and abs(poi[1] - w.y) < 1e-6):
            out.append(None)
        else:
            out.append(math.degrees(math.atan2(poi[0] - w.x, poi[1] - w.y)) % 360.0)
    return out


def _flight_wps(mission, flight_index=None):
    if flight_index is None:
        return mission.waypoints
    return mission.flights[flight_index].waypoints


def _path_for_flight(path, k, n):
    if n <= 1:
        return path
    root, ext = os.path.splitext(path)
    return "%s_flight%02d%s" % (root, k + 1, ext)


def home_of(mission, flight_index):
    """(lon_lat_fn-ready x, y, alt_amsl) of the flight's launch station."""
    k = flight_index or 0
    f = mission.flights[k]
    x, y = f.station_start
    alt = mission.conditions.site_elevation_m
    if mission.takeoff_elev:                       # DEM present: shift by station height difference
        alt += f.z_ref - mission.takeoff_elev
    return x, y, alt


def export(mission, fmt, path, to_wgs84, per_flight=True, **kw):
    """Write the mission. Returns the list of files written."""
    writer = {
        "dji_kmz": write_dji_kmz, "qgc_plan": write_qgc_plan,
        "mp_waypoints": write_mp_waypoints, "litchi_csv": write_litchi_csv,
        "kml": write_kml, "geojson": write_geojson, "csv": write_csv, "brief": write_brief,
        "brief_pdf": write_brief_pdf, "google_earth": write_google_earth,
    }[fmt]
    if fmt in ("kml", "geojson", "brief", "brief_pdf", "google_earth"):
        writer(mission, path, to_wgs84, **kw)
        return [path]
    out = []
    n = len(mission.flights) if per_flight else 1
    for k in range(n):
        p = _path_for_flight(path, k, n)
        res = writer(mission, p, to_wgs84, flight_index=k if per_flight else None, **kw)
        out.extend(res if isinstance(res, list) else [p])
    return out


# ---------------------------------------------------------------- MAVLink
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_CHANGE_SPEED = 178
MAV_CMD_DO_SET_CAM_TRIGG_DIST = 206
MAV_CMD_DO_MOUNT_CONTROL = 205
MAV_CMD_DO_SET_ROI_LOCATION = 195
MAV_CMD_DO_SET_ROI_NONE = 197
FRAME_GLOBAL_REL_ALT = 3
FRAME_MISSION = 2


def mavlink_items(mission, to_wgs84, flight_index=None):
    """Mission as a list of MAVLink items (command, frame, p1..p4, lat, lon, alt).
    Item 0 is NOT home; the caller adds home if its protocol needs it."""
    wps = _flight_wps(mission, flight_index)
    items = []
    cur_trig = None
    tko = wps[0]
    lon, lat = to_wgs84(tko.x, tko.y)
    first_alt = next((w.alt for w in wps if w.kind.startswith("line")), mission.height_m)
    items.append((MAV_CMD_NAV_TAKEOFF, FRAME_GLOBAL_REL_ALT,
                  (15.0 if mission.drone.fixed_wing else 0.0), 0, 0, float("nan"), lat, lon, first_alt))
    items.append((MAV_CMD_DO_CHANGE_SPEED, FRAME_MISSION, 1, mission.speed_ms, -1, 0, 0, 0, 0))
    pitches = camera_pitches(mission, wps)
    cur_pitch = pitches[1] if len(pitches) > 1 else mission.params.gimbal_pitch_deg
    items.append((MAV_CMD_DO_MOUNT_CONTROL, FRAME_MISSION, cur_pitch, 0, 0, 0, 0, 0, 2))
    cur_roi = None
    for k, w in enumerate(wps[1:-1], start=1):
        lon, lat = to_wgs84(w.x, w.y)
        poi = getattr(w, "poi", None) if w.kind != "transit" else None
        if poi != cur_roi:                            # orbits: face the centre of the site
            if poi is None:
                items.append((MAV_CMD_DO_SET_ROI_NONE, FRAME_MISSION, 0, 0, 0, 0, 0, 0, 0))
            else:
                plon, plat = to_wgs84(*poi)
                items.append((MAV_CMD_DO_SET_ROI_LOCATION, FRAME_GLOBAL_REL_ALT, 0, 0, 0, 0, plat, plon, 0))
            cur_roi = poi
        if abs(pitches[k] - cur_pitch) > 0.05:        # 3D capture: tilt the camera on the way to this line
            items.append((MAV_CMD_DO_MOUNT_CONTROL, FRAME_MISSION, pitches[k], 0, 0, 0, 0, 0, 2))
            cur_pitch = pitches[k]
        items.append((MAV_CMD_NAV_WAYPOINT, FRAME_GLOBAL_REL_ALT, 0, 0, 0, float("nan"), lat, lon, w.alt))
        trig = w.photo_dist if w.kind != "line_end" else 0.0
        if w.kind == "line_end":
            trig = 0.0
        if trig != cur_trig and (trig > 0 or cur_trig):
            items.append((MAV_CMD_DO_SET_CAM_TRIGG_DIST, FRAME_MISSION, trig, 0, 1 if trig else 0,
                          0, 0, 0, 0))
            cur_trig = trig
    if cur_trig:
        items.append((MAV_CMD_DO_SET_CAM_TRIGG_DIST, FRAME_MISSION, 0, 0, 0, 0, 0, 0, 0))
    if cur_roi is not None:
        items.append((MAV_CMD_DO_SET_ROI_NONE, FRAME_MISSION, 0, 0, 0, 0, 0, 0, 0))
    # fly home at the planned return height, then land (an RTL command would use the
    # autopilot's own RTL altitude instead of the height set in the plan)
    land = wps[-1]
    lon, lat = to_wgs84(land.x, land.y)
    items.append((MAV_CMD_NAV_WAYPOINT, FRAME_GLOBAL_REL_ALT, 0, 0, 0, float("nan"), lat, lon, land.alt))
    items.append((MAV_CMD_NAV_LAND, FRAME_GLOBAL_REL_ALT, 0, 0, 0, float("nan"), lat, lon, 0))
    return items


def write_qgc_plan(mission, path, to_wgs84, flight_index=None, firmware="px4", **_):
    items = mavlink_items(mission, to_wgs84, flight_index)
    hx, hy, halt = home_of(mission, flight_index)
    lon0, lat0 = to_wgs84(hx, hy)
    out = []
    for i, it in enumerate(items, start=1):
        cmd, frame, p1, p2, p3, p4, lat, lon, alt = it
        params = [p1, p2, p3, None if p4 != p4 else p4, lat, lon, alt]
        out.append({"autoContinue": True, "command": cmd, "doJumpId": i, "frame": frame,
                    "params": params, "type": "SimpleItem",
                    "AMSLAltAboveTerrain": None,
                    "Altitude": alt if frame == FRAME_GLOBAL_REL_ALT else None,
                    "AltitudeMode": 1})
    plan = {
        "fileType": "Plan", "groundStation": "QGroundControl", "version": 1,
        "geoFence": {"circles": [], "polygons": [], "version": 2},
        "rallyPoints": {"points": [], "version": 2},
        "mission": {
            "cruiseSpeed": mission.speed_ms, "hoverSpeed": mission.speed_ms,
            "firmwareType": 3 if firmware == "ardupilot" else 12,
            "globalPlanAltitudeMode": 1,
            "vehicleType": 1 if mission.drone.fixed_wing else 2,
            "plannedHomePosition": [lat0, lon0, halt],
            "items": out, "version": 2,
        },
    }
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(plan, fh, indent=2, allow_nan=False)


def write_mp_waypoints(mission, path, to_wgs84, flight_index=None, **_):
    items = mavlink_items(mission, to_wgs84, flight_index)
    hx, hy, halt = home_of(mission, flight_index)
    lon0, lat0 = to_wgs84(hx, hy)
    rows = ["QGC WPL 110",
            "0\t1\t0\t16\t0\t0\t0\t0\t%.8f\t%.8f\t%.2f\t1"
            % (lat0, lon0, halt)]
    for i, (cmd, frame, p1, p2, p3, p4, lat, lon, alt) in enumerate(items, start=1):
        p4 = 0 if p4 != p4 else p4
        rows.append("%d\t0\t%d\t%d\t%g\t%g\t%g\t%g\t%.8f\t%.8f\t%.2f\t1"
                    % (i, frame, cmd, p1, p2, p3, p4, lat, lon, alt))
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(rows) + "\n")


# ----------------------------------------------------------------- Litchi
LITCHI_HEADER = (["latitude", "longitude", "altitude(m)", "heading(deg)", "curvesize(m)",
                  "rotationdir", "gimbalmode", "gimbalpitchangle"]
                 + [f for i in range(1, 16) for f in ("actiontype%d" % i, "actionparam%d" % i)]
                 + ["altitudemode", "speed(m/s)", "poi_latitude", "poi_longitude",
                    "poi_altitude(m)", "poi_altitudemode", "photo_timeinterval",
                    "photo_distinterval"])


def stop_points(mission, wps):
    """For stop-and-shoot: replace every survey leg by one waypoint per photo
    position (shoot=True), keeping transits and line ends."""
    from .planner import Waypoint
    out = []
    for k, w in enumerate(wps):
        nxt = wps[k + 1] if k + 1 < len(wps) else None
        trig = w.photo_dist or mission.trigger_m
        if w.photo_dist > 0 and nxt is not None:
            L = ((nxt.x - w.x) ** 2 + (nxt.y - w.y) ** 2) ** 0.5
            n = max(1, int(L // trig))
            for j in range(n + 1):
                t = min(1.0, j * trig / L) if L else 0.0
                if j and t >= 1.0 - 1e-9:
                    break
                out.append(Waypoint(w.x + (nxt.x - w.x) * t, w.y + (nxt.y - w.y) * t,
                                    w.alt + (nxt.alt - w.alt) * t, "photo", w.speed, 0.0, w.line_id,
                                    w.flight, True, getattr(w, "gimbal", None), getattr(w, "poi", None)))
        else:
            if out and out[-1].shoot and w.kind == "line_end" and not w.shoot:
                w = Waypoint(w.x, w.y, w.alt, w.kind, w.speed, 0.0, w.line_id, w.flight, True,
                             getattr(w, "gimbal", None), getattr(w, "poi", None))
            out.append(w)
    return out


def write_litchi_csv(mission, path, to_wgs84, flight_index=None, max_wp=99, **_):
    """Litchi CSV (import at flylitchi.com/hub). Splits at 99 waypoints.
    Photo trigger: distance -> photo_distinterval; timed -> photo_timeinterval;
    stop -> a waypoint per photo with Stay + Take Photo actions."""
    wps = _flight_wps(mission, flight_index)[1:]       # Litchi takes off itself
    mode = getattr(mission.params, "photo_trigger", "distance")
    if mode == "stop":
        wps = stop_points(mission, wps)
    interval = mission.drone.camera.min_trigger_interval_s
    heading = mission.heading_deg
    pitches = camera_pitches(mission, wps)
    pitch_of = {id(w): p_ for w, p_ in zip(wps, pitches)}
    yaw_of = {id(w): y_ for w, y_ in zip(wps, camera_yaws(wps))}
    chunks = [wps[i:i + max_wp] for i in range(0, len(wps), max_wp)] or [[]]
    files = []
    for c, chunk in enumerate(chunks):
        root, ext = os.path.splitext(path)
        p = "%s_part%d%s" % (root, c + 1, ext) if len(chunks) > 1 else path
        with open(p, "w", newline="", encoding="utf-8") as fh:
            wr = csv.writer(fh)
            wr.writerow(LITCHI_HEADER)
            for w in chunk:
                lon, lat = to_wgs84(w.x, w.y)
                yaw = yaw_of[id(w)]
                row = [round(lat, 8), round(lon, 8), round(max(w.alt, 2.0), 1),
                       round(heading if yaw is None else yaw, 1), 0, 0, 2, round(pitch_of[id(w)], 1)]
                if mode == "stop" and w.shoot:       # 0 = stay (ms), 1 = take photo
                    acts = [0, int(mission.params.stop_hover_s * 1000), 1, 0] + [-1, 0] * 13
                else:
                    acts = [-1, 0] * 15
                row += acts
                t_iv = round(interval, 1) if (mode == "timed" and w.photo_dist > 0) else -1
                d_iv = round(w.photo_dist, 1) if (mode == "distance" and w.photo_dist > 0) else -1
                poi = getattr(w, "poi", None)
                if poi is not None:
                    plon, plat = to_wgs84(*poi)
                    row += [1, round(w.speed, 1), round(plat, 8), round(plon, 8), 0, 0, t_iv, d_iv]
                else:
                    row += [1, round(w.speed, 1), 0, 0, 0, 0, t_iv, d_iv]
                wr.writerow(row)
        files.append(p)
    return files


# --------------------------------------------------------------- DJI WPML
# Structure follows DJI's WPML reference (Cloud API docs, dji-sdk/Cloud-API-Doc):
#   wpmz/template.kml  - the editable route Pilot 2 / FlightHub 2 open (and rebuild the route from)
#   wpmz/waylines.wpml - the executable route the aircraft flies
# Both carry the aircraft/payload codes, every waypoint and every photo action.
WPML_NS = "http://www.dji.com/wpmz/1.0.2"
WPML_MAX_SPEED = 15.0          # m/s, upper limit for waypoint speeds in WPML


class DJIExportError(ValueError):
    """The mission can't be written as a DJI route (the message says what to do)."""


def read_dji_template(path):
    """Aircraft-specific values from a route the aircraft's own app created (Pilot 2 / DJI Fly KMZ):
    droneEnumValue, droneSubEnumValue, payloadEnumValue, the WPML namespace version and the
    payload's image format (lenses). Exports copy these so the app accepts the file."""
    import re
    if not zipfile.is_zipfile(path):
        raise ValueError("%s is not a DJI waypoint file (.kmz)." % os.path.basename(path))
    with zipfile.ZipFile(path) as z:
        names = [n for n in z.namelist() if n.endswith((".kml", ".wpml"))]
        text = "".join(z.read(n).decode("utf-8", "ignore") for n in names)
    get = lambda tag: (re.search(r"<wpml:%s>\s*(-?\d+)\s*</wpml:%s>" % (tag, tag), text) or [None, None])[1]
    ns = re.search(r'xmlns:wpml="(http://www\.dji\.com/wpmz/[0-9.]+)"', text)
    fmt = re.search(r"<wpml:imageFormat>\s*([^<]+?)\s*</wpml:imageFormat>", text)
    out = {"drone": get("droneEnumValue"), "sub": get("droneSubEnumValue") or "0",
           "payload": get("payloadEnumValue"), "ns": ns.group(1) if ns else None,
           "image_format": fmt.group(1) if fmt else None}
    if out["drone"] is None:
        raise ValueError("No droneEnumValue in %s - is it a DJI waypoint (KMZ) file?" % os.path.basename(path))
    return out


def default_image_format(drone):
    """WPML imageFormat (which lenses take the photos) for a profile without a template."""
    n = drone.name
    cam = getattr(drone.camera, "name", "")
    if any(k in n for k in ("Matrice 4T", "4TD", "3TD", "Mavic 3 Thermal", "Matrice 30T")):
        return "wide,ir"
    if "Multispectral" in n:
        return "visible,narrow_band"
    if "wide" in cam.lower() or any(k in n for k in ("Matrice 30", "Matrice 4E", "Matrice 4D", "Matrice 3D")):
        return "wide"
    return "visible"


def dji_codes(mission, template=None):
    """{'drone', 'sub', 'payload', 'ns', 'image_format'} for the export; raises DJIExportError when
    the aircraft code is unknown and no template was given."""
    d = mission.drone
    parts = [e.strip() for e in (d.drone_enum or "").split(",")]
    codes = {"drone": parts[0] if parts and parts[0] else None,
             "payload": parts[1] if len(parts) > 1 and parts[1] else None,
             "sub": parts[2] if len(parts) > 2 and parts[2] else "0",
             "ns": None, "image_format": None}
    if template:
        t = read_dji_template(template)
        for k in ("drone", "sub", "ns", "image_format"):
            if t.get(k):
                codes[k] = t[k]
        if t.get("payload") is not None:
            codes["payload"] = t["payload"]
    if codes["drone"] is None and getattr(d, "platform", "") == "dji_fly":
        raise DJIExportError(
            "DJI Fly only flies a route written into one of its own route files. In DJI Fly on the "
            "controller, create and save a small waypoint route; then use Upload to drone > Replace a "
            "mission file made in DJI Fly (or copy that .kmz from Android/data/dji.go.v5/files/waypoint/<ID>/ "
            "on the RC 2 to this computer and choose it as the DJI template when exporting).")
    if codes["drone"] is None:
        raise DJIExportError(
            "DJI hasn't published the route code for the %s, so Pilot 2 would refuse this file. "
            "In Pilot 2 on the aircraft, create and save any small waypoint route, copy its .kmz to "
            "this computer and choose it as the DJI template when exporting." % d.name)
    codes["payload"] = codes["payload"] if codes["payload"] is not None else "0"
    codes["ns"] = codes["ns"] or WPML_NS
    codes["image_format"] = codes["image_format"] or default_image_format(d)
    return codes


def _dji_heading_xml(yaw):
    """waypointHeadingParam: follow the route, or turn smoothly to a fixed heading (orbits)."""
    if yaw is None:
        return """
        <wpml:waypointHeadingParam>
          <wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode>
          <wpml:waypointHeadingAngle>0</wpml:waypointHeadingAngle>
          <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>
          <wpml:waypointHeadingAngleEnable>0</wpml:waypointHeadingAngleEnable>
          <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>
        </wpml:waypointHeadingParam>"""
    a = (yaw + 180.0) % 360.0 - 180.0                 # DJI: -180..180 from true north
    return """
        <wpml:waypointHeadingParam>
          <wpml:waypointHeadingMode>smoothTransition</wpml:waypointHeadingMode>
          <wpml:waypointHeadingAngle>%.1f</wpml:waypointHeadingAngle>
          <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>
          <wpml:waypointHeadingAngleEnable>1</wpml:waypointHeadingAngleEnable>
          <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>
        </wpml:waypointHeadingParam>""" % a


def _mission_config(mission, finish_action, codes):
    return """<wpml:missionConfig>
      <wpml:flyToWaylineMode>safely</wpml:flyToWaylineMode>
      <wpml:finishAction>{fa}</wpml:finishAction>
      <wpml:exitOnRCLost>executeLostAction</wpml:exitOnRCLost>
      <wpml:executeRCLostAction>goBack</wpml:executeRCLostAction>
      <wpml:takeOffSecurityHeight>{tsh:.1f}</wpml:takeOffSecurityHeight>
      <wpml:globalTransitionalSpeed>{gts:.1f}</wpml:globalTransitionalSpeed>
      <wpml:droneInfo>
        <wpml:droneEnumValue>{de}</wpml:droneEnumValue>
        <wpml:droneSubEnumValue>{sub}</wpml:droneSubEnumValue>
      </wpml:droneInfo>
      <wpml:payloadInfo>
        <wpml:payloadEnumValue>{pe}</wpml:payloadEnumValue>
        <wpml:payloadPositionIndex>0</wpml:payloadPositionIndex>
      </wpml:payloadInfo>
    </wpml:missionConfig>""".format(fa=finish_action, tsh=min(max(mission.height_m, 20.0), 1500.0),
                                    gts=_dji_speed(mission, mission.drone.max_speed_ms),
                                    de=codes["drone"], sub=codes["sub"], pe=codes["payload"])


def _dji_speed(mission, v):
    top = min(mission.drone.max_speed_ms or WPML_MAX_SPEED, WPML_MAX_SPEED)
    return max(1.0, min(float(v or mission.speed_ms or 5.0), top))


def _dji_actions(mission, body, mode):
    """{waypoint index: action-group XML} - shared by template.kml and waylines.wpml."""
    groups = {}
    gid = [0]

    def add(i, xml):
        groups[i] = groups.get(i, "") + xml.replace("{G}", str(gid[0]))
        gid[0] += 1

    pitches = camera_pitches(mission, body)
    photo = """
          <wpml:action>
            <wpml:actionId>{A}</wpml:actionId>
            <wpml:actionActuatorFunc>takePhoto</wpml:actionActuatorFunc>
            <wpml:actionActuatorFuncParam>
              <wpml:payloadPositionIndex>0</wpml:payloadPositionIndex>
              <wpml:useGlobalPayloadLensIndex>1</wpml:useGlobalPayloadLensIndex>
            </wpml:actionActuatorFuncParam>
          </wpml:action>"""
    for i, w in enumerate(body):
        pitch = pitches[i]
        if i == 0 or abs(pitches[i] - pitches[i - 1]) > 0.05:
            add(i, """
        <wpml:actionGroup>
          <wpml:actionGroupId>{G}</wpml:actionGroupId>
          <wpml:actionGroupStartIndex>%d</wpml:actionGroupStartIndex>
          <wpml:actionGroupEndIndex>%d</wpml:actionGroupEndIndex>
          <wpml:actionGroupMode>sequence</wpml:actionGroupMode>
          <wpml:actionTrigger>
            <wpml:actionTriggerType>reachPoint</wpml:actionTriggerType>
          </wpml:actionTrigger>
          <wpml:action>
            <wpml:actionId>0</wpml:actionId>
            <wpml:actionActuatorFunc>gimbalRotate</wpml:actionActuatorFunc>
            <wpml:actionActuatorFuncParam>
              <wpml:gimbalHeadingYawBase>aircraft</wpml:gimbalHeadingYawBase>
              <wpml:gimbalRotateMode>absoluteAngle</wpml:gimbalRotateMode>
              <wpml:gimbalPitchRotateEnable>1</wpml:gimbalPitchRotateEnable>
              <wpml:gimbalPitchRotateAngle>%.1f</wpml:gimbalPitchRotateAngle>
              <wpml:gimbalRollRotateEnable>0</wpml:gimbalRollRotateEnable>
              <wpml:gimbalRollRotateAngle>0</wpml:gimbalRollRotateAngle>
              <wpml:gimbalYawRotateEnable>0</wpml:gimbalYawRotateEnable>
              <wpml:gimbalYawRotateAngle>0</wpml:gimbalYawRotateAngle>
              <wpml:gimbalRotateTimeEnable>0</wpml:gimbalRotateTimeEnable>
              <wpml:gimbalRotateTime>0</wpml:gimbalRotateTime>
              <wpml:payloadPositionIndex>0</wpml:payloadPositionIndex>
            </wpml:actionActuatorFuncParam>
          </wpml:action>
        </wpml:actionGroup>""" % (i, i, pitch))
        if mode == "stop" and w.shoot:
            add(i, """
        <wpml:actionGroup>
          <wpml:actionGroupId>{G}</wpml:actionGroupId>
          <wpml:actionGroupStartIndex>%d</wpml:actionGroupStartIndex>
          <wpml:actionGroupEndIndex>%d</wpml:actionGroupEndIndex>
          <wpml:actionGroupMode>sequence</wpml:actionGroupMode>
          <wpml:actionTrigger>
            <wpml:actionTriggerType>reachPoint</wpml:actionTriggerType>
          </wpml:actionTrigger>
          <wpml:action>
            <wpml:actionId>0</wpml:actionId>
            <wpml:actionActuatorFunc>hover</wpml:actionActuatorFunc>
            <wpml:actionActuatorFuncParam>
              <wpml:hoverTime>%g</wpml:hoverTime>
            </wpml:actionActuatorFuncParam>
          </wpml:action>%s
        </wpml:actionGroup>""" % (i, i, max(1.0, mission.params.stop_hover_s), photo.replace("{A}", "1")))
        elif mode == "distance" and w.photo_dist > 0 and i + 1 < len(body):
            add(i, """
        <wpml:actionGroup>
          <wpml:actionGroupId>{G}</wpml:actionGroupId>
          <wpml:actionGroupStartIndex>%d</wpml:actionGroupStartIndex>
          <wpml:actionGroupEndIndex>%d</wpml:actionGroupEndIndex>
          <wpml:actionGroupMode>sequence</wpml:actionGroupMode>
          <wpml:actionTrigger>
            <wpml:actionTriggerType>multipleDistance</wpml:actionTriggerType>
            <wpml:actionTriggerParam>%.2f</wpml:actionTriggerParam>
          </wpml:actionTrigger>%s
        </wpml:actionGroup>""" % (i, i + 1, w.photo_dist, photo.replace("{A}", "0")))
    return groups


def dji_route(mission, flight_index=None):
    """(waypoints to write, finishAction, photo mode) for one DJI route file."""
    wps = _flight_wps(mission, flight_index)
    if len(wps) < 3:
        raise DJIExportError("Flight %d has fewer than 2 waypoints after take-off - nothing to fly."
                             % ((flight_index or 0) + 1))
    tko, land = wps[0], wps[-1]
    same_home = abs(land.x - tko.x) < 1.0 and abs(land.y - tko.y) < 1.0
    body = wps[1:]          # the aircraft takes off itself; incl. the point over home at the return height
    mode = getattr(mission.params, "photo_trigger", "distance")
    if mode == "stop":
        body = stop_points(mission, body)
    return body, ("goHome" if same_home else "noAction"), mode


def write_dji_kmz(mission, path, to_wgs84, flight_index=None, template=None, **_):
    """DJI WPML KMZ (Pilot 2 / FlightHub 2 / DJI Fly waypoints).
    template: a KMZ made by the aircraft's own app - its aircraft/payload codes, WPML version and
    image format are copied so the app accepts the file (needed for DJI Fly and the Matrice 400).
    Photo trigger: distance -> multipleDistance photos; timed -> no photo actions
    (use the camera's Timed shot); stop -> a waypoint per photo with hover + takePhoto."""
    codes = dji_codes(mission, template)
    body, finish, mode = dji_route(mission, flight_index)
    if mode == "distance" and getattr(mission.drone, "platform", "") == "dji_fly":
        raise DJIExportError(
            "DJI Fly can't take photos every N metres from a route file, so this route would fly without "
            "taking photos. Set the photo trigger to 'Camera timed shot' (start Timed shot on the camera "
            "before the route) or 'Stop & shoot', plan again and export.")
    actions = _dji_actions(mission, body, mode)
    if template and _template_routes(template):
        # the app's own file is the pattern: keep everything it wrote, swap in our route
        _write_from_template(mission, path, to_wgs84, flight_index, template, body, finish, actions)
        return
    pitches = camera_pitches(mission, body)
    yaws = camera_yaws(body)
    tpl_pms, wl_pms = [], []
    for idx, w in enumerate(body):
        pitch = pitches[idx]
        hp = _dji_heading_xml(yaws[idx])
        lon, lat = to_wgs84(w.x, w.y)
        spd = _dji_speed(mission, w.speed)
        act = actions.get(idx, "")
        tpl_pms.append("""
      <Placemark>
        <Point>
          <coordinates>{lon:.8f},{lat:.8f}</coordinates>
        </Point>
        <wpml:index>{i}</wpml:index>
        <wpml:ellipsoidHeight>{alt:.2f}</wpml:ellipsoidHeight>
        <wpml:height>{alt:.2f}</wpml:height>
        <wpml:useGlobalHeight>0</wpml:useGlobalHeight>
        <wpml:useGlobalSpeed>0</wpml:useGlobalSpeed>
        <wpml:waypointSpeed>{spd:.2f}</wpml:waypointSpeed>
        <wpml:useGlobalHeadingParam>{ugh}</wpml:useGlobalHeadingParam>{hp_t}
        <wpml:useGlobalTurnParam>1</wpml:useGlobalTurnParam>
        <wpml:useStraightLine>1</wpml:useStraightLine>
        <wpml:gimbalPitchAngle>{pitch:.1f}</wpml:gimbalPitchAngle>{act}
      </Placemark>""".format(lon=lon, lat=lat, i=idx, alt=w.alt, spd=spd, pitch=pitch, act=act,
                             ugh=1 if yaws[idx] is None else 0, hp_t="" if yaws[idx] is None else hp))
        wl_pms.append("""
      <Placemark>
        <Point>
          <coordinates>{lon:.8f},{lat:.8f}</coordinates>
        </Point>
        <wpml:index>{i}</wpml:index>
        <wpml:executeHeight>{alt:.2f}</wpml:executeHeight>
        <wpml:waypointSpeed>{spd:.2f}</wpml:waypointSpeed>{hp}
        <wpml:waypointTurnParam>
          <wpml:waypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:waypointTurnMode>
          <wpml:waypointTurnDampingDist>0</wpml:waypointTurnDampingDist>
        </wpml:waypointTurnParam>
        <wpml:useStraightLine>1</wpml:useStraightLine>{act}
        <wpml:waypointGimbalHeadingParam>
          <wpml:waypointGimbalPitchAngle>{pitch:.1f}</wpml:waypointGimbalPitchAngle>
          <wpml:waypointGimbalYawAngle>0</wpml:waypointGimbalYawAngle>
        </wpml:waypointGimbalHeadingParam>
      </Placemark>""".format(lon=lon, lat=lat, i=idx, alt=w.alt, spd=spd, pitch=pitch, act=act, hp=hp))

    now = int(time.time() * 1000)
    cfg = _mission_config(mission, finish, codes)
    auto_spd = _dji_speed(mission, mission.speed_ms)
    trans_spd = _dji_speed(mission, mission.drone.max_speed_ms)
    template_kml = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="{ns}">
  <Document>
    <wpml:author>Drone Mission Planner</wpml:author>
    <wpml:createTime>{now}</wpml:createTime>
    <wpml:updateTime>{now}</wpml:updateTime>
    {cfg}
    <Folder>
      <wpml:templateType>waypoint</wpml:templateType>
      <wpml:useGlobalTransitionalSpeed>0</wpml:useGlobalTransitionalSpeed>
      <wpml:templateId>0</wpml:templateId>
      <wpml:waylineCoordinateSysParam>
        <wpml:coordinateMode>WGS84</wpml:coordinateMode>
        <wpml:heightMode>relativeToStartPoint</wpml:heightMode>
      </wpml:waylineCoordinateSysParam>
      <wpml:autoFlightSpeed>{spd:.2f}</wpml:autoFlightSpeed>
      <wpml:transitionalSpeed>{tspd:.2f}</wpml:transitionalSpeed>
      <wpml:globalHeight>{h:.2f}</wpml:globalHeight>
      <wpml:caliFlightEnable>0</wpml:caliFlightEnable>
      <wpml:gimbalPitchMode>usePointSetting</wpml:gimbalPitchMode>
      <wpml:globalWaypointHeadingParam>
        <wpml:waypointHeadingMode>followWayline</wpml:waypointHeadingMode>
        <wpml:waypointHeadingAngle>0</wpml:waypointHeadingAngle>
        <wpml:waypointPoiPoint>0.000000,0.000000,0.000000</wpml:waypointPoiPoint>
        <wpml:waypointHeadingPathMode>followBadArc</wpml:waypointHeadingPathMode>
        <wpml:waypointHeadingPoiIndex>0</wpml:waypointHeadingPoiIndex>
      </wpml:globalWaypointHeadingParam>
      <wpml:globalWaypointTurnMode>toPointAndStopWithDiscontinuityCurvature</wpml:globalWaypointTurnMode>
      <wpml:globalUseStraightLine>1</wpml:globalUseStraightLine>{pms}
      <wpml:payloadParam>
        <wpml:payloadPositionIndex>0</wpml:payloadPositionIndex>
        <wpml:imageFormat>{fmt}</wpml:imageFormat>
      </wpml:payloadParam>
    </Folder>
  </Document>
</kml>
""".format(ns=codes["ns"], now=now, cfg=cfg, spd=auto_spd, tspd=trans_spd, h=mission.height_m,
           pms="".join(tpl_pms), fmt=codes["image_format"])
    waylines = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:wpml="{ns}">
  <Document>
    {cfg}
    <Folder>
      <wpml:templateId>0</wpml:templateId>
      <wpml:executeHeightMode>relativeToStartPoint</wpml:executeHeightMode>
      <wpml:waylineId>0</wpml:waylineId>
      <wpml:distance>{dist:.1f}</wpml:distance>
      <wpml:duration>{dur:.1f}</wpml:duration>
      <wpml:autoFlightSpeed>{spd:.2f}</wpml:autoFlightSpeed>{pms}
    </Folder>
  </Document>
</kml>
""".format(ns=codes["ns"], cfg=cfg,
           dist=sum(f.distance_m for f in mission.flights) if flight_index is None
           else mission.flights[flight_index].distance_m,
           dur=mission.total_time_s if flight_index is None
           else mission.flights[flight_index].duration_s,
           spd=auto_spd, pms="".join(wl_pms))
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("wpmz/template.kml", template_kml)
        z.writestr("wpmz/waylines.wpml", waylines)


def _template_routes(template):
    """True if the template KMZ holds a waypoint route (template.kml + waylines.wpml with waypoints)
    that can be used as the pattern for the export."""
    try:
        with zipfile.ZipFile(template) as z:
            names = z.namelist()
            if "wpmz/template.kml" not in names or "wpmz/waylines.wpml" not in names:
                return False
            tk = z.read("wpmz/template.kml").decode("utf-8", "ignore")
            wl = z.read("wpmz/waylines.wpml").decode("utf-8", "ignore")
    except (zipfile.BadZipFile, OSError, KeyError):
        return False
    return ("<Placemark" in tk and "<Placemark" in wl
            and ">waypoint<" in tk.replace(" ", "") and "wpml:index" in wl)


def _route_spec(mission, to_wgs84, flight_index, body, finish, actions):
    """What a route file needs, independent of the file layout (see _write_into_template)."""
    import xml.etree.ElementTree as ET
    f = mission.flights[flight_index or 0]
    hx, hy, halt = home_of(mission, flight_index)
    hlon, hlat = to_wgs84(hx, hy)
    pts = []
    pitches = camera_pitches(mission, body)
    yaws = camera_yaws(body)
    for i, w in enumerate(body):
        lon, lat = to_wgs84(w.x, w.y)
        xml = actions.get(i, "")
        acts = list(ET.fromstring('<r xmlns:wpml="%s">%s</r>' % (WPML_NS, xml))) if xml else []
        pts.append((lon, lat, w.alt, _dji_speed(mission, w.speed), acts, pitches[i], yaws[i]))
    return {"points": pts, "auto_speed": _dji_speed(mission, mission.speed_ms), "height": mission.height_m,
            "finish": finish, "distance": f.distance_m, "duration": f.duration_s,
            "pitch": max(-90.0, min(35.0, float(mission.params.gimbal_pitch_deg))),
            "home": (hlat, hlon, halt), "max_speed": _dji_speed(mission, mission.drone.max_speed_ms)}


def route_spec_from_kmz(path):
    """Route spec read back from a DJI WPML KMZ (e.g. one exported earlier), for writing it into
    a file made by DJI Fly / Pilot 2."""
    import re
    import xml.etree.ElementTree as ET
    with zipfile.ZipFile(path) as z:
        wl = z.read("wpmz/waylines.wpml")
    ns = re.search(rb'xmlns:wpml="([^"]+)"', wl).group(1).decode()
    K, W = "{http://www.opengis.net/kml/2.2}", "{%s}" % ns
    doc = ET.fromstring(wl).find(K + "Document")
    folder = doc.find(K + "Folder")
    cfg = doc.find(W + "missionConfig")
    pts = []
    for pm in folder.findall(K + "Placemark"):
        lon, lat = [float(v) for v in pm.findtext(K + "Point/" + K + "coordinates").strip().split(",")[:2]]
        gp = pm.findtext(W + "waypointGimbalHeadingParam/" + W + "waypointGimbalPitchAngle")
        hm = pm.findtext(W + "waypointHeadingParam/" + W + "waypointHeadingMode")
        ha = pm.findtext(W + "waypointHeadingParam/" + W + "waypointHeadingAngle")
        yaw = float(ha) % 360.0 if hm in ("smoothTransition", "fixed") and ha is not None else None
        pts.append((lon, lat, float(pm.findtext(W + "executeHeight") or 0),
                    float(pm.findtext(W + "waypointSpeed") or folder.findtext(W + "autoFlightSpeed") or 5),
                    pm.findall(W + "actionGroup"), float(gp) if gp is not None else None, yaw))
    if not pts:
        raise DJIExportError("%s has no waypoints." % os.path.basename(path))
    pitch = pm.findtext(W + "waypointGimbalHeadingParam/" + W + "waypointGimbalPitchAngle")
    return {"points": pts, "auto_speed": float(folder.findtext(W + "autoFlightSpeed") or 5),
            "height": max(p[2] for p in pts), "finish": cfg.findtext(W + "finishAction") if cfg is not None else "goHome",
            "distance": float(folder.findtext(W + "distance") or 0), "duration": float(folder.findtext(W + "duration") or 0),
            "pitch": float(pitch) if pitch is not None else -90.0, "home": None,
            "max_speed": float(cfg.findtext(W + "globalTransitionalSpeed") or 10) if cfg is not None else 10.0}


def _write_from_template(mission, path, to_wgs84, flight_index, template, body, finish, actions):
    _write_into_template(path, template, _route_spec(mission, to_wgs84, flight_index, body, finish, actions))


def _write_into_template(path, template, spec):
    """Write a route into a copy of a KMZ made by DJI Fly / Pilot 2 on the aircraft.
    Every element the app wrote is kept (aircraft codes, mission settings, the layout of a
    waypoint); waypoints, heights, speeds and actions are replaced with the route in spec.
    This is the most reliable way to get a route into DJI Fly, which has no import."""
    import copy as _copy
    import re
    import xml.etree.ElementTree as ET
    KML = "http://www.opengis.net/kml/2.2"
    with zipfile.ZipFile(template) as z:
        entries = [(i, z.read(i.filename)) for i in z.infolist()]
    raw = dict((i.filename, b) for i, b in entries)
    ns = re.search(rb'xmlns:wpml="([^"]+)"', raw["wpmz/template.kml"]).group(1).decode()
    ET.register_namespace("", KML)
    ET.register_namespace("wpml", ns)
    K, W = "{%s}" % KML, "{%s}" % ns
    def retag(e):
        """Copy of an action element with its wpml tags in the template's namespace version."""
        e = _copy.deepcopy(e)
        for x in e.iter():
            if x.tag.startswith("{http://www.dji.com/wpmz/"):
                x.tag = W + x.tag.split("}", 1)[1]
        return e

    def sub(parent, tag, text, after=None):
        """Set (or create) parent/wpml:tag; new elements go right after `after` if given."""
        e = parent.find(W + tag)
        if e is None:
            e = ET.Element(W + tag)
            if after is not None and parent.find(W + after) is not None:
                kids = list(parent)
                parent.insert(kids.index(parent.find(W + after)) + 1, e)
            else:
                parent.append(e)
        e.text = text
        return e

    def fix_config(doc):
        cfg = doc.find(W + "missionConfig")
        if cfg is None:
            return
        sub(cfg, "finishAction", spec["finish"])
        gts = cfg.find(W + "globalTransitionalSpeed")
        if gts is not None:
            gts.text = "%.1f" % max(1.0, min(float(gts.text or 0) or spec["max_speed"], WPML_MAX_SPEED))
        ref = cfg.find(W + "takeOffRefPoint")
        if ref is not None and spec.get("home"):
            ref.text = "%.6f,%.6f,%.6f" % spec["home"]

    def rebuild(name, is_template):
        root = ET.fromstring(raw[name])
        doc = root.find(K + "Document")
        fix_config(doc)
        folder = doc.find(K + "Folder")
        olds = folder.findall(K + "Placemark")
        pattern = olds[0]
        at = list(folder).index(pattern)
        for o in olds:
            folder.remove(o)
        csp = folder.find(W + "waylineCoordinateSysParam")
        if csp is not None and csp.find(W + "heightMode") is not None:
            csp.find(W + "heightMode").text = "relativeToStartPoint"
        if folder.find(W + "executeHeightMode") is not None:
            folder.find(W + "executeHeightMode").text = "relativeToStartPoint"
        if folder.find(W + "autoFlightSpeed") is not None:
            folder.find(W + "autoFlightSpeed").text = "%.2f" % spec["auto_speed"]
        if folder.find(W + "globalHeight") is not None:
            folder.find(W + "globalHeight").text = "%.2f" % spec["height"]
        if folder.find(W + "distance") is not None:
            folder.find(W + "distance").text = "%.1f" % spec["distance"]
        if folder.find(W + "duration") is not None:
            folder.find(W + "duration").text = "%.1f" % spec["duration"]
        for idx, pt_ in enumerate(spec["points"]):
            lon, lat, alt, spd, acts = pt_[:5]
            pitch = pt_[5] if len(pt_) > 5 and pt_[5] is not None else spec["pitch"]
            yaw = pt_[6] if len(pt_) > 6 else None
            pm = _copy.deepcopy(pattern)
            kids = list(pm)
            olds_g = pm.findall(W + "actionGroup")
            gat = kids.index(olds_g[0]) if olds_g else None
            for g in olds_g:
                pm.remove(g)
            c = pm.find(K + "Point/" + K + "coordinates")
            nc = len((c.text or "0,0").strip().split(","))
            c.text = ("%.8f,%.8f" % (lon, lat)) + (",%.2f" % alt if nc >= 3 else "")
            sub(pm, "index", str(idx))
            sp = "%.2f" % spd
            if is_template:
                sub(pm, "useGlobalHeight", "0", after="index")
                sub(pm, "ellipsoidHeight", "%.2f" % alt, after="index")
                sub(pm, "height", "%.2f" % alt, after="ellipsoidHeight")
                sub(pm, "useGlobalSpeed", "0", after="useGlobalHeight")
                sub(pm, "waypointSpeed", sp, after="useGlobalSpeed")
                if pm.find(W + "gimbalPitchAngle") is not None or folder.findtext(W + "gimbalPitchMode") == "usePointSetting":
                    sub(pm, "gimbalPitchAngle", "%.1f" % pitch)
            else:
                sub(pm, "executeHeight", "%.2f" % alt, after="index")
                sub(pm, "waypointSpeed", sp, after="executeHeight")
                gp = pm.find(W + "waypointGimbalHeadingParam/" + W + "waypointGimbalPitchAngle")
                if gp is not None:
                    gp.text = "%.1f" % pitch
            if yaw is not None:                        # orbit: turn to face the centre
                if is_template:
                    sub(pm, "useGlobalHeadingParam", "0", after="waypointSpeed")
                hp_ = pm.find(W + "waypointHeadingParam")
                if hp_ is None:
                    hp_ = ET.Element(W + "waypointHeadingParam")
                    anchor = pm.find(W + "useGlobalHeadingParam") if is_template else pm.find(W + "waypointSpeed")
                    pos_ = list(pm).index(anchor) + 1 if anchor is not None else len(pm)
                    pm.insert(pos_, hp_)
                    kids = list(pm)
                    if gat is not None:
                        gat += 1
                sub(hp_, "waypointHeadingMode", "smoothTransition")
                sub(hp_, "waypointHeadingAngle", "%.1f" % ((yaw + 180.0) % 360.0 - 180.0))
                sub(hp_, "waypointPoiPoint", "0.000000,0.000000,0.000000")
                sub(hp_, "waypointHeadingAngleEnable", "1")
                sub(hp_, "waypointHeadingPathMode", "followBadArc")
            if gat is None:
                gh = pm.find(W + "waypointGimbalHeadingParam")
                gat = list(pm).index(gh) if gh is not None else len(pm)
            for k_, g in enumerate(acts):
                pm.insert(gat + k_, retag(g))
            folder.insert(at + idx, pm)
        return b'<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding="utf-8")

    new = {"wpmz/template.kml": rebuild("wpmz/template.kml", True),
           "wpmz/waylines.wpml": rebuild("wpmz/waylines.wpml", False)}
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for info, data in entries:
            if info.filename.endswith("/"):
                z.writestr(info, data)
            else:
                z.writestr(info.filename, new.get(info.filename, data))


def check_dji_kmz(path):
    """Structural check of a DJI WPML KMZ against DJI's published element rules.
    Returns a list of problems (empty = OK)."""
    import xml.etree.ElementTree as ET
    probs = []
    try:
        z = zipfile.ZipFile(path)
    except zipfile.BadZipFile:
        return ["not a zip (.kmz) file"]
    names = z.namelist()
    for need in ("wpmz/template.kml", "wpmz/waylines.wpml"):
        if need not in names:
            probs.append("missing %s" % need)
    if probs:
        return probs
    K = "{http://www.opengis.net/kml/2.2}"
    for name in ("wpmz/template.kml", "wpmz/waylines.wpml"):
        raw = z.read(name).decode("utf-8")
        try:
            root = ET.fromstring(raw)
        except ET.ParseError as e:
            probs.append("%s: XML error %s" % (name, e))
            continue
        import re
        m = re.search(r'xmlns:wpml="([^"]+)"', raw)
        W = "{%s}" % (m.group(1) if m else WPML_NS)
        doc = root.find(K + "Document")
        cfg = doc.find(W + "missionConfig")
        if cfg is None:
            probs.append("%s: no missionConfig" % name)
        else:
            for tag in ("droneInfo/" + W + "droneEnumValue", "payloadInfo/" + W + "payloadEnumValue"):
                e = cfg.find(W + tag)
                if e is None or not (e.text or "").strip().lstrip("-").isdigit():
                    probs.append("%s: %s missing or not a number" % (name, tag.replace(W, "")))
        folder = doc.find(K + "Folder")
        pms = folder.findall(K + "Placemark")
        if not pms:
            probs.append("%s: no waypoints" % name)
        idx = [int(p.find(W + "index").text) for p in pms]
        if idx != list(range(len(pms))):
            probs.append("%s: waypoint indexes not 0..n-1" % name)
        groups = []
        for p in pms:
            if name.endswith(".kml"):
                for tag in ("useGlobalHeight", "useGlobalSpeed", "useGlobalHeadingParam", "useGlobalTurnParam"):
                    if p.find(W + tag) is None:
                        probs.append("template.kml waypoint %s: no %s" % (p.find(W + "index").text, tag))
                if p.find(W + "useGlobalHeight").text == "0" and p.find(W + "height") is None:
                    probs.append("template.kml waypoint %s: no height" % p.find(W + "index").text)
                if (folder.findtext(W + "gimbalPitchMode") == "usePointSetting"
                        and p.find(W + "gimbalPitchAngle") is None):
                    probs.append("template.kml waypoint %s: no gimbalPitchAngle" % p.find(W + "index").text)
            else:
                if p.find(W + "executeHeight") is None:
                    probs.append("waylines.wpml waypoint %s: no executeHeight" % p.find(W + "index").text)
                sp = p.findtext(W + "waypointSpeed")
                if sp is None or not (0 < float(sp) <= WPML_MAX_SPEED):
                    probs.append("waylines.wpml waypoint %s: speed %s outside (0, 15] m/s"
                                 % (p.find(W + "index").text, sp))
            for g in p.findall(W + "actionGroup"):
                groups.append(int(g.findtext(W + "actionGroupId")))
                a, b = int(g.findtext(W + "actionGroupStartIndex")), int(g.findtext(W + "actionGroupEndIndex"))
                if not (0 <= a <= b < len(pms)):
                    probs.append("%s: action group %s range %d-%d outside the route" % (name, groups[-1], a, b))
        if len(set(groups)) != len(groups):
            probs.append("%s: duplicate action group ids" % name)
        if name.endswith(".kml") and folder.find(W + "payloadParam/" + W + "imageFormat") is None:
            probs.append("template.kml: no payloadParam/imageFormat")
    return probs


# ------------------------------------------------------------ KML / JSON
def _ring_lonlat(ring, to_wgs84):
    pts = [to_wgs84(x, y) for x, y in ring]
    if pts and pts[0] != pts[-1]:
        pts.append(pts[0])
    return pts


def write_kml(mission, path, to_wgs84, **_):
    def coords(pts, alt=None):
        return " ".join("%.8f,%.8f,%.2f" % (lo, la, alt if alt is not None else 0) for lo, la in pts)

    parts = []
    rings = mission.boundary
    outer = coords(_ring_lonlat(rings[0], to_wgs84))
    inner = "".join("<innerBoundaryIs><LinearRing><coordinates>%s</coordinates></LinearRing></innerBoundaryIs>"
                    % coords(_ring_lonlat(r, to_wgs84)) for r in rings[1:])
    parts.append("""<Placemark><name>Mission boundary</name><styleUrl>#bnd</styleUrl>
<Polygon><outerBoundaryIs><LinearRing><coordinates>%s</coordinates></LinearRing></outerBoundaryIs>%s</Polygon></Placemark>"""
                 % (outer, inner))
    for f in mission.flights:
        pts = " ".join("%.8f,%.8f,%.2f" % (to_wgs84(w.x, w.y) + (w.alt,)) for w in f.waypoints)
        parts.append("""<Placemark><name>Flight %d route</name><styleUrl>#route</styleUrl>
<LineString><altitudeMode>relativeToGround</altitudeMode><coordinates>%s</coordinates></LineString></Placemark>"""
                     % (f.index + 1, pts))
    pts = [(mission.label(st), st) for st in mission.stations]
    if tuple(mission.landing) not in [tuple(st) for st in mission.stations]:
        pts.append(("Landing", mission.landing))
    for name, p in pts:
        lo, la = to_wgs84(*p)
        parts.append("<Placemark><name>%s</name><Point><coordinates>%.8f,%.8f,0</coordinates></Point></Placemark>"
                     % (escape(name), lo, la))
    kml = """<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>%s</name>
<Style id="bnd"><LineStyle><color>ff00a5ff</color><width>2</width></LineStyle><PolyStyle><color>3300a5ff</color></PolyStyle></Style>
<Style id="route"><LineStyle><color>ffffff00</color><width>2</width></LineStyle></Style>
%s
</Document></kml>
""" % (escape(mission_title(mission, path)), "\n".join(parts))
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(kml)


GE_COLOURS = ["ff00ffff", "ffff8c1e", "ff3cb44b", "ff3030e6", "ffd8b2f0", "ff00a5ff", "ffffff00", "ffb469ff"]
GE_MAX_FOOTPRINTS = 5000
GE_MAX_VIEWS = 5000


def write_google_earth(mission, path, to_wgs84, max_footprints=GE_MAX_FOOTPRINTS, max_views=GE_MAX_VIEWS, **_):
    """Google Earth file (.kmz) to look at the mission: boundary, mission footprint, each flight
    coloured with its waypoints, every photo where the camera takes it - at its flying height, with
    an arrow for the direction the camera faces, a line to where it looks and a KML camera
    (double-click a photo to see the view) - plus the photo footprints and view pyramids.
    For viewing - fly the drone files (DJI .kmz, .plan, Litchi ...), which take the photos by
    distance or time and so don't list them.

    Heights: with a DEM the file uses absolute heights (launch station ground + height above it);
    without one, heights above the ground."""
    from .footprints import photo_footprints, photo_positions_pitch
    import math
    m = mission
    T = lambda s_: escape(str(s_))
    hu = getattr(m.params, "height_unit", "m")
    dem = getattr(m, "ground", None)
    amode = "absolute" if dem is not None else "relativeToGround"
    zref_of = {f.index: (f.z_ref if dem is not None else 0.0) for f in m.flights}

    def ground_z(x, y, fi):
        if dem is None:
            return 0.0
        try:
            g = dem(x, y)
            return g if g is not None else zref_of.get(fi, 0.0)
        except Exception:
            return zref_of.get(fi, 0.0)

    def ll(x, y):
        lo, la = to_wgs84(x, y)
        return "%.8f,%.8f" % (lo, la)

    def ring(r):
        pts = [ll(x, y) for x, y in r]
        if pts[0] != pts[-1]:
            pts.append(pts[0])
        return " ".join(p + ",0" for p in pts)

    styles = ['<Style id="bnd"><LineStyle><color>ff00a5ff</color><width>2</width></LineStyle>'
              '<PolyStyle><color>2200a5ff</color></PolyStyle></Style>',
              '<Style id="cov"><LineStyle><color>ff00ffff</color><width>1.5</width></LineStyle>'
              '<PolyStyle><fill>0</fill></PolyStyle></Style>',
              '<Style id="stn"><IconStyle><color>ff0000ff</color><scale>1.1</scale><Icon><href>'
              'http://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle></Style>']
    for k, c in enumerate(GE_COLOURS):
        styles.append('<Style id="f%d"><LineStyle><color>%s</color><width>3</width></LineStyle></Style>' % (k, c))
        styles.append('<Style id="p%d"><IconStyle><color>%s</color><scale>0.6</scale><Icon><href>'
                      'http://maps.google.com/mapfiles/kml/shapes/track.png</href></Icon></IconStyle>'
                      '<LabelStyle><scale>0</scale></LabelStyle>'
                      '<LineStyle><color>66%s</color><width>1</width></LineStyle></Style>' % (k, c, c[2:]))
        styles.append('<Style id="v%d"><LineStyle><color>aa%s</color><width>1</width></LineStyle></Style>'
                      % (k, c[2:]))
        styles.append('<Style id="w%d"><IconStyle><color>%s</color><scale>0.6</scale><Icon><href>'
                      'http://maps.google.com/mapfiles/kml/shapes/triangle.png</href></Icon></IconStyle>'
                      '<LabelStyle><scale>0</scale></LabelStyle></Style>' % (k, c))
        styles.append('<Style id="fp%d"><LineStyle><color>%s</color><width>1</width></LineStyle>'
                      '<PolyStyle><color>1a%s</color></PolyStyle></Style>' % (k, c, c[2:]))
    out = []
    out.append('<Folder><name>Mission boundary</name><Placemark><name>Boundary</name><styleUrl>#bnd</styleUrl>'
               '<Polygon><outerBoundaryIs><LinearRing><coordinates>%s</coordinates></LinearRing></outerBoundaryIs>%s'
               '</Polygon></Placemark></Folder>'
               % (ring(m.boundary[0]), "".join('<innerBoundaryIs><LinearRing><coordinates>%s</coordinates>'
                                               '</LinearRing></innerBoundaryIs>' % ring(r) for r in m.boundary[1:])))
    try:
        cov = m.coverage
    except Exception:
        cov = {"rings": []}
    if cov.get("rings"):
        out.append('<Folder><name>Mission footprint (extent of all photos)</name>%s</Folder>' % "".join(
            '<Placemark><name>Footprint</name><styleUrl>#cov</styleUrl><Polygon><outerBoundaryIs><LinearRing>'
            '<coordinates>%s</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>' % ring(r)
            for r in cov["rings"]))
    fl = []
    for f in m.flights:
        k = f.index % len(GE_COLOURS)
        zr = zref_of[f.index]
        line = " ".join("%s,%.2f" % (ll(w.x, w.y), zr + w.alt) for w in f.waypoints)
        wps = "".join('<Placemark><name>%d</name><styleUrl>#w%d</styleUrl><description>Flight %d waypoint %d (%s)'
                      '&lt;br&gt;Height %s above the launch station&lt;br&gt;Speed %.1f m/s</description>'
                      '<Point><altitudeMode>%s</altitudeMode><coordinates>%s,%.2f</coordinates>'
                      '</Point></Placemark>' % (i, k, f.index + 1, i, T(w.kind), T(units.fmt(w.alt, hu, 1, True)),
                                                w.speed, amode, ll(w.x, w.y), zr + w.alt)
                      for i, w in enumerate(f.waypoints))
        fl.append('<Folder><name>Flight %d – %.1f min, %d photos</name>'
                  '<Placemark><name>Flight %d route</name><styleUrl>#f%d</styleUrl><LineString>'
                  '<altitudeMode>%s</altitudeMode><coordinates>%s</coordinates></LineString></Placemark>'
                  '<Folder><name>Waypoints</name><visibility>0</visibility>%s</Folder></Folder>'
                  % (f.index + 1, f.duration_s / 60, f.photos, f.index + 1, k, amode, line,
                     wps.replace("<Placemark>", "<Placemark><visibility>0</visibility>")))
    out.append('<Folder><name>Flights</name>%s</Folder>' % "".join(fl))
    fps = photo_footprints(m)
    pos = photo_positions_pitch(m)                 # same order: (fi, x, y, heading_rad, alt, zref, pitch)
    by = {}
    for p, q in zip(fps, pos):
        p = dict(p, alt=q[4], hd=q[3])
        by.setdefault(p["flight"], []).append(p)
    ph, views, pyr = [], [], []
    for fno in sorted(by):
        k = (fno - 1) % len(GE_COLOURS)
        pts, vls, pys = [], [], []
        for p in by[fno]:
            lo, la = to_wgs84(p["x"], p["y"])
            z = zref_of.get(fno - 1, 0.0) + p["alt"]
            hdg = math.degrees(p["hd"]) % 360.0
            pitch = p.get("pitch_deg", -90.0)
            # where the middle of the image hits the ground
            dep = math.radians(min(90.0, max(1.0, abs(pitch))))
            reach = 0.0 if abs(pitch + 90.0) < 0.5 else min(p["agl_m"] / math.tan(dep), 6.0 * p["agl_m"])
            gx, gy = p["x"] + math.sin(p["hd"]) * reach, p["y"] + math.cos(p["hd"]) * reach
            glo, gla = to_wgs84(gx, gy)
            gz = ground_z(gx, gy, fno - 1)
            pts.append('<Placemark><name>%d</name><styleUrl>#p%d</styleUrl>'
                       '<Style><IconStyle><heading>%.1f</heading></IconStyle></Style>'
                       '<Camera><longitude>%.8f</longitude><latitude>%.8f</latitude><altitude>%.2f</altitude>'
                       '<heading>%.1f</heading><tilt>%.1f</tilt><roll>0</roll><altitudeMode>%s</altitudeMode></Camera>'
                       '<description>Photo %d, flight %d&lt;br&gt;%.7f, %.7f&lt;br&gt;Flying %s above the launch '
                       'station, %s above the ground below the photo&lt;br&gt;Camera facing %.0f deg, tilted %.0f deg '
                       '(-90 = straight down), GSD %.2f cm&lt;br&gt;Footprint %.0f x %.0f m&lt;br&gt;'
                       'Double-click to see the camera view.</description>'
                       '<Point><extrude>1</extrude><altitudeMode>%s</altitudeMode><coordinates>%.8f,%.8f,%.2f'
                       '</coordinates></Point></Placemark>'
                       % (p["n"], k, hdg, lo, la, z, hdg, 90.0 + pitch, amode,
                          p["n"], fno, la, lo, T(units.fmt(p["alt"], hu, 0, True)),
                          T(units.fmt(p["agl_m"], hu, 0, True)), hdg, pitch, p["gsd_cm"],
                          p["across_m"], p["along_m"], amode, lo, la, z))
            vls.append('<Placemark><name>%d</name><styleUrl>#v%d</styleUrl><LineString><altitudeMode>%s'
                       '</altitudeMode><coordinates>%.8f,%.8f,%.2f %.8f,%.8f,%.2f</coordinates></LineString></Placemark>'
                       % (p["n"], k, amode, lo, la, z, glo, gla, gz))
            corners = []
            for cx, cy in p["ring"][:4]:
                clo, cla = to_wgs84(cx, cy)
                corners.append("%.8f,%.8f,%.2f" % (clo, cla, ground_z(cx, cy, fno - 1)))
            apex = "%.8f,%.8f,%.2f" % (lo, la, z)
            pys.append('<Placemark><name>%d</name><visibility>0</visibility><styleUrl>#v%d</styleUrl><MultiGeometry>%s'
                       '<LineString><altitudeMode>%s</altitudeMode><coordinates>%s %s</coordinates></LineString>'
                       '</MultiGeometry></Placemark>'
                       % (p["n"], k, "".join('<LineString><altitudeMode>%s</altitudeMode><coordinates>%s %s</coordinates>'
                                             '</LineString>' % (amode, apex, c_) for c_ in corners),
                          amode, " ".join(corners), corners[0]))
        ph.append('<Folder><name>Flight %d – %d photos</name>%s</Folder>' % (fno, len(by[fno]), "".join(pts)))
        views.append('<Folder><name>Flight %d</name>%s</Folder>' % (fno, "".join(vls)))
        pyr.append('<Folder><name>Flight %d</name><visibility>0</visibility>%s</Folder>' % (fno, "".join(pys)))
    trig = {"distance": "every %.1f m" % m.trigger_m, "timed": "camera timed shot",
            "stop": "stop & shoot"}.get(m.params.photo_trigger, "")
    out.append('<Folder><name>Photo positions (%d, %s)</name><description>Where the camera takes each photo '
               'as planned, at the flying height. The arrow points the way the camera faces; double-click a photo '
               'to see its view. The drone files trigger the camera by distance or time, so they do not list these.'
               '</description>%s</Folder>' % (len(fps), T(trig), "".join(ph)))
    if fps and len(fps) <= max_views:
        out.append('<Folder><name>Camera direction (line to the middle of each image)</name>%s</Folder>'
                   % "".join(views))
        out.append('<Folder><name>Camera view pyramids (tick to show)</name><visibility>0</visibility>%s</Folder>'
                   % "".join(pyr))
    elif fps:
        out.append('<Folder><name>Camera direction lines not included (%d photos, limit %d)</name></Folder>'
                   % (len(fps), max_views))
    if fps and len(fps) <= max_footprints:
        fpx = "".join('<Placemark><name>%d</name><visibility>0</visibility><styleUrl>#fp%d</styleUrl><Polygon>'
                      '<outerBoundaryIs><LinearRing><coordinates>%s</coordinates></LinearRing></outerBoundaryIs>'
                      '</Polygon></Placemark>' % (p["n"], (p["flight"] - 1) % len(GE_COLOURS), ring(p["ring"]))
                      for p in fps)
        out.append('<Folder><name>Photo footprints (tick to show)</name><visibility>0</visibility>%s</Folder>' % fpx)
    elif fps:
        out.append('<Folder><name>Photo footprints not included (%d photos, limit %d)</name></Folder>'
                   % (len(fps), max_footprints))
    st = [(m.label(s_), s_) for s_ in m.stations]
    if tuple(m.landing) not in [tuple(s_) for s_ in m.stations]:
        st.append(("Landing", m.landing))
    out.append('<Folder><name>Launch stations</name>%s</Folder>' % "".join(
        '<Placemark><name>%s</name><styleUrl>#stn</styleUrl><Point><coordinates>%s,0</coordinates></Point></Placemark>'
        % (T(n_), ll(*s_)) for n_, s_ in st))
    kml = ('<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
           '<name>%s</name><open>1</open>%s%s</Document></kml>\n'
           % (T(mission_title(m, path)), "".join(styles), "".join(out)))
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("doc.kml", kml)


def write_geojson(mission, path, to_wgs84, **_):
    feats = [{"type": "Feature", "properties": {"type": "boundary", "area_ha": mission.area_m2 / 1e4},
              "geometry": {"type": "Polygon",
                           "coordinates": [_ring_lonlat(r, to_wgs84) for r in mission.boundary]}}]
    for f in mission.flights:
        feats.append({"type": "Feature",
                      "properties": {"type": "route", "flight": f.index + 1,
                                     "minutes": round(f.duration_s / 60, 1)},
                      "geometry": {"type": "LineString",
                                   "coordinates": [list(to_wgs84(w.x, w.y)) + [w.alt]
                                                   for w in f.waypoints]}})
    with open(path, "w", encoding="utf-8") as fh:
        json.dump({"type": "FeatureCollection", "features": feats}, fh)


def write_csv(mission, path, to_wgs84, flight_index=None, **_):
    with open(path, "w", newline="", encoding="utf-8") as fh:
        wr = csv.writer(fh)
        wr.writerow(["flight", "seq", "kind", "latitude", "longitude", "alt_rel_m",
                     "speed_ms", "photo_dist_m", "camera_pitch_deg", "heading_deg"])
        wps = _flight_wps(mission, flight_index)
        for i, (w, pt, yw) in enumerate(zip(wps, camera_pitches(mission, wps), camera_yaws(wps))):
            lon, lat = to_wgs84(w.x, w.y)
            wr.writerow([w.flight + 1, i, w.kind, "%.8f" % lat, "%.8f" % lon,
                         "%.2f" % w.alt, "%.1f" % w.speed, "%.2f" % w.photo_dist, "%.0f" % pt,
                         "" if yw is None else "%.0f" % yw])


# -------------------------------------------------------------- field brief
FORMATS_BRIEF = ("brief", "brief_pdf")


def brief_content(mission, to_wgs84, path=None):
    """Everything the field brief / mission report shows, as plain text (shared by the
    HTML and PDF writers)."""
    from .logistics import clock
    from .units import fmt as _fmt, mass_fmt as _mfmt
    m = mission
    sc = m.schedule
    lp = sc.params if sc else None
    hu = getattr(m.params, "height_unit", "m")
    mu = getattr(m.params, "mass_unit", "kg")
    stations = []
    for st in m.stations + ([m.landing] if tuple(m.landing) not in [tuple(s) for s in m.stations] else []):
        lo, la = to_wgs84(*st)
        n = sum(1 for f in m.flights if tuple(f.station_start) == tuple(st))
        stations.append([m.label(st), "%.6f, %.6f" % (la, lo), "%d" % n])
    flights = []
    srow = {r.flight: r for r in (sc.rows if sc else [])}
    for f in m.flights:
        r = srow.get(f.index + 1)
        kp = ("%.2f\u2013%.2f" % (f.chainage[0] / 1000, f.chainage[1] / 1000)) if f.chainage else ""
        dl = {x.flight: x for x in (getattr(m, "daylight", None).flights if getattr(m, "daylight", None) else [])}
        flights.append(["%d" % (f.index + 1), "%s \u2192 %s" % (m.label(f.station_start), m.label(f.station_end)),
                        "%s" % (r.battery_set if r else ""),
                        clock(lp.start_time_min + r.start_min) if r else "",
                        clock(lp.start_time_min + r.end_min) if r else "", "%.1f" % (f.duration_s / 60),
                        "%.0f%%" % (f.battery_fraction * 100), "%d" % f.photos, kp,
                        dl[f.index + 1].sun_text if (f.index + 1) in dl else "-",
                        (("battery change mid-line. " if f.ends_midline else "") + (r.note if r else "")).strip()])
    h, mm = divmod(int(m.total_time_s // 60), 60)
    summary = [("Aircraft", m.drone.name), ("Mission", m.params.mission_type),
               ("Area", "%.2f ha" % (m.area_m2 / 1e4)), ("Height", _fmt(m.height_m, hu, 0, True)),
               ("Return-to-home height", _fmt(m.rth_height_m, hu, 0, True)),
               ("Battery-change height", _fmt(m.battery_height_m, hu, 0, True)),
               ("GSD", "%.2f cm/px" % m.gsd_cm), ("Speed", "%.1f m/s" % m.speed_ms),
               ("Photos", "%d" % m.photos), ("Image coverage", "%.2f ha" % (m.coverage["area_m2"] / 1e4)),
               ("Flights", "%d" % len(m.flights)),
               ("Flight time", "%dh %02dm" % (h, mm)),
               ("Usable / battery", "%.1f min" % m.endurance["usable_minutes_still_air"]),
               ("Wind", "%s from %.0f\u00b0" % (units.wind_fmt(m.conditions.wind_speed_ms,
                                                               getattr(m.conditions, "wind_unit", "kn")),
                                                m.conditions.wind_from_deg)),
               ("Temp / payload", "%.0f \u00b0C / %s" % (m.conditions.temperature_c,
                                                          _mfmt(m.conditions.total_payload_kg, mu))),
               ("Accessory power", "%.0f W" % m.conditions.accessory_power_w)]
    if m.centreline:
        summary.insert(3, ("Route", "%.2f km, %d sections" % (sum(
            dist_m(a, b) for a, b in zip(m.centreline[:-1], m.centreline[1:])) / 1000, len(m.sections))))
    dlr = getattr(m, "daylight", None)
    if dlr is not None:
        summary[0:0] = [("Flight date", dlr.date_text)]
        summary += [("Daylight", "%s \u2013 %s" % (_dclock(dlr.sunrise), _dclock(dlr.sunset)) if dlr.sunrise is not None
                     else dlr.daylight_text),
                    ("Civil twilight", "%s \u2013 %s" % (_dclock(dlr.dawn), _dclock(dlr.dusk))),
                    ("Best light (sun \u2265 %.0f\u00b0)" % dlr.min_sun_deg,
                     ("%s \u2013 %s" % (_dclock(dlr.best[0]), _dclock(dlr.best[1]))) if dlr.best
                     else "never (max %.0f\u00b0)" % dlr.max_elev)]
    if sc:
        summary += [("On site", "%s \u2013 %s (%.1f h)" % (clock(lp.start_time_min),
                                                         clock(lp.start_time_min + sc.total_min), sc.total_min / 60)),
                    ("Battery sets", "%d (recommended %d)" % (lp.battery_sets, sc.recommended_sets)),
                    ("Charge waiting", "%.0f min" % sc.waiting_min)]
    payload = None
    c = m.conditions
    if c.items or c.payload_kg:
        rows = [[i.name, _mfmt(i.mass_kg, mu), ("%.0f W" % i.power_w) if i.power_w else "-"] for i in c.items]
        if c.payload_kg:
            rows.append(["Other (unlisted)", _mfmt(c.payload_kg, mu), "-"])
        e = m.endurance
        payload = {"rows": rows, "total": ["Total", _mfmt(c.total_payload_kg, mu), "%.0f W" % c.accessory_power_w],
                   "note": "Take-off mass %.2f kg (limit %.2f kg payload). Usable endurance %.1f min per battery; "
                           "%.1f min without accessory power." % (e["take_off_mass_kg"], m.drone.max_payload_kg,
                                                                   e["usable_minutes_still_air"],
                                                                   e.get("minutes_without_accessories", 0))}
    terrain = None
    rep = getattr(m, "terrain", None)
    if rep is not None:
        rows = [["Low clearance" if i.kind == "low" else "Obstacle" if i.kind == "obstacle" else "Above height limit",
                 "%d" % i.flight, ("%.3f" % (i.kp / 1000)) if i.kp is not None else "", "%.0f m" % i.value_m,
                 "%.0f" % i.ground_m, "%.0f" % i.alt_amsl] for i in rep.issues[:40]]
        terrain = {"text": rep.text(hu), "rows": rows}
    sub = ("%s \u00b7 flight date %s \u00b7 prepared %s" % (m.drone.name, dlr.date.strftime("%a %d %b %Y"),
                                                           time.strftime("%d %b %Y")) if dlr is not None
           else "%s, %s" % (m.drone.name, time.strftime("%d %b %Y")))
    airspace = None
    ar = getattr(m, "airspace", None)
    if ar is not None:
        summary.insert(1 if dlr is not None else 0, ("Airspace", ar.summary))
        order = ("inside", "below", "near", "above")
        rows = []
        for hh in sorted(ar.hits, key=lambda q: order.index(q.status)):
            a = hh.airspace
            rows.append([{"inside": "INSIDE", "below": "Below floor", "near": "Nearby", "above": "Above"}[hh.status],
                         a.name, a.label, a.limits_text, ", ".join(str(x) for x in hh.flights[:12]) or "-",
                         hh.message.split(": ", 1)[-1] if hh.status == "inside" else
                         ("%.0f m from the mission" % hh.min_dist_m if hh.status == "near" else hh.message)])
        airspace = {"summary": ar.summary, "rows": rows, "sources": ", ".join(ar.sources) or "-",
                    "note": "Checked against %d airspace(s) from %s along every flight path. Not an authoritative "
                            "source - confirm with an approved airspace app / authority and check NOTAMs before "
                            "flight." % (ar.checked, ", ".join(ar.sources) or "-")}
    return {"title": mission_title(m, path), "sub": sub, "airspace": airspace,
            "summary": summary, "stations": stations, "flights": flights, "payload": payload,
            "terrain": terrain, "warnings": (["Edited after planning: " + "; ".join(m.edits)] if m.edits else [])
            + list(m.warnings),
            "check": "Check airspace, NOTAMs, weather and the mission preview in the flight app before each flight."}


STATION_HEAD = ["Station", "Lat, Lon (WGS84)", "Flights launched"]
FLIGHT_HEAD = ["#", "Launch \u2192 land", "Set", "Start", "End", "Min", "Battery", "Photos", "KP (km)", "Sun",
               "Notes", "Done"]


def _dclock(v):
    from .daylight import clock
    return clock(v)
AIRSPACE_HEAD = ["Status", "Airspace", "Class / type", "Limits", "Flights", "What it means"]
TERRAIN_HEAD = ["Issue", "Flight", "KP (km)", "Clearance / AGL", "Ground m AMSL", "Aircraft m AMSL"]


def write_brief(mission, path, to_wgs84, background=None, kp_interval=None, **_):
    """Printable field sheet (HTML): summary, map, stations, battery schedule, checks."""
    m = mission
    esc = escape
    d = brief_content(m, to_wgs84, path)
    tr = lambda cells, tag="td": "<tr>%s</tr>" % "".join("<%s>%s</%s>" % (tag, esc(c), tag) for c in cells)
    st_rows = "".join("<tr><td><b>%s</b></td><td>%s</td><td>%s</td></tr>" % tuple(esc(c) for c in r)
                      for r in d["stations"])
    fl_rows = "".join("<tr>%s<td>&#9744;</td></tr>" % "".join("<td>%s</td>" % esc(c) for c in r)
                      for r in d["flights"])
    warn = "".join("<li>%s</li>" % esc(w) for w in d["warnings"])
    cards = "".join("<div class=c><span>%s</span><b>%s</b></div>" % (esc(k), esc(v)) for k, v in d["summary"])
    payload = ""
    if d["payload"]:
        p = d["payload"]
        payload = ("<h2>Payload</h2><table>%s%s%s</table><div style='color:#6b7280;margin-top:4px'>%s</div>"
                   % (tr(["Item", "Weight", "Power"], "th"), "".join(tr(r) for r in p["rows"]),
                      tr(p["total"], "th"), esc(p["note"])))
    terrain = ""
    if d["terrain"]:
        from .terrain import svg_profile
        t = d["terrain"]
        table = ("<table>%s%s</table>" % (tr(TERRAIN_HEAD, "th"), "".join(tr(r) for r in t["rows"]))) if t["rows"] else ""
        svg = svg_profile(m.profile, unit=getattr(m.params, "height_unit", "m")) if getattr(m, "profile", None) else ""
        terrain = ("<h2>Terrain (DEM)</h2><div style='font-family:monospace;font-size:12px'>%s</div>%s%s"
                   % (esc(t["text"]).replace("\n", "<br>"), table,
                      ("<div style='margin-top:8px'>%s</div>" % svg) if svg else ""))
    html = """<!doctype html><html><head><meta charset="utf-8"><title>Field brief - %(name)s</title>
<style>
h2.map{break-before:auto}svg{break-inside:avoid}
body{font:13px/1.4 -apple-system,Segoe UI,Roboto,sans-serif;margin:24px;color:#1f2937}
h1{font-size:20px;margin:0 0 4px}h2{font-size:15px;margin:22px 0 6px;border-bottom:2px solid #0e7490;padding-bottom:2px}
.g{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:6px}
.c{border:1px solid #d1d5db;border-radius:6px;padding:6px 8px}.c span{display:block;color:#6b7280;font-size:11px}
table{border-collapse:collapse;width:100%%}th,td{border:1px solid #d1d5db;padding:4px 6px;text-align:left;vertical-align:top}
th{background:#ecfeff}ul{margin:4px 0;padding-left:18px}.w li{color:#b45309}
@media print{body{margin:10mm}h2{break-after:avoid}}
</style></head><body>
<h1>%(name)s</h1><div style="color:#6b7280">Drone mission field brief &middot; %(sub)s</div>
<h2>Summary</h2><div class=g>%(cards)s</div>
<h2>Mission map</h2>%(map)s
%(payload)s
%(airspace)s
<h2>Launch stations</h2><table>%(st_head)s%(st)s</table>
<h2>Flights &amp; battery plan</h2>
<table>%(fl_head)s%(fl)s</table>
%(terrain)s
<h2>Warnings &amp; checks</h2><ul class=w>%(warn)s<li style="color:#1f2937">%(check)s</li></ul>
</body></html>""" % dict(name=esc(d["title"]), cards=cards, sub=esc(d["sub"]),
                         map=_brief_map(m, background, kp_interval), st_head=tr(STATION_HEAD, "th"),
                         st=st_rows, fl_head=tr(FLIGHT_HEAD, "th"), fl=fl_rows, warn=warn,
                         terrain=terrain, payload=payload, check=esc(d["check"]),
                         airspace=(("<h2>Airspace</h2><p><b>%s</b></p><table>%s%s</table><div style='color:#6b7280;"
                                    "margin-top:4px'>%s</div>" % (esc(d["airspace"]["summary"]),
                                                                  tr(AIRSPACE_HEAD, "th"),
                                                                  "".join(tr(r) for r in d["airspace"]["rows"]),
                                                                  esc(d["airspace"]["note"])))
                                   if d["airspace"] else ""))
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(html)


def write_brief_pdf(mission, path, to_wgs84, background=None, kp_interval=None, **_):
    """The field brief as a PDF (opens anywhere, prints on A4)."""
    from .pdfreport import write_report_pdf
    write_report_pdf(mission, path, to_wgs84, background=background, kp_interval=kp_interval)


def dist_m(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def mission_title(mission, path=None):
    name = (getattr(mission.params, "mission_name", "") or "").strip()
    if name:
        return name
    return os.path.splitext(os.path.basename(path))[0] if path else "Drone mission"


def _brief_map(m, background=None, kp_interval=None):
    """Overview map (+ zoomed section maps for multi-station routes).
    background: PNG bytes for the overview, or a callable (extent, (w, h)) -> PNG
    bytes used for the overview and every section map."""
    from .briefmap import svg_map, legend_html, section_maps, map_view
    try:
        fn = background if callable(background) else None
        view = map_view(m, 900)
        bg = fn(view[0], (900, view[1])) if fn else background
        html = svg_map(m, 900, bg, kp_interval, mission_title(m), view) + legend_html(m)
        if m.centreline and len(m.stations) > 1:
            html += section_maps(m, 440, fn)
        return html
    except Exception as e:                       # never lose the brief because of the map
        return "<p style='color:#b45309'>Map could not be drawn: %s</p>" % escape(str(e))
