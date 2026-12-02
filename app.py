#!/usr/bin/env python3
"""
app.py - CANSentinel local web UI.

A browser front-end for the whole offline toolkit, so you can work the pipeline
without the command line:

    Log explorer -> Find control -> Counter & checksum -> Profile -> Replay

It runs entirely on your machine (binds 127.0.0.1) and is strictly READ-ONLY:
it never opens a CAN interface and never transmits. It only reads logs you load,
and the Replay/immobilizer tab is a pure simulation over a recorded log. Nothing
leaves your PC.

Run:
    pip install -r requirements.txt
    python app.py                 # http://127.0.0.1:5000
    PORT=5050 python app.py       # use another port (e.g. if 5000 is busy)

Every endpoint is a thin wrapper over the same functions the CLI tools use
(find_events, checksum_counter, vehicle_profile, live_decode, immobilizer), so
results match the command line exactly.
"""
from __future__ import annotations

import json
import os
import tempfile
import time
import uuid

import numpy as np
from flask import Flask, request, jsonify, render_template, send_file

import find_events as fe
import checksum_counter as cc
import vehicle_profile as vp
import live_decode as ld
import immobilizer as imo
import find_continuous as fc
import find_gears as fg
import tx
from canlink.bus import BusManager
from canlink.drivers import create_driver, list_serial_ports
from canlink.drivers.base import DriverError

app = Flask(__name__)

UPLOAD_DIR = os.path.join(tempfile.gettempdir(), "cansentinel_uploads")
os.makedirs(UPLOAD_DIR, exist_ok=True)
LOGS: dict[str, str] = {}   # token -> saved path


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------

def _save_upload(file_storage) -> str:
    token = uuid.uuid4().hex[:12]
    safe = os.path.basename(file_storage.filename or "log.csv")
    path = os.path.join(UPLOAD_DIR, f"{token}_{safe}")
    file_storage.save(path)
    LOGS[token] = path
    return token


def _id_table(path: str):
    frames = fe.load_log(path)
    series = fe.build_series(frames)
    ids = []
    for cid in sorted(series):
        s = series[cid]
        cyc = float(np.median(np.diff(s.t)) * 1000) if s.t.size > 1 else 0.0
        ids.append({"id": f"0x{cid:X}", "frames": s.n, "dlc": s.length,
                    "cycle_ms": round(cyc, 1)})
    return len(frames), len(series), ids


def _log_meta(path: str) -> dict:
    """Best-effort capture header for JSON logs: make/model/year/action and the
    recorded press labels, so you can see what the log is and what you did.

    Only dict-shaped JSON captures carry a header; bare-list JSON, JSON-lines
    and CSV/candump logs have none, so this returns {} for them.
    """
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            raw = fh.read()
    except OSError:
        return {}
    if not raw.lstrip().startswith("{"):
        return {}
    try:
        doc = json.loads(raw)
    except ValueError:
        return {}
    if not isinstance(doc, dict):
        return {}
    meta = doc.get("meta") if isinstance(doc.get("meta"), dict) else {}
    out: dict = {}
    for k in ("make", "model", "year", "action"):
        v = (meta or {}).get(k)
        if v in (None, ""):
            v = doc.get(k)
        if v not in (None, ""):
            out[k] = v
    presses = doc.get("presses")
    if isinstance(presses, list) and presses:
        out["presses"] = len(presses)
        labels = [p.get("label") for p in presses
                  if isinstance(p, dict) and p.get("label")]
        if labels:
            out["press_labels"] = labels[:8]
    if doc.get("saved"):
        out["saved"] = doc.get("saved")
    return out


def _as_float(d: dict, key: str, default: float) -> float:
    try:
        return float(d.get(key))
    except (TypeError, ValueError):
        return default


# ---------------------------------------------------------------------------
# upload / log explorer
# ---------------------------------------------------------------------------

@app.post("/api/upload")
def upload():
    if "file" not in request.files:
        return jsonify(error="no file"), 400
    f = request.files["file"]
    if not f.filename:
        return jsonify(error="empty filename"), 400
    try:
        token = _save_upload(f)
        nframes, nids, ids = _id_table(LOGS[token])
        return jsonify(token=token, filename=f.filename, frames=nframes,
                       n_ids=nids, ids=ids, meta=_log_meta(LOGS[token]))
    except Exception as e:
        return jsonify(error=f"could not read log: {e}"), 400


@app.post("/api/inspect")
def inspect_id():
    """Watch one CAN ID in a loaded log: per-byte change count, distinct
    values, and a timeline of every value change. Made for the identify loop
    — shift gear / press button, then see which byte flipped."""
    d = request.get_json(force=True) or {}
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    want = (d.get("id") or "").strip()
    if not want:
        return jsonify(error="pick a CAN ID (e.g. 0x118)"), 400
    try:
        cid = int(want, 16) if want.lower().startswith("0x") else int(want, 0)
    except ValueError:
        return jsonify(error=f"bad id {want!r}"), 400
    try:
        frames = fe.load_log(LOGS[token])
        series = fe.build_series(frames)
    except Exception as e:
        return jsonify(error=str(e)), 400
    if cid not in series:
        return jsonify(error=f"ID 0x{cid:X} not in this log"), 404
    s = series[cid]
    t0 = float(s.t[0]) if s.t.size else 0.0
    cyc = float(np.median(np.diff(s.t)) * 1000) if s.t.size > 1 else 0.0
    max_events = 40
    bytes_out = []
    for b in range(s.length):
        col = s.payload[:, b].astype(np.int64)
        uniq = [int(x) for x in np.unique(col)]
        idxs = np.where(np.diff(col) != 0)[0] + 1
        n_chg = int(idxs.size)
        n = int(col.size)
        change_frac = n_chg / max(1, n - 1)
        if len(uniq) == 1:
            kind = "constant"
        elif fe._byte_is_counter(col) or (change_frac > 0.8 and len(uniq) >= 8):
            kind = "counter"
        elif 2 <= len(uniq) <= 8 and change_frac <= 0.25:
            kind = "held"          # gear / lock / mode — what you want
        else:
            kind = "noisy"
        events = []
        if n:
            events.append({
                "t": 0.0,
                "value": f"0x{int(col[0]):02X}",
                "bin": f"{int(col[0]):08b}",
            })
        show = idxs if idxs.size <= max_events else idxs[:max_events]
        for i in show:
            v = int(col[i])
            events.append({
                "t": round(float(s.t[i]) - t0, 3),
                "value": f"0x{v:02X}",
                "bin": f"{v:08b}",
            })
        truncated = int(idxs.size - show.size) if idxs.size > max_events else 0
        bytes_out.append({
            "byte": b,
            "kind": kind,
            "changes": n_chg,
            "distinct": len(uniq),
            "values": [f"0x{v:02X}" for v in uniq[:16]],
            "timeline": events,
            "truncated": truncated,
        })
    # interesting first: held → noisy → counter → constant
    order = {"held": 0, "noisy": 1, "counter": 2, "constant": 3}
    bytes_out.sort(key=lambda x: (order.get(x["kind"], 9), x["byte"]))
    return jsonify(
        id=f"0x{cid:X}", frames=int(s.n), dlc=int(s.length),
        cycle_ms=round(cyc, 1), bytes=bytes_out,
    )


# ---------------------------------------------------------------------------
# find a control  (find_events, incl. the human-cadence filter)
# ---------------------------------------------------------------------------

@app.post("/api/find")
def find():
    d = request.get_json(force=True)
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    baseline = LOGS.get(d.get("baseline_token")) if d.get("baseline_token") else None
    try:
        events = int(d["events"]) if d.get("events") not in (None, "", "auto") else None
    except (ValueError, TypeError):
        events = None
    mode = d.get("mode", "auto")
    only = fe._parse_id_list(d.get("only_ids") or None)
    min_gap = _as_float(d, "min_gap", 0.30)
    settle_gap = _as_float(d, "settle_gap", 1.0)
    drop = bool(d.get("drop_implausible"))
    try:
        cands = fe.analyze(trace=LOGS[token], n_events=events, event_times_path=None,
                           baseline=baseline, tol=0.5, mode=mode, idle_frac_max=0.2,
                           only_ids=only, exclude_ids=None, top=12,
                           min_gap=min_gap, settle_gap=settle_gap,
                           drop_implausible=drop)
    except Exception as e:
        return jsonify(error=str(e)), 400
    out = []
    for c in cands:
        if c.bit is not None:
            loc = f"byte {c.byte}, bit {c.bit}"
            start = c.byte * 8 + c.bit
            codes = ""
        else:
            loc = f"byte {c.byte}"
            start = c.byte * 8
            codes = ", ".join(f"0x{v:02X}" for v in c.active_values[:8])
        out.append({
            "id": f"0x{c.can_id:X}", "kind": c.kind, "loc": loc,
            "start_bit": start, "idle": c.idle, "codes": codes,
            "count": c.count, "score": round(c.score, 3), "detail": c.detail,
        })
    return jsonify(candidates=out)


# ---------------------------------------------------------------------------
# rolling counter + checksum  (checksum_counter)
# ---------------------------------------------------------------------------

@app.post("/api/checksum")
def checksum():
    d = request.get_json(force=True)
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    try:
        frames = fe.load_log(LOGS[token])
        series = fe.build_series(frames)
    except Exception as e:
        return jsonify(error=str(e)), 400
    want = d.get("id")
    if want:
        try:
            cid = int(want, 16)
        except ValueError:
            return jsonify(error=f"bad id {want!r}"), 400
        if cid not in series:
            return jsonify(error=f"ID {want} not in log"), 400
        targets = [cid]
    else:
        targets = sorted(series)
    results = []
    for cid in targets:
        s = series[cid]
        counters = cc.detect_counters(s.payload)
        cset = {h.byte for h in counters}
        checks = cc.detect_checksum(s.payload, cset)
        best = checks[0] if checks else None
        results.append({
            "id": f"0x{cid:X}", "frames": s.n, "dlc": s.length,
            "counters": [f"byte {h.byte} {h.part} (0..{h.modulus-1}, {h.match*100:.0f}%)"
                         for h in counters],
            "checksum": (best.formula if best else None),
            "checksum_algo": (best.algo if best else None),
            "checksum_match": (round(best.match * 100, 1) if best else None),
            "confirmed": bool(best and best.match >= 0.999),
        })
    return jsonify(results=results)


# ---------------------------------------------------------------------------
# vehicle profile  (vehicle_profile)
# ---------------------------------------------------------------------------

@app.get("/api/profile/example")
def profile_example():
    return jsonify(profile=vp.EXAMPLE_PROFILE)


@app.post("/api/profile/validate")
def profile_validate():
    d = request.get_json(force=True)
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    profile = d.get("profile")
    if not isinstance(profile, dict):
        return jsonify(error="profile must be a JSON object"), 400
    try:
        results, score, verdict = vp.validate(LOGS[token], profile)
    except Exception as e:
        return jsonify(error=str(e)), 400
    return jsonify(
        score=round(score, 3), verdict=verdict,
        signals=[{"name": r.name, "role": r.role, "ok": r.ok, "detail": r.detail}
                 for r in results],
    )


# ---------------------------------------------------------------------------
# replay / immobilizer simulation  (live_decode + immobilizer)
# ---------------------------------------------------------------------------

@app.get("/api/replay/example")
def replay_example():
    # live_decode uses a decode profile (signals carry "maps_to"); this is the
    # shape replay / the immobilizer sim expect, distinct from the validate
    # profile above.
    return jsonify(profile=ld._TEST_PROFILE)


@app.post("/api/replay")
def replay():
    d = request.get_json(force=True)
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    profile = d.get("profile")
    if not isinstance(profile, dict):
        return jsonify(error="profile must be a JSON object"), 400
    try:
        frames = list(ld.frames_from_log(LOGS[token]))
    except Exception as e:
        return jsonify(error=str(e)), 400

    speeds: list[float] = []
    gears: set[str] = set()
    ign = 0
    nt = 0
    buttons: list[dict] = []
    t0 = t1 = None
    try:
        for st in ld.replay_states(frames, profile):
            nt += 1
            if t0 is None:
                t0 = st.t
            t1 = st.t
            if st.speed_kmh is not None:
                speeds.append(st.speed_kmh)
            if st.gear:
                gears.add(st.gear)
            if st.ignition_on:
                ign += 1
            if st.button and len(buttons) < 60:
                buttons.append({"t": round(st.t - t0, 3), "button": st.button})
    except Exception as e:
        return jsonify(error=f"decode failed: {e}"), 400

    base = t0 or 0.0
    summary = {
        "ticks": nt,
        "span_s": round((t1 - t0), 3) if (t0 is not None and t1 is not None) else 0,
        "speed_min": (round(min(speeds), 2) if speeds else None),
        "speed_max": (round(max(speeds), 2) if speeds else None),
        "gears": sorted(gears),
        "ignition_on_ticks": ign,
        "buttons": buttons,
    }
    out = {"summary": summary}

    if d.get("immobilizer"):
        code = d.get("code")
        if isinstance(code, str):
            code = [c.strip() for c in code.split(",") if c.strip()]
        code = code or []
        inh = profile.get("inhibit", {}) or {}
        method = {"type": inh.get("type") or inh.get("method") or "physical", **inh}
        cfg = imo.ImmobilizerConfig(code=code, inhibit_method=method)
        try:
            _im, act, transitions, btns = ld.run_immobilizer(frames, profile, cfg)
        except Exception as e:
            return jsonify(error=f"immobilizer sim failed: {e}"), 400
        out["immobilizer"] = {
            "code": code,
            "final_state": transitions[-1][1] if transitions else None,
            "inhibit_asserted": act.asserted,
            "transitions": [{"t": round(t - base, 3), "state": s, "info": info}
                            for (t, s, info) in transitions][:100],
            "actions": [{"t": round(t - base, 3), "action": a, "method": m}
                        for (t, a, m) in act.log][:100],
            "buttons": [{"t": round(t - base, 3), "button": b} for (t, b) in btns][:100],
        }
    return jsonify(**out)


# ---------------------------------------------------------------------------
# continuous signals  (find_continuous)  - the standstill-gate speed finder
# ---------------------------------------------------------------------------

@app.post("/api/continuous")
def continuous():
    d = request.get_json(force=True)
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    only = fe._parse_id_list(d.get("only_ids") or None)
    try:
        cands = fc.analyze(LOGS[token], reference_path=None, top=12, only_ids=only)
    except Exception as e:
        return jsonify(error=str(e)), 400
    out = [{
        "id": f"0x{c.can_id:X}", "byte": c.start_bit // 8, "width": c.width,
        "endian": c.endian, "signed": c.signed,
        "vmin": round(c.vmin, 1), "vmax": round(c.vmax, 1),
        "score": round(c.score, 3), "detail": c.detail,
    } for c in cands]
    return jsonify(candidates=out)


# ---------------------------------------------------------------------------
# gear selector  (find_gears)  - the park-gate finder
# ---------------------------------------------------------------------------

@app.post("/api/gear")
def gear():
    d = request.get_json(force=True)
    token = d.get("token")
    if token not in LOGS:
        return jsonify(error="load a log first"), 400
    only = fe._parse_id_list(d.get("only_ids") or None)
    try:
        positions = int(d["positions"]) if d.get("positions") not in (None, "", "auto") else None
    except (ValueError, TypeError):
        positions = None
    try:
        cands = fg.analyze(LOGS[token], positions=positions, top=12, only_ids=only)
    except Exception as e:
        return jsonify(error=str(e)), 400
    out = [{
        "id": f"0x{c.can_id:X}", "byte": c.byte, "bit": c.bit, "width": c.width,
        "start_bit": c.byte * 8 + c.bit,
        "values": [f"0x{v:X}" for v in c.values],
        "dwells": c.n_dwells, "score": round(c.score, 3), "detail": c.detail,
    } for c in cands]
    return jsonify(candidates=out)


# ---------------------------------------------------------------------------
# live capture (canlink) - connect, monitor, record -> auto-load into analysis
#   READ-ONLY layer: listen-only by default, no TX exposed here.
# ---------------------------------------------------------------------------

CAPS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "caps")
os.makedirs(CAPS_DIR, exist_ok=True)

_bus = BusManager()
_record: dict = {"active": False, "meta": {}}
_tx: dict = {"enabled": False, "estop": False}


def _tx_guard():
    if _tx["estop"]:
        raise DriverError("Emergency stop is latched.")
    if not _tx["enabled"]:
        raise DriverError("Transmit is disabled (safety gate).")


_bus.transmit_guard = _tx_guard


def _capture_filename(meta: dict) -> str:
    """e.g. LandRover_Defender_2026_Parking_x4_20261106_143000.json."""
    parts = [str(meta.get(k) or "").strip() for k in ("make", "model", "year")]
    stem = "_".join([p for p in parts if p] + [str(meta.get("action") or "capture").strip() or "capture"])
    if meta.get("count"):
        stem += f"_x{meta['count']}"
    safe = "".join(c if (c.isalnum() or c in "-_") else "_" for c in stem).strip("_") or "capture"
    return f"{safe}_{time.strftime('%Y%m%d_%H%M%S')}.json"


def _capture_doc(frames, meta: dict) -> dict:
    count = meta.get("count")
    presses = [{"label": meta.get("action") or "action"} for _ in range(count)] if count else []
    return {
        "type": "live",
        "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
        "meta": {k: meta.get(k, "") for k in ("make", "model", "year", "action")},
        "presses": presses,
        "frame_count": len(frames),
        "frames": [f.to_dict() for f in frames],
    }


@app.get("/api/live/ports")
def live_ports():
    return jsonify(ports=list_serial_ports())


@app.get("/api/live/status")
def live_status():
    out = {"connected": _bus.connected, "recording": _record["active"]}
    if _bus.connected:
        st = _bus.status()
        out.update(rx=st.get("rx"), seq=st.get("seq"),
                   driver=(st.get("driver") or {}).get("name"))
    return jsonify(out)


@app.post("/api/live/connect")
def live_connect():
    body = request.get_json(force=True, silent=True) or {}
    listen_only = bool(body.get("listen_only", True))
    cfg = {
        "driver": body.get("driver", "simulator"),
        "bitrate": int(body.get("bitrate", 500000)),
        "fd": bool(body.get("fd", True)),
        "fd_channel": int(body.get("channel", 1)),
        "fd_listen_only": listen_only,
        "mar_channel": int(body.get("channel", 0)),
        "mar_listen_only": listen_only,
        "mode": "silent" if listen_only else "normal",
        "serial_port": body.get("serial_port", ""),
        "pythoncan_interface": body.get("pythoncan_interface", "socketcan"),
        "pythoncan_channel": body.get("pythoncan_channel", "can0"),
    }
    try:
        if _bus.connected:
            _bus.disconnect()
        _bus.connect(create_driver(cfg))
    except DriverError as e:
        return jsonify(error=str(e)), 400
    except Exception as e:
        return jsonify(error=f"connect failed: {e}"), 400
    return jsonify(ok=True, connected=True, driver=(_bus.status().get("driver") or {}))


@app.post("/api/live/disconnect")
def live_disconnect():
    _record["active"] = False
    try:
        _bus.stop_capture()
    except Exception:
        pass
    _bus.disconnect()
    return jsonify(ok=True, connected=False)


@app.get("/api/live/frames")
def live_frames():
    if not _bus.connected:
        return jsonify(frames=[], seq=0, connected=False)
    since = int(request.args.get("since", 0))
    return jsonify(frames=_bus.snapshot(limit=200, since_seq=since),
                   seq=_bus.current_seq, connected=True, recording=_record["active"])


@app.post("/api/live/sim/trigger")
def live_sim_trigger():
    drv = _bus.driver
    if drv is None or not hasattr(drv, "inject"):
        return jsonify(error="Trigger is only available on the simulator."), 409
    drv.inject((request.get_json(force=True, silent=True) or {}).get("event", ""))
    return jsonify(ok=True)


@app.post("/api/live/record/start")
def live_record_start():
    if not _bus.connected:
        return jsonify(error="Connect to a bus first."), 409
    body = request.get_json(force=True, silent=True) or {}
    meta = {k: (body.get(k) or "") for k in ("make", "model", "year", "action")}
    try:
        meta["count"] = int(body["count"]) if body.get("count") not in (None, "") else None
    except (ValueError, TypeError):
        meta["count"] = None
    _record["meta"] = meta
    _bus.start_capture()
    _record["active"] = True
    return jsonify(ok=True, recording=True)


@app.post("/api/live/record/stop")
def live_record_stop():
    if not _record["active"]:
        return jsonify(error="Not recording."), 409
    frames = _bus.stop_capture()
    _record["active"] = False
    meta = dict(_record["meta"])
    doc = _capture_doc(frames, meta)
    name = _capture_filename(meta)
    # keep the file, exactly like before
    with open(os.path.join(CAPS_DIR, name), "w", encoding="utf-8") as fh:
        json.dump(doc, fh)
    # auto-load: register as the current analysis log (no manual download/upload)
    token = uuid.uuid4().hex[:12]
    up_path = os.path.join(UPLOAD_DIR, f"{token}_{name}")
    with open(up_path, "w", encoding="utf-8") as fh:
        json.dump(doc, fh)
    LOGS[token] = up_path
    try:
        nframes, nids, ids = _id_table(up_path)
    except Exception as e:
        return jsonify(error=f"Capture saved as {name} but could not be analyzed: {e}"), 400
    return jsonify(ok=True, token=token, filename=name,
                   frames=nframes, n_ids=nids, ids=ids, meta=_log_meta(up_path))


@app.get("/api/live/download")
def live_download():
    path = LOGS.get(request.args.get("token", ""))
    if not path or not os.path.exists(path):
        return jsonify(error="unknown capture"), 404
    name = os.path.basename(path).split("_", 1)[-1]
    return send_file(path, as_attachment=True, download_name=name,
                     mimetype="application/json")


# ---------------------------------------------------------------------------
# transmit / bench test (tx) - the ONLY path that sends. Gated: OFF by default,
#   denylist-protected (diag/UDS IDs blocked), emergency stop, rate/size limited.
# ---------------------------------------------------------------------------

@app.get("/api/tx/status")
def tx_status():
    return jsonify(enabled=_tx["enabled"], estop=_tx["estop"], connected=_bus.connected,
                   floor_ms=tx.PERIOD_MS_FLOOR, max_count=tx.REPEAT_CEILING)


@app.post("/api/tx/enable")
def tx_enable():
    on = bool((request.get_json(force=True, silent=True) or {}).get("enabled"))
    _tx["enabled"] = on
    if on:
        _tx["estop"] = False
    return jsonify(ok=True, enabled=_tx["enabled"], estop=_tx["estop"])


@app.post("/api/tx/estop")
def tx_estop():
    _tx["estop"] = True
    _tx["enabled"] = False
    return jsonify(ok=True, enabled=False, estop=True)


@app.post("/api/tx/send")
def tx_send():
    from canlink.denylist import is_denied, reason
    from canlink.frame import CanFrame
    if not _bus.connected:
        return jsonify(error="Connect to a bus first (Live tab)."), 409
    if _tx["estop"]:
        return jsonify(error="Emergency stop is latched. Re-enable to resume."), 403
    if not _tx["enabled"]:
        return jsonify(error="Transmit is OFF. Flip the enable switch first (safety gate)."), 403
    d = request.get_json(force=True, silent=True) or {}
    try:
        cid = int(str(d.get("id", "")).strip().lower().replace("0x", ""), 16)
    except ValueError:
        return jsonify(error="Enter a hex ID like 0x158."), 400
    try:
        base = bytearray.fromhex(str(d.get("data", "")).replace(" ", ""))
    except ValueError:
        return jsonify(error="Data must be hex bytes, e.g. 11 11 01 01 ..."), 400
    ext = bool(d.get("ext"))
    if is_denied(cid, ext):
        return jsonify(error="TX refused: " + reason(cid, ext)), 403
    count = max(1, min(int(d.get("count", 1) or 1), tx.REPEAT_CEILING))
    interval = max(tx.PERIOD_MS_FLOOR, float(d.get("interval_ms", 50) or 50))
    if count * interval > tx.DURATION_MS_CEILING:
        return jsonify(error=f"Burst too long (>{tx.DURATION_MS_CEILING // 1000}s). Use fewer frames or a shorter interval."), 400
    plan = None
    tok = d.get("checksum_token")
    if tok and tok in LOGS:
        plan, _ = tx.crack_id(LOGS[tok], cid)
    sent = []
    for i in range(count):
        if _tx["estop"]:
            break
        data = bytearray(base)
        if plan is not None:
            plan.apply(data, i)
        try:
            _bus.send(CanFrame(can_id=cid, data=bytes(data), is_extended=ext, direction="tx"))
        except Exception as e:
            return jsonify(error=f"Send failed: {e}", sent=sent), 400
        sent.append(" ".join("%02X" % b for b in data))
        if i < count - 1:
            time.sleep(interval / 1000.0)
    return jsonify(ok=True, id="0x%X" % cid, count=len(sent), interval_ms=interval,
                   checksum=(plan.describe() if plan else "none"), sent=sent)


@app.post("/api/tx/sequence")
def tx_sequence():
    """Send several different frames in order, each separated by a fixed delay."""
    from canlink.denylist import is_denied, reason
    from canlink.frame import CanFrame
    if not _bus.connected:
        return jsonify(error="Connect to a bus first (Live tab)."), 409
    if _tx["estop"]:
        return jsonify(error="Emergency stop is latched. Re-enable to resume."), 403
    if not _tx["enabled"]:
        return jsonify(error="Transmit is OFF. Flip the enable switch first (safety gate)."), 403
    d = request.get_json(force=True, silent=True) or {}
    ext = bool(d.get("ext"))
    delay = max(tx.PERIOD_MS_FLOOR, float(d.get("delay_ms", 50) or 50))
    repeat = max(1, min(int(d.get("repeat", 1) or 1), 100))

    seq = []
    for item in (d.get("frames") or []):
        if isinstance(item, dict):
            ids, datas = item.get("id", ""), item.get("data", "")
        else:
            toks = str(item).split(None, 1)
            ids, datas = (toks[0] if toks else ""), (toks[1] if len(toks) > 1 else "")
        if not str(ids).strip():
            continue
        try:
            cid = int(str(ids).strip().lower().replace("0x", ""), 16)
        except ValueError:
            return jsonify(error=f"Bad ID {ids!r} (use hex, e.g. 0x158)."), 400
        try:
            data = bytearray.fromhex(str(datas).replace(" ", ""))
        except ValueError:
            return jsonify(error=f"Bad data for {ids} (hex bytes only)."), 400
        if is_denied(cid, ext):
            return jsonify(error="TX refused: " + reason(cid, ext)), 403
        seq.append((cid, data))
    if not seq:
        return jsonify(error="Add at least one frame (one per line: ID then hex bytes)."), 400
    total = len(seq) * repeat
    if total > tx.REPEAT_CEILING:
        return jsonify(error=f"Too many frames ({total} > {tx.REPEAT_CEILING})."), 400
    if total * delay > tx.DURATION_MS_CEILING:
        return jsonify(error=f"Sequence too long (>{tx.DURATION_MS_CEILING // 1000}s). Fewer frames or a shorter delay."), 400

    plans = {}
    tok = d.get("checksum_token")
    if tok and tok in LOGS:
        for cid, _ in seq:
            if cid not in plans:
                plans[cid], _ = tx.crack_id(LOGS[tok], cid)
    counters, sent = {}, []
    for _r in range(repeat):
        for cid, data in seq:
            if _tx["estop"]:
                break
            frame = bytearray(data)
            plan = plans.get(cid)
            if plan is not None:
                i = counters.get(cid, 0)
                plan.apply(frame, i)
                counters[cid] = i + 1
            try:
                _bus.send(CanFrame(can_id=cid, data=bytes(frame), is_extended=ext, direction="tx"))
            except Exception as e:
                return jsonify(error=f"Send failed: {e}", sent=sent), 400
            sent.append("0x%X  %s" % (cid, " ".join("%02X" % b for b in frame)))
            time.sleep(delay / 1000.0)
        if _tx["estop"]:
            break
    return jsonify(ok=True, frames=len(sent), delay_ms=delay, repeat=repeat, sent=sent)


# ---------------------------------------------------------------------------
# page
# ---------------------------------------------------------------------------

@app.get("/")
def index():
    return render_template("index.html")


if __name__ == "__main__":
    import sys
    port = int(os.environ.get("PORT", "5000"))
    for i, a in enumerate(sys.argv[1:], 1):
        if a == "--port" and i + 1 < len(sys.argv):
            port = int(sys.argv[i + 1])
        elif a.isdigit():
            port = int(a)
    print(f"CANSentinel UI -> http://127.0.0.1:{port}  (read-only; Ctrl+C to stop)")
    app.run(host="127.0.0.1", port=port, debug=False)
