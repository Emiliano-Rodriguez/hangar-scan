"""Shareable link: upload an object STL, the simulation runs in the background, download the PLY.

    uvicorn server.app:app --host 0.0.0.0 --port 8150

Jobs run one at a time in a worker subprocess (the simulator inside it is another process).
"""
from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
import uuid

from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.responses import FileResponse, HTMLResponse
from fastapi.staticfiles import StaticFiles

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
JOBS = os.environ.get("HANGARSCAN_JOBS", os.path.join(ROOT, "jobs"))
os.makedirs(JOBS, exist_ok=True)
app = FastAPI(title="Hangar Scan")
app.mount("/web", StaticFiles(directory=os.path.join(ROOT, "web")), name="web")
_lock = threading.Lock()
_queue: list[str] = []
# Limits for when the app is reachable from the internet (tools/public_link.sh)
MAX_UPLOAD_MB = int(os.environ.get("HANGARSCAN_MAX_UPLOAD_MB", 100))
MAX_QUEUE = int(os.environ.get("HANGARSCAN_MAX_QUEUE", 3))
MIN_FREE_GB = float(os.environ.get("HANGARSCAN_MIN_FREE_GB", 50))
JID = re.compile(r"^[0-9]{8}-[0-9]{6}-[0-9a-z]+$")


def _jid(jid):
    if not JID.match(jid) or not os.path.isdir(os.path.join(JOBS, jid)):
        raise HTTPException(404)
    return jid


def _status(jid):
    p = os.path.join(JOBS, jid, "status.json")
    return json.load(open(p)) if os.path.exists(p) else None


def _set(jid, **kw):
    st = _status(jid) or {}
    st.update(kw)
    json.dump(st, open(os.path.join(JOBS, jid, "status.json"), "w"))


def _worker():
    while True:
        with _lock:
            jid = _queue.pop(0) if _queue else None
        if not jid:
            time.sleep(1)
            continue
        d = os.path.join(JOBS, jid)
        _set(jid, state="running", started=time.time())
        cmd = [sys.executable, "-m", "server.job", d]
        with open(os.path.join(d, "progress.log"), "w") as lf:
            rc = subprocess.call(cmd, cwd=ROOT, stdout=lf, stderr=subprocess.STDOUT)
        _set(jid, state="done" if rc == 0 and os.path.exists(os.path.join(d, "scan.ply")) else "failed",
             finished=time.time())


threading.Thread(target=_worker, daemon=True).start()
# jobs interrupted by a restart are re-queued
for j in sorted(os.listdir(JOBS)):
    s = _status(j)
    if s and s.get("state") in ("queued", "running"):
        _set(j, state="queued")
        _queue.append(j)


@app.get("/", response_class=HTMLResponse)
def index():
    return open(os.path.join(ROOT, "web", "index.html")).read()


@app.get("/api/health")
def health():
    return {"ok": True, "queue": len(_queue)}


@app.post("/api/jobs")
async def submit(file: UploadFile = File(...)):
    if not file.filename.lower().endswith(".stl"):
        raise HTTPException(400, "upload an .stl file")
    if len(_queue) >= MAX_QUEUE:
        raise HTTPException(429, f"{len(_queue)} runs are already queued; try again later")
    if shutil.disk_usage(JOBS).free / 1e9 < MIN_FREE_GB:
        raise HTTPException(507, "the server is low on disk space")
    jid = time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
    d = os.path.join(JOBS, jid)
    os.makedirs(d)
    n = 0
    with open(os.path.join(d, "object.stl"), "wb") as f:
        while chunk := await file.read(1 << 20):
            n += len(chunk)
            if n > MAX_UPLOAD_MB << 20:
                f.close()
                shutil.rmtree(d)
                raise HTTPException(413, f"STL larger than {MAX_UPLOAD_MB} MB")
            f.write(chunk)
    _set(jid, state="queued", name=file.filename, created=time.time())
    with _lock:
        _queue.append(jid)
    return {"id": jid}


@app.get("/api/jobs")
def jobs(ids: str = ""):
    """The public list holds only runs marked public (the demo). Anyone else's run is reachable only
    by its id: the browser that uploaded it remembers its own ids and passes them here."""
    mine = {i for i in ids.split(",") if JID.match(i)}
    out = []
    for j in sorted(os.listdir(JOBS), reverse=True):
        s = _status(j)
        if s and (s.get("public") or j in mine):
            out.append({"id": j, **s})
    return out


@app.get("/api/jobs/{jid}")
def job(jid: str):
    s = _status(_jid(jid))
    if not s:
        raise HTTPException(404)
    d = os.path.join(JOBS, jid)
    lp = os.path.join(d, "progress.log")
    lines = open(lp).read().splitlines()[-40:] if os.path.exists(lp) else []
    rp = os.path.join(d, "report.json")
    rep = json.load(open(rp)) if os.path.exists(rp) else None
    if rep:
        rep["n_scans"] = len([x for x in rep.pop("scans", []) or [] if not x.get("sweep") and not x.get("discarded")])
        z = os.path.join(d, "scan.ply.zst")
        if os.path.exists(z):
            rep["ply_zst_mb"] = round(os.path.getsize(z) / 1e6)
    return {"id": jid, **s, "log": lines, "report": rep, "queue_position": _queue.index(jid) + 1 if jid in _queue else 0}


@app.get("/api/jobs/{jid}/{name}")
def job_file(jid: str, name: str):
    if name not in ("scan.ply", "scan.ply.zst", "report.json", "replay.json", "preview.bin", "sim_log.json"):
        raise HTTPException(404)
    p = os.path.join(JOBS, _jid(jid), name)
    if not os.path.exists(p):
        raise HTTPException(404)
    return FileResponse(p, filename=name if name.startswith("scan.ply") else None)


@app.get("/hangar.stl")
def hangar():
    return FileResponse(os.path.join(ROOT, "data", "Hangar_model.stl"))
