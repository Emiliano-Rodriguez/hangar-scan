"""Runs the simulator in its own process.

The autonomy stack talks to it only through `SimClient`, a proxy that forwards a fixed list
of calls over a pipe. The autonomy process never receives the object STL path, the object
mesh or any true pose: they live in the child process.
"""
from __future__ import annotations

import multiprocessing as mp
import traceback

ALLOWED = {"public_config", "search_scan", "pose_prior", "clock", "battery", "move_spot",
           "dock_and_charge", "move_crane", "move_rover", "wait_until", "tls_scan", "record_estimate", "finish"}


def _serve(conn, args):
    from hangarscan.sim.simulator import Simulator
    try:
        sim = Simulator(*args)
        conn.send(("ok", None))
    except Exception:
        conn.send(("err", traceback.format_exc()))
        return
    while True:
        msg = conn.recv()
        if msg is None:
            break
        name, a, kw = msg
        try:
            if name not in ALLOWED:
                raise PermissionError(name)
            conn.send(("ok", getattr(sim, name)(*a, **kw)))
        except Exception:
            conn.send(("err", traceback.format_exc()))


class SimClient:
    def __init__(self, hangar_stl, object_stl, sensors_cfg, sys_cfg, seed=0):
        ctx = mp.get_context("spawn")
        self._conn, child = ctx.Pipe()
        self._p = ctx.Process(target=_serve, args=(child, (hangar_stl, object_stl, sensors_cfg, sys_cfg, seed)),
                              daemon=True)
        self._p.start()
        st, err = self._conn.recv()
        if st != "ok":
            raise RuntimeError(err)

    def _call(self, name, *a, **kw):
        self._conn.send((name, a, kw))
        st, val = self._conn.recv()
        if st != "ok":
            raise RuntimeError(f"simulator error in {name}:\n{val}")
        return val

    def __getattr__(self, name):
        if name in ALLOWED:
            return lambda *a, **kw: self._call(name, *a, **kw)
        raise AttributeError(name)

    def close(self):
        try:
            self._conn.send(None)
        finally:
            self._p.join(timeout=10)
