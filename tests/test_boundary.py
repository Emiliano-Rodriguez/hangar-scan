"""The rule that matters most: the autonomy code never touches the object STL or simulator truth.

Run: python -m pytest tests/  (or python tests/test_boundary.py)
"""
import ast
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AUTONOMY = os.path.join(ROOT, "hangarscan", "autonomy")


def _modules():
    for dp, _, fs in os.walk(AUTONOMY):
        for f in fs:
            if f.endswith(".py"):
                p = os.path.join(dp, f)
                yield p, ast.parse(open(p).read(), p)


def test_autonomy_never_imports_simulator_or_scoring():
    for path, tree in _modules():
        for node in ast.walk(tree):
            names = []
            if isinstance(node, ast.Import):
                names = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""]
            for n in names:
                assert not n.startswith(("hangarscan.sim", "hangarscan.scoring")), f"{path} imports {n}"


def test_autonomy_mentions_no_object_file():
    for path, tree in _modules():
        src = open(path).read().lower()
        for bad in ("object_stl", "object.stl", "object_mesh", "sim.world", "t_true"):
            assert bad not in src, f"{path} mentions {bad!r}"


def test_only_hangar_mesh_is_loaded_in_autonomy():
    loads = []
    for path, tree in _modules():
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and getattr(node.func, "attr", "") == "load":
                loads.append(os.path.basename(path))
    assert loads == ["hangar_map.py"], loads


def test_sim_proxy_exposes_no_truth():
    from hangarscan.sim.process import ALLOWED
    for name in ALLOWED:
        assert "world" not in name and "truth" not in name and "object" not in name


if __name__ == "__main__":
    import sys
    sys.path.insert(0, ROOT)
    for k, v in list(globals().items()):
        if k.startswith("test_"):
            v()
            print("ok", k)
