"""One background job: run the full simulation on jobs/<id>/object.stl, then build the replay."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

if __name__ == "__main__":
    d = sys.argv[1]
    import run_local
    from hangarscan import replay

    run_local.run(os.path.join(d, "object.stl"), os.path.join(ROOT, "data", "Hangar_model.stl"), d, score=True)
    replay.build(d)
    print("replay ready", flush=True)
