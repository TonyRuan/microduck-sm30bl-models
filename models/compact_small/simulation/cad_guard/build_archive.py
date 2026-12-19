"""Regenerate the optional triangle checker from the released CAD design workspace."""
from pathlib import Path
import json
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "compact_small/frame"))
from verify import OUT, items_for, read


def main():
    joints = read(OUT / "placement.json")["joints"]
    records = []
    arrays = {}
    for index, item in enumerate(items_for(joints)):
        mesh = item["raw"]
        # Same CPU/FCL rule as the release: shrink individual triangles' object
        # about its vertex centroid by 1e-7 to disregard coincident mating faces.
        center = mesh.vertices.mean(axis=0)
        arrays[f"v{index}"] = center + (mesh.vertices - center) * .9999999
        arrays[f"f{index}"] = np.asarray(mesh.faces, dtype=np.int32)
        records.append({"name": item["name"], "motion": item["motion"],
                        "module": item["module"], "corners_mm": item["corners"].tolist()})
    metadata = {"joints": {k: {a: v[a] for a in ("axis", "center", "parent")}
                           for k, v in joints.items()}, "components": records}
    (HERE / "geometry.json").write_text(json.dumps(metadata, separators=(",", ":")) + "\n")
    np.savez_compressed(HERE / "triangles.npz", **arrays)
    print(f"{len(records)} collision components exported", flush=True)


if __name__ == "__main__":
    main()
