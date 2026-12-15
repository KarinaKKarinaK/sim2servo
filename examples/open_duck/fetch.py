"""Download the Open Duck Mini v2 MuJoCo model and walking policy into .cache/open_duck/.

Nothing here is committed to sim2servo. The files come from pinned upstream commits:

- Model: apirrone/Open_Duck_Playground, playground/open_duck_mini_v2/xmls/. That repository has
  no license file, so its files are downloaded for your own local use only. Respect the upstream
  author's terms; do not redistribute them.
- Policy: BEST_WALK_ONNX_2.onnx from apirrone/Open_Duck_Mini (Apache-2.0).

The script also writes sim2servo_scene.xml next to the upstream scene. It includes the upstream
flat-terrain scene unchanged and adds a 2 ms timestep (as in upstream's mujoco_infer_base.py) and
two foot contact sensors, which upstream computes in Python from the contact list.

Usage: python examples/open_duck/fetch.py [--out DIR]
"""

import argparse
import hashlib
import json
import pathlib
import urllib.request

PLAYGROUND = "apirrone/Open_Duck_Playground"
PLAYGROUND_COMMIT = "b9be205ac64488c23504ca42e5ec790337adeec3"
XML_DIR = "playground/open_duck_mini_v2/xmls"

MINI = "apirrone/Open_Duck_Mini"
MINI_COMMIT = "b23317a485b3cec7d8417f352478778b3475173c"
POLICY = "BEST_WALK_ONNX_2.onnx"

SHA256 = {
    "BEST_WALK_ONNX_2.onnx": "3c606f9381a1710cc8fecdb7442787dcbfce3ee9bc02a6f1224774ab2b3a1067",
    "xmls/open_duck_mini_v2.xml": "968b18de4e3f55b31252155f52779fa490989f5da92bc9b308e0bb4e81d6bb5c",
    "xmls/scene_flat_terrain.xml": "f087afa8bbe13f92e934d4a03571f2134abe7d5bb963fce22eec04822e9ae6d0",
}

SCENE = """<!-- Written by sim2servo examples/open_duck/fetch.py. Upstream files are unchanged. -->
<mujoco model="open_duck_mini_v2_sim2servo">
  <include file="scene_flat_terrain.xml"/>
  <option timestep="0.002"/>
  <sensor>
    <contact name="left_foot_contact" body1="foot_assembly" body2="floor" data="found"
             reduce="mindist" num="1"/>
    <contact name="right_foot_contact" body1="foot_assembly_2" body2="floor" data="found"
             reduce="mindist" num="1"/>
  </sensor>
</mujoco>
"""

HEADERS = {"User-Agent": "sim2servo-fetch"}


def get(url: str) -> bytes:
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=60) as r:
        return r.read()


def save(out: pathlib.Path, rel: str, data: bytes) -> None:
    want = SHA256.get(rel)
    if want and hashlib.sha256(data).hexdigest() != want:
        raise SystemExit(f"checksum mismatch for {rel}")
    path = out / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def main() -> None:
    root = pathlib.Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=pathlib.Path, default=root / ".cache" / "open_duck")
    out = parser.parse_args().out.resolve()

    tree = json.loads(get(f"https://api.github.com/repos/{PLAYGROUND}/git/trees/"
                          f"{PLAYGROUND_COMMIT}?recursive=1"))
    files = [t["path"] for t in tree["tree"]
             if t["type"] == "blob" and t["path"].startswith(XML_DIR + "/")]
    if not files:
        raise SystemExit("no model files found at the pinned commit")
    for path in files:
        rel = "xmls/" + path[len(XML_DIR) + 1:]
        if ".." in pathlib.PurePosixPath(rel).parts:
            raise SystemExit(f"unexpected path {path}")
        save(out, rel, get(f"https://raw.githubusercontent.com/{PLAYGROUND}/"
                           f"{PLAYGROUND_COMMIT}/{path}"))
    save(out, POLICY, get(f"https://raw.githubusercontent.com/{MINI}/{MINI_COMMIT}/{POLICY}"))
    (out / "xmls" / "sim2servo_scene.xml").write_text(SCENE)
    print(f"{len(files)} model files and {POLICY} in {out}")
    print("The model files have no upstream license: local use only, do not redistribute.")


if __name__ == "__main__":
    main()
