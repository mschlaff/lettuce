#!/usr/bin/env python3
"""Bundle one or more replay files into a single self-contained viewer page.

Usage:
    ./build/uav_sim --replay calm.json
    ./build/uav_sim --wind 6 -3 --replay wind.json
    python3 tools/build_viewer.py docs/index.html calm.json wind.json

The output opens directly in a browser (no server needed). Use the run
picker in the header to switch between the bundled runs.
"""
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
TEMPLATE = ROOT / "web" / "viewer.html"
PLACEHOLDER = '<script id="replay-data" type="application/json">null</script>'


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)

    out_path = pathlib.Path(sys.argv[1])
    runs = []
    for path in sys.argv[2:]:
        with open(path) as f:
            data = json.load(f)
        if not str(data.get("format", "")).startswith("uav-sil-sim/replay"):
            sys.exit(f"{path} is not a uav-sil-sim replay")
        runs.append(data)

    html = TEMPLATE.read_text()
    if PLACEHOLDER not in html:
        sys.exit("viewer template is missing the replay-data placeholder")

    # Compact JSON, and make sure it can't close the <script> tag early.
    payload = json.dumps({"runs": runs}, separators=(",", ":")).replace("</", "<\\/")
    html = html.replace(PLACEHOLDER, f'<script id="replay-data" type="application/json">{payload}</script>')

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html)
    print(f"wrote {out_path} with {len(runs)} run(s), {out_path.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
