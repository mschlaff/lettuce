#!/usr/bin/env python3
"""Bundle the console, the browser engine and replay files into one page.

Usage:
    ./build/lettuce --replay calm.json
    ./build/lettuce --wind 6 -3 --replay wind.json
    python3 tools/build_viewer.py docs/index.html calm.json wind.json

The output is a single self-contained HTML file: open it directly in a
browser (no server needed) or serve it with GitHub Pages. Replay files are
optional; with none, the page opens in mission-planning mode.
"""
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
TEMPLATE = ROOT / "web" / "viewer.html"
ENGINE = ROOT / "web" / "engine.js"
DATA_PLACEHOLDER = '<script id="replay-data" type="application/json">null</script>'
ENGINE_TAG = '<script src="engine.js"></script>'


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)

    out_path = pathlib.Path(sys.argv[1])
    runs = []
    for path in sys.argv[2:]:
        with open(path) as f:
            data = json.load(f)
        if not str(data.get("format", "")).startswith(("lettuce/replay", "uav-sil-sim/replay")):
            sys.exit(f"{path} is not a Lettuce replay")
        runs.append(data)

    html = TEMPLATE.read_text()
    for needle in (DATA_PLACEHOLDER, ENGINE_TAG):
        if needle not in html:
            sys.exit(f"viewer template is missing: {needle}")

    engine = ENGINE.read_text().replace("</script", "<\\/script")
    html = html.replace(ENGINE_TAG, f"<script>\n{engine}\n</script>")

    # Compact JSON, and make sure it can't close the <script> tag early.
    payload = json.dumps({"runs": runs}, separators=(",", ":")).replace("</", "<\\/")
    html = html.replace(DATA_PLACEHOLDER, f'<script id="replay-data" type="application/json">{payload}</script>')

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html)
    print(f"wrote {out_path} with {len(runs)} run(s), {out_path.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
