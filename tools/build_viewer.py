#!/usr/bin/env python3
"""Bundle the console, the browser engine and replay files into one page.

Usage:
    ./build/lettuce --replay calm.json
    ./build/lettuce --wind 6 -3 --replay wind.json
    ./build/lettuce_mc --runs 300 --report mc.json          # optional
    python3 tools/build_viewer.py docs/index.html calm.json wind.json --mc mc.json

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
    args = sys.argv[2:]
    montecarlo = None
    if "--mc" in args:
        i = args.index("--mc")
        with open(args[i + 1]) as f:
            montecarlo = json.load(f)
        if not str(montecarlo.get("format", "")).startswith("lettuce/montecarlo"):
            sys.exit(f"{args[i + 1]} is not a Lettuce Monte Carlo report")
        del args[i:i + 2]
    runs = []
    for path in args:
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
    # The id lets the console start the same engine in a background worker.
    html = html.replace(ENGINE_TAG, f'<script id="engine-src">\n{engine}\n</script>')

    # Compact JSON, and make sure it can't close the <script> tag early.
    data = {"runs": runs}
    if montecarlo:
        data["montecarlo"] = montecarlo
    payload = json.dumps(data, separators=(",", ":")).replace("</", "<\\/")
    html = html.replace(DATA_PLACEHOLDER, f'<script id="replay-data" type="application/json">{payload}</script>')

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html)
    extra = f" and {montecarlo['runs']} Monte Carlo runs" if montecarlo else ""
    print(f"wrote {out_path} with {len(runs)} replay(s){extra}, {out_path.stat().st_size // 1024} KB")


if __name__ == "__main__":
    main()
