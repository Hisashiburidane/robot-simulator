"""Package the built frontend and a Python simulation recording into one local HTML file."""

from base64 import b64encode
import json
from pathlib import Path
import re
import sys
from time import time_ns

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from sim.engine import Simulator, TICK


def capture():
    sim = Simulator()
    sim.configure({"noise": 0.05, "dropout": 0.09, "drift": 0.12})
    stamp = time_ns()
    frames = []
    segments = [
        (1.6, 0.0, 0.0), (2.7, 0.75, 0.02), (1.2, 0.0, 0.95),
        (3.3, 0.78, 0.0), (1.3, 0.0, 0.90), (3.2, 0.70, 0.0),
        (1.2, 0.0, 0.99), (2.6, 0.60, 0.0), (1.6, 0.0, 0.0),
    ]
    for seconds, forward, turning in segments:
        for _ in range(round(seconds / TICK)):
            sim.drive({"linear": {"x": forward}, "angular": {"z": turning}}, "preview")
            sim.advance()
            if sim.ticks % 5:
                continue
            sample = sim.samples(stamp + round(sim.ticks * TICK * 1e9))
            frame = {"state": sample["/sim/state"], "scan": sample["/scan"]}
            if "/sim/map" in sample:
                frame["grid"] = sample["/sim/map"]
            frames.append(frame)
    return frames


def inline_json(data):
    return json.dumps(data, ensure_ascii=True, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")


def main():
    dist = ROOT / "dist"
    index = dist / "index.html"
    if not index.is_file():
        raise SystemExit("Run pnpm build before exporting the preview.")
    html = index.read_text(encoding="utf-8")
    entry = re.search(r'<script type="module"[^>]+src="/assets/([^"]+)"', html).group(1)
    assets = dist / "assets"
    decoder_assets = {}
    for asset in assets.glob("draco_*"):
        mime = "application/wasm" if asset.suffix == ".wasm" else "text/javascript"
        decoder_assets[asset.name] = f"data:{mime};base64,{b64encode(asset.read_bytes()).decode()}"
    sources = {}
    for script in assets.glob("*.js"):
        if script.name in decoder_assets:
            continue
        source = script.read_text(encoding="utf-8")
        for filename, data_url in decoder_assets.items():
            source = source.replace(f"/assets/{filename}", data_url)
        sources[script.name] = source
    css = "\n".join(style.read_text(encoding="utf-8") for style in assets.glob("*.css"))
    html = re.sub(r"\s*<script type=\"module\"[^>]*></script>|\s*<link[^>]+/assets/[^>]+>", "", html)
    html = html.replace("</head>", f"  <style>{css}</style>\n  </head>")

    loader = r"""<script>
window.puppypiReplay = RECORDING;
const sources = SOURCES;
const modules = new Map();
function urlFor(filename) {
  if (!modules.has(filename)) {
    const code = sources[filename].replace(/(['"])\.\/([^'"]+\.js)\1/g, (original, quote, name) =>
      Object.hasOwn(sources, name) ? quote + urlFor(name) + quote : original
    );
    modules.set(filename, URL.createObjectURL(new Blob([code], {type:"text/javascript"})));
  }
  return modules.get(filename);
}
import(urlFor(ENTRY)).catch((error) => {
  document.getElementById("root").textContent = "预览加载失败：" + error.message;
});
</script>"""
    values = {"RECORDING": capture(), "SOURCES": sources, "ENTRY": entry}
    loader = re.sub(r"\b(?:RECORDING|SOURCES|ENTRY)\b", lambda match: inline_json(values[match[0]]), loader)
    output = dist / "puppypi-preview.html"
    output.write_text(html.replace("</body>", loader + "\n  </body>"), encoding="utf-8")
    print(output)


if __name__ == "__main__":
    main()
