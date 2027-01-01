"""Build the portable static field guide from checked-in documentation and renders."""

import argparse
import hashlib
import html
import json
import re
import shutil
from pathlib import Path
from typing import Any

import markdown
from latex2mathml.converter import convert

from tools.feature import CASES
from tools.geometry_inputs import crater_lifetimes, rock_pack

ROOT = Path(__file__).resolve().parents[1]
IMAGE_MIME = {".png": "image/png", ".jpg": "image/jpeg", ".svg": "image/svg+xml"}
GUIDES = {
    "start": ("Getting started", "Build Jetty plugins, select a site and run a simulation."),
    "photometry": ("Photometry", "Compare reflectance laws, Sun angles and compute costs."),
    "soil": ("Terramechanics", "Compare three Mons Mouton drives, wheel loads and SCM ruts."),
    "terrain": ("DEM & terrain", "Trace elevation sampling, crater erosion and rock generation."),
    "lab": ("Craters & rocks", "Erode a crater, fracture a rock and compare the camera views."),
    "ros2": ("ROS 2", "Launch a URDF or Xacro, drive and read sensor topics."),
    "validation": ("Validation", "Reproduce camera, lidar and mobility measurements."),
    "comparison": ("Simulator review", "Compare the methods and licenses of eight projects."),
}
MODELS = {
    "hapke": "Hapke",
    "lambert": "Lambert",
    "lommel_seeliger": "Lommel–Seeliger",
    "lroc4": "LROC 4",
    "lroc7": "LROC 7",
    "shkuratov": "Shkuratov",
}


def page(title: str, body: str, active: str = "") -> str:
    """Wrap guide content with the shared navigation and page assets."""
    nav = "".join(
        f'<a href="{link}" ' + ('aria-current="page"' if key == active else "") + f">{name}</a>"
        for key, link, name in [
            ("gallery", "index.html", "Gallery"),
            ("compare", "index.html#compare", "Compare models"),
            ("lab", "lab.html", "Craters & rocks"),
            ("guide", "index.html#guides", "Field guide"),
        ]
    )
    return f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(title)} · Lunar Gazebo</title>
<meta name="description" content="A field guide to simulating lunar terrain, lighting, mobility and perception in Gazebo Jetty.">
<link rel="stylesheet" href="style.css"></head><body>
<header><div class="wrap"><a class="brand" href="index.html"><svg viewBox="0 0 42 42" width="36" height="36" aria-hidden="true"><circle cx="21" cy="21" r="19" fill="none" stroke="#f0bd76" stroke-width="1.6"/><path d="M3 27 16 15 23 22 28 18 39 27 35 33 29 38 21 40 14 39 8 34Z" fill="#f0bd76"/><circle cx="26" cy="10" r="3" fill="#fff"/></svg>Lunar Gazebo</a><nav>{nav}</nav></div></header>
<main class="wrap">{body}</main>
<footer class="wrap">Lunar Gazebo &nbsp; / &nbsp; Simulated imagery · NASA LRO terrain · Synthetic local hazards <a href="#top">Back to top ↑</a></footer>
<script src="site.js" defer></script></body></html>"""


def gallery(records: list[dict[str, Any]]) -> str:
    """Build the site gallery, model comparison controls and guide links."""
    buttons = "".join(
        f'''<button class="place" type="button" aria-pressed="{"true" if i == 0 else "false"}" data-id="{i}">
      <img width="66" height="40" alt="" src="images/{r["site"]}-hapke.png"><span>{r["name"]}<small>{abs(r["lat"]):.3f}° S &nbsp; / &nbsp; {r["elevation"]:.2f}° Sun</small></span></button>'''
        for i, r in enumerate(records)
    )

    def select(label: str, selected: str) -> str:
        """Build a model selector with the requested default."""
        opts = "".join(
            f'<option value="{k}" ' + ("selected" if k == selected else "") + f">{v}</option>"
            for k, v in MODELS.items()
        )
        return f'<label>{label} <select id="{label.lower()}">{opts}</select></label>'

    cards = "".join(
        f'<a class="guide" href="{key}.html"><b>{name} <span>↗</span></b><p>{desc}</p></a>'
        for key, (name, desc) in GUIDES.items()
    )
    return f"""<div class="intro"><p class="eyebrow">01 &nbsp; / &nbsp; SITE GALLERY</p><h1>At the lunar south pole</h1>
<p>Explore eight simulated left-camera views at the same Hapke exposure. Five sites use <a href="terrain.html#site-selection-and-measured-elevation">PGDA Product 104</a> for local relief. The others use the regional LOLA grid. <a href="start.html#simulator-overview">Overview and module diagrams →</a></p></div>
<div class="gallery"><div class="view">
<figure><a id="open" href="images/mouton-hapke.png" title="Open full image"><img id="frame" width="896" height="504" src="images/mouton-hapke.png" alt="Simulated view of Mons Mouton"></a>
<figcaption><small id="counter">01 / 08</small><h2 id="name" aria-live="polite">Mons Mouton</h2></figcaption></figure>
<dl id="values"></dl></div><div class="locations" role="group" aria-label="Select a site">{buttons}</div></div>
<details><summary>Render this camera pose</summary><pre><code id="command"></code></pre>
<p>The images combine cubic elevation sampling with synthetic nearby rocks and craters. <a href="validation.html#reproduce-the-cover-image">Reproduce the gallery →</a></p>
<p>Times divide a lunar day into 24 local hours. The season angle is 270°, southern summer. Heights use the 1,737,400 m lunar radius. <a href="terrain.html">How the terrain is built →</a></p></details>
<section id="compare"><p class="eyebrow">02 &nbsp; / &nbsp; PHOTOMETRY</p><h2>One view, six reflectance laws</h2>
<p>Drag the divider across Mons Mouton. The terrain, camera, solar disk samples and exposure stay fixed. Only the reflectance model changes.</p>
<div class="selectors">{select("Left", "lambert")}{select("Right", "hapke")}</div>
<div class="split" style="--pct:50%"><img id="after" width="896" height="504" src="images/mouton-hapke.png" alt="Hapke">
<img id="before" width="896" height="504" src="images/mouton-lambert.png" alt="Lambert"><span class="handle" aria-hidden="true"></span>
<input id="divider" aria-label="Position of model comparison divider" type="range" min="0" max="100" value="50"></div>
<p class="fine">Rendered at 896 × 504 with four subpixels per pixel and five solar samples. <a href="photometry.html#measured-shading-cost">CPU and compute measurements →</a></p></section>
<section id="guides"><p class="eyebrow">03 &nbsp; / &nbsp; DOCUMENTATION</p><h2>Field guide</h2><div class="cards">{cards}</div></section>
<script id="sites" type="application/json">{json.dumps(records, ensure_ascii=False)}</script>"""


def traverse_plot() -> str:
    """Embed measured soil trajectories and the plot controls."""
    data = json.loads((ROOT / "docs/results/soil-traverse.json").read_text())
    return f"""<div class="traverse" hidden>
<script type="application/json">{json.dumps(data).replace("<", "&lt;")}</script>
<div class="traverse-top"><label>Plot <select>
<option value="east_m">Eastward progress</option>
<option value="gap">Distance behind rim command</option>
<option value="north_m">Northward offset</option></select></label>
<output></output></div>
<svg role="img"></svg>
<input type="range" min="0" aria-label="Simulation time">
<div class="readings"><b>Rigid<span></span></b><b>Bekker–Wong<span></span></b><b>SCM<span></span></b></div>
</div>"""


def guide(key: str) -> str:
    """Render a guide chapter from Markdown with local links and typeset equations."""
    text = (ROOT / "README.md" if key == "start" else ROOT / "docs" / (key + ".md")).read_text()
    if key == "lab":
        text = text.replace(
            "[Open the interactive guide](https://pastord.github.io/lunar-gazebo/lab.html) · ", ""
        )
    if key == "start":
        text = (
            "# Getting started\n\n"
            + text[text.index("## Simulator overview") : text.index("## Gallery and field guide")]
        )
    text = text.replace("](../README.md)", "](start.html)").replace("](docs/", "](")
    text = re.sub(r"\]\(([\w-]+)\.md([#\w-]*)\)", r"](\1.html\2)", text)
    # A Pages build contains no source checkout. Keep source references as filenames.
    text = re.sub(
        r"\[([^\]]+)\]\(\.\./([^)]+)\)",
        lambda m: f"{m[1]} (`{m[2]}`)" if m[1] != m[2].split("/")[-1] else f"`{m[2]}`",
        text,
    )
    formulas = []

    def math(m: re.Match[str]) -> str:
        """Reserve a placeholder for each formula during Markdown conversion."""
        formulas.append(
            convert(m.group(2).strip(), display="block" if len(m.group(1)) == 2 else "inline")
        )
        return f"FORMULAX{len(formulas) - 1}X"

    tokens = re.split(r"(```[\s\S]*?```|`[^`\n]*`)", text)
    text = "".join(
        t if i % 2 else re.sub(r"(\$\$?)(.+?)\1", math, t, flags=re.DOTALL)
        for i, t in enumerate(tokens)
    )
    md = markdown.Markdown(
        extensions=["fenced_code", "tables", "toc", "sane_lists"],
        extension_configs={"toc": {"toc_depth": "2-3"}},
    )
    body = md.convert(text)
    if key == "soil":
        body = body.replace("<!-- traverse-plot -->", traverse_plot())
    if key == "lab":
        inputs = {
            "lifetimes": crater_lifetimes(),
            "packs": [rock_pack(i) for i in range(64)],
            "cases": CASES,
        }
        data = json.dumps(inputs, separators=(",", ":"))
        body += f'<script class="feature-inputs" type="application/json">{data}</script>'
        for kind in ("crater", "rock"):
            controls = (ROOT / "web" / (kind + ".html")).read_text()
            body = body.replace(f"<!-- {kind}-lab -->", controls)
    for i, expr in enumerate(formulas):
        body = body.replace(f"FORMULAX{i}X", expr)
    body = body.replace("<table>", '<div class="scroll"><table>').replace(
        "</table>", "</table></div>"
    )
    toc = getattr(md, "toc")  # Added by Markdown’s table of contents extension.
    links = "".join(
        f'<a href="{k}.html"' + (' aria-current="page"' if k == key else "") + f">{v[0]}</a>"
        for k, v in GUIDES.items()
    )
    return page(
        GUIDES[key][0],
        f'<div class="guide-layout"><aside><p class="eyebrow">FIELD GUIDE</p>{links}</aside><article>{body.replace("</h1>", "</h1><details><summary>On this page</summary>" + toc + "</details>", 1)}</article></div>',
        "lab" if key == "lab" else "guide",
    )


def build(out: Path) -> None:
    """Write the static field guide, resources and versioned browser bundles."""
    out.mkdir(exist_ok=True, parents=True)
    (out / ".nojekyll").touch()
    versions = {}
    bundles = {
        "style.css": ["style.css", "lab.css"],
        "site.js": ["site.js", "geometry.js", "crater_preview.js", "rock_preview.js", "lab.js"],
    }
    for name, sources in bundles.items():
        (out / name).write_text("\n".join((ROOT / "web" / f).read_text() for f in sources))
        versions[name] = hashlib.sha256((out / name).read_bytes()).hexdigest()[:12]

    def write_page(filename: str, content: str) -> None:
        """Write the page with content-based versions for scripts and styles."""
        # Key browser caches by the bundled CSS and JavaScript contents.
        for name, digest in versions.items():
            content = content.replace(f'="{name}"', f'="{name}?v={digest}"')
        (out / filename).write_text(content)

    shutil.copyfile(ROOT / "docs/lunasynth-LICENSE.txt", out / "lunasynth-LICENSE.txt")
    for name in ("images", "results"):
        (out / name).mkdir(exist_ok=True)
        for src in (ROOT / "docs" / name).iterdir():
            if src.suffix in IMAGE_MIME or src.suffix in (".json", ".zip"):
                shutil.copyfile(src, out / name / src.name)
    records = json.loads((out / "images" / "gallery.json").read_text())
    write_page("index.html", page("South pole gallery", gallery(records), "gallery"))
    for key in GUIDES:
        write_page(key + ".html", guide(key))


def portable(out: Path, dest: Path) -> None:
    """Bundle the field guide into one offline HTML file without remote assets."""
    import base64

    def uri(file: Path, mime: str) -> str:
        """Embed an asset as a base64 data URL."""
        return "data:" + mime + ";base64," + base64.b64encode(file.read_bytes()).decode()

    images = {
        f"images/{p.name}": uri(p, IMAGE_MIME[p.suffix])
        for p in (out / "images").iterdir()
        if p.suffix in IMAGE_MIME
    }
    parts = []
    for key in ["index", *GUIDES]:
        code = (out / (key + ".html")).read_text()
        body = code.split('<main class="wrap">')[1].split("</main>")[0]
        if key != "index":
            body = body.replace('id="', f'id="{key}--').replace('href="#', f'href="#{key}--')
        parts.append(f'<div class="sheet" id="{key}">' + body + "</div>")
    text = page("Lunar field guide", "".join(parts), "gallery")
    text = re.sub(
        r'href="([a-z0-9]+)\.html(?:#([^"]+))?"',
        lambda m: (
            'href="#'
            + (m[1] + ("--" + m[2] if m[2] else "") if m[1] != "index" else (m[2] or "index"))
            + '"'
        ),
        text,
    )
    text = re.sub(
        r'href="results/([\w-]+\.(json|zip))"',
        lambda m: f'download="{m[1]}" href="{uri(out / "results" / m[1], "application/" + m[2])}"',
        text,
    )
    license_uri = uri(out / "lunasynth-LICENSE.txt", "text/plain")
    text = text.replace(
        'href="lunasynth-LICENSE.txt"', f'download="lunasynth-LICENSE.txt" href="{license_uri}"'
    )
    text = text.replace('src="images/', 'data-asset="images/').replace(
        'href="images/', 'data-file="images/'
    )
    text = text.replace(
        '<link rel="stylesheet" href="style.css">',
        "<style>" + (out / "style.css").read_text() + "</style>",
    )
    script = (
        "window.assets="
        + json.dumps(images)
        + ";\n"
        + """
for(const el of document.querySelectorAll('[data-asset]')) el.src = window.assets[el.dataset.asset];
for(const el of document.querySelectorAll('[data-file]')) {
  el.href = window.assets[el.dataset.file];
  el.download = el.dataset.file.split('/').pop();
}
function navigate() {
  const id = location.hash.slice(1);
  const target = document.getElementById(id) || document.querySelector('.sheet:not([hidden])');
  const current = target.closest('.sheet');
  document.querySelectorAll('.sheet').forEach(el => el.hidden = el !== current);
  if (!id || id==='top') window.scrollTo(0,0);
  else target.scrollIntoView();
}
window.addEventListener('hashchange',navigate);
navigate();
"""
        + (out / "site.js").read_text()
    )
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(
        text.replace('<script src="site.js" defer></script>', "<script>" + script + "</script>")
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, default=Path("build/site"))
    p.add_argument("--portable", type=Path, help="also export one self-contained HTML file")
    args = p.parse_args()
    build(args.out)
    if args.portable:
        portable(args.out, args.portable)
