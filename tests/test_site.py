"""Validate the static gallery and manual before publishing any Pages artifact."""

import hashlib
import json
import math
import re
import xml.etree.ElementTree as ET
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import urlsplit

from PIL import Image, ImageStat

from lunar_sim.cli import parser
from lunar_sim.dem import SITES, fine_site, project
from lunar_sim.photometry import MODELS, radiance_factor
from tools.feature import CASES
from tools.site import GUIDES, build

MODULES = {
    "dem": ("terrain.html", ("site",)),
    "terrain": ("terrain.html", ("quality",)),
    "core": ("start.html", ("cameras", "camera_mount")),
    "photometry": ("photometry.html", ("model", "backend")),
    "soil": ("soil.html", ("soil",)),
    "collector": ("start.html", ()),
}


class Page(HTMLParser):
    """Collect references and anchor names from a generated HTML page."""

    def __init__(self, path: Path) -> None:
        super().__init__()
        self.refs: list[str] = []
        self.links: set[str] = set()
        self.images: set[str] = set()
        self.ids: set[str] = set()
        self.feed(path.read_text())
        self.close()

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        """Index linked assets and reject duplicate element identifiers."""
        for k, v in attrs:
            if k not in {"href", "src", "id"}:
                continue
            assert v is not None
            if k in {"href", "src"}:
                self.refs.append(v)
            if tag == "a" and k == "href":
                self.links.add(v)
            if tag == "img" and k == "src":
                self.images.add(v)
            if k == "id":
                assert v not in self.ids
                self.ids.add(v)


def test_field_guide(tmp_path: Path) -> None:
    """Validate internal links, gallery coverage and photometry benchmarks."""
    build(tmp_path)
    pages = {f.name: Page(f) for f in tmp_path.glob("*.html")}
    for asset in ("site.js", "style.css"):
        digest = hashlib.sha256((tmp_path / asset).read_bytes()).hexdigest()[:12]
        assert all(f"{asset}?v={digest}" in p.refs for p in pages.values())
    assert set(pages) == {"index.html"} | {key + ".html" for key in GUIDES}
    for path, p in pages.items():
        for ref in p.refs:
            u = urlsplit(ref)
            if u.scheme in ("https", "http"):
                continue
            assert not u.scheme and not u.netloc
            dst = tmp_path / (u.path or path)
            assert dst.resolve().is_relative_to(tmp_path) and dst.is_file(), (path, ref)
            if u.fragment and u.fragment != "top":
                assert u.fragment in pages[dst.name].ids, (path, ref)
    assert "start.html#simulator-overview" in pages["index.html"].refs
    check_diagrams(tmp_path, pages)
    records = json.loads((tmp_path / "images/gallery.json").read_text())
    assert {r["site"] for r in records} == set(SITES)
    assert set(records[0]["models"]) == set(MODELS)
    for record in records:
        grid = fine_site(*map(float, project(*SITES[record["site"]])))
        assert record["grid"] == grid
        assert record["dem_product"] == ("PGDA 104" if grid else "LOLA 80 m")
        for model in record["models"]:
            with Image.open(tmp_path / "images" / f"{record['site']}-{model}.png") as im:
                assert im.size == (896, 504)
                assert ImageStat.Stat(im).stddev[0] > 8
    benchmark = json.loads((tmp_path / "results/photo-benchmark.json").read_text())
    assert set(benchmark["models"]) == set(MODELS)
    for m in benchmark["models"].values():
        assert m["max_abs_if"] < 0.00002


def read_diagram(path: Path) -> ET.Element:
    """Each SVG must also work as a standalone offline download."""
    svg = ET.parse(path).getroot()
    assert svg.get("role") == "img" and svg.findtext("{*}title") and svg.findtext("{*}desc")
    ids = {node.get("id") for node in svg.iter() if node.get("id")}
    labels = svg.get("aria-labelledby", "").split()
    assert labels and set(labels) <= ids, path
    for node in svg.iter():
        for key, ref in node.attrib.items():
            if key.rsplit("}", 1)[-1] == "href":
                assert ref.startswith("#") and ref[1:] in ids, (path, ref)
    return svg


def check_diagrams(root: Path, pages: dict[str, Page]) -> None:
    """Keep both the overview and detailed diagrams aligned with the live CLI."""
    overview = "images/lunar-gazebo.svg"
    start = pages["start.html"]
    assert overview in start.links & start.images
    svg = read_diagram(root / overview)
    cli = parser()
    defaults = cli.parse_args(["run"])
    choices = {arg.dest: arg.choices for arg in cli._actions if arg.choices}

    def normalize(value: str) -> str:
        """Strip punctuation and spaces from human-readable model labels."""
        return re.sub(r"[^a-z0-9]", "", value.lower())

    def check_options(path: str, block: ET.Element, options: tuple[str, ...]) -> None:
        """Require every CLI choice and highlight the configured default."""
        labels = block.findall(".//{*}text")
        visible = normalize(" ".join("".join(node.itertext()) for node in labels))
        highlighted = [
            "".join(node.itertext())
            for label in labels
            for node in label.iter()
            if "default" in node.get("class", "").split()
        ]
        gold = normalize(" ".join(highlighted))
        for option in options:
            for choice in choices[option]:
                assert normalize(choice) in visible, (path, choice)
            assert normalize(getattr(defaults, option)) in gold, (path, option)

    figures = {}
    for name, (page, options) in MODULES.items():
        path = f"images/module-{name}.svg"
        assert path in start.links
        assert path in pages[page].links & pages[page].images
        detail = read_diagram(root / path)
        figures[name] = [node.text for node in detail.findall(".//{*}text")]
        if options:
            section = svg.find(f"./{{*}}g[@id='{name}']")
            assert section is not None
            check_options(overview, section, options)
            check_options(path, detail, options)

    # Check the two comparisons against their numerical sources.
    angle = math.radians(30)
    for model in MODELS:
        value = radiance_factor(math.cos(angle), 1.0, angle, model)
        assert f"{value:.5f}" in figures["photometry"], model
    traverse = json.loads((root / "results/soil-traverse.json").read_text())
    for model, run in traverse["models"].items():
        assert f"{run['east_m'][-1]:.3f} m" in figures["soil"], model


def test_offline_export(tmp_path: Path) -> None:
    """Check embedded assets and links in the self-contained field guide."""
    from tools.site import portable

    site = tmp_path / "site"
    build(site)
    dest = tmp_path / "guide.html"
    portable(site, dest)
    doc = dest.read_text()
    for suffix, mime in (("png", "png"), ("jpg", "jpeg"), ("svg", "svg+xml")):
        files = list((site / "images").glob("*." + suffix))
        assert files and doc.count("data:image/" + mime + ";base64,") == len(files)
    for name in ["lunar-gazebo", *(f"module-{key}" for key in MODULES)]:
        assert f'data-asset="images/{name}.svg"' in doc
        assert f'data-file="images/{name}.svg"' in doc
    assert "data:text/plain;base64," in doc
    assert 'data-feature="rock"' in doc and 'data-feature="crater"' in doc
    assert 'data-asset="images/block-ogre.png"' in doc
    assert 'data-asset="images/AS15-86-11670.jpg"' in doc
    assert "data:application/zip;base64," in doc
    assert 'class="traverse"' in doc
    assert "<!-- traverse-plot -->" not in doc
    assert "data:application/json;base64," in doc
    assert 'src="site.js"' not in doc
    assert 'href="style.css"' not in doc
    parsed = Page(dest)
    for link in parsed.refs:
        if link.startswith("#"):
            assert link == "#top" or link[1:] in parsed.ids


def test_lab(tmp_path: Path) -> None:
    """Verify interactive geometry presets, image pairs and reference assets."""
    build(tmp_path)
    page = tmp_path / "lab.html"
    refs = Page(page).refs
    assert {
        "images/AS15-86-11670.jpg",
        "images/S71-42955.jpg",
        "images/as17-140-21497.jpg",
        "images/viper43-003.jpg",
        "images/combined_0000.png",
        "lunasynth-LICENSE.txt",
    } <= set(refs)
    doc = page.read_text()
    inputs = json.loads(
        doc.split('<script class="feature-inputs" type="application/json">')[1].split("</script>")[
            0
        ]
    )
    assert len(inputs["packs"]) == 64 and len(inputs["lifetimes"]) == 116
    assert inputs["cases"] == CASES
    for case in CASES:
        assert f'data-preset="{case}"' in doc
        for camera in ("hapke", "ogre"):
            name = f"images/{case}-{camera}.png"
            assert name in refs
            with Image.open(tmp_path / name) as frame:
                assert frame.size == (768, 432)
                assert ImageStat.Stat(frame).stddev[0] > 4
