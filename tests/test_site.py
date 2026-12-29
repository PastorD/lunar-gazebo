"""Validate the static gallery and manual before publishing any Pages artifact."""

import hashlib
import json
from html.parser import HTMLParser
from urllib.parse import urlsplit

from PIL import Image, ImageStat

from lunar_sim.dem import SITES
from lunar_sim.photometry import MODELS
from tools.site import GUIDES, build


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.refs = []
        self.ids = set()
        self.feed(path.read_text())
        self.close()

    def handle_starttag(self, tag, attrs):
        for k, v in attrs:
            if k in {"href", "src"}:
                self.refs.append(v)
            if k == "id":
                assert v not in self.ids
                self.ids.add(v)


def test_field_guide(tmp_path):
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
    records = json.loads((tmp_path / "images/gallery.json").read_text())
    assert {r["site"] for r in records} == set(SITES)
    assert set(records[0]["models"]) == set(MODELS)
    for record in records:
        for model in record["models"]:
            with Image.open(tmp_path / "images" / f"{record['site']}-{model}.png") as im:
                assert im.size == (896, 504)
                assert ImageStat.Stat(im).stddev[0] > 8
    benchmark = json.loads((tmp_path / "results/photo-benchmark.json").read_text())
    assert set(benchmark["models"]) == set(MODELS)
    for m in benchmark["models"].values():
        assert m["max_abs_if"] < 0.00002


def test_offline_export(tmp_path):
    from tools.site import portable

    site = tmp_path / "site"
    build(site)
    dest = tmp_path / "guide.html"
    portable(site, dest)
    doc = dest.read_text()
    assert doc.count("data:image/png;base64,") == 14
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
