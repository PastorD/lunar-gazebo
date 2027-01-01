"""Reproduce the site gallery using the simulator's left stereo camera."""

import argparse
import json
import shutil
import tempfile
from pathlib import Path

from lunar_sim.dem import SITES
from lunar_sim.photometry import MODELS
from lunar_sim.render import snapshot
from lunar_sim.world import Config, Scene

# Independent poses, chosen to show lit faces and terrain silhouettes.
VIEWS = {
    # preset: public name, solar hour, yaw (east CCW), pitch (down), seed
    "mouton": ("Mons Mouton", 14, 0, 10, 42),
    "shackleton": ("Shackleton rim", 18, 135, 9, 44),
    "malapert": ("Malapert massif", 12, 225, 12, 47),
    "pole": ("South Pole", 6, 270, 10, 43),
    "connecting": ("Connecting Ridge", 14, 270, 8, 45),
    "gerlache": ("de Gerlache rim", 6, 180, 10, 46),
    "cabeus": ("Cabeus", 14, 225, 11, 49),
    "nobile": ("Nobile rim", 6, 135, 6, 48),
}
DOCS = Path(__file__).resolve().parents[1] / "docs"


def render(site: str, cache: Path, target: Path) -> dict[str, object]:
    """Render the selected camera pose and return its gallery metadata."""
    name, hour, yaw, pitch, seed = VIEWS[site]
    lat, lon = SITES[site]
    models = MODELS if site == "mouton" else ("hapke",)
    with tempfile.TemporaryDirectory() as work:
        cfg = Config(
            out=Path(work),
            cache=cache,
            lat=lat,
            lon=lon,
            hour=hour,
            yaw=yaw,
            camera_mount="mast",
            pitch=pitch,
            seed=seed,
            cameras=("stereo_left",),
            quality="fine",
            width=896,
            aa=2,
            disc_samples=5,
        )
        scene = Scene(cfg)
        scene.update(0, 0, False)
        meta = scene.metadata()
        snapshot(scene, models)
        for model in models:
            shutil.copyfile(cfg.out / f"stereo_left_{model}.png", target / f"{site}-{model}.png")
        return dict(
            site=site,
            name=name,
            lat=lat,
            lon=lon,
            hour=hour,
            season=cfg.season,
            yaw=yaw,
            pitch=pitch,
            seed=seed,
            models=list(models),
            elevation=round(meta["sun"]["elevation_deg"], 6),
            azimuth=round(meta["sun"]["azimuth_deg"], 6),
            datum=round(meta["datum_m"], 1),
            grid=meta["site"],
            dem_product=meta["dem_product"],
            radius_km=cfg.radius_km,
        )


def main() -> None:
    """Build the complete image gallery and write its JSON index."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Config.cache)
    parser.add_argument("--out", type=Path, default=DOCS / "images")
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    records = []
    for site in VIEWS:
        print(f"Rendering {site}", flush=True)
        records.append(render(site, args.cache, args.out))
    (args.out / "gallery.json").write_text(json.dumps(records, indent=2) + "\n")


if __name__ == "__main__":
    main()
