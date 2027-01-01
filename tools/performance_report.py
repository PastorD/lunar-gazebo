"""Summarize repeated live Gazebo drives without adding overlapping timers."""

import csv
import json
from collections.abc import Collection, Iterable, Mapping
from pathlib import Path
from typing import Any

import numpy as np

Record = dict[str, Any]
Repeats = dict[int, Record]

PROFILES = ("physics", "lidar", "native", "full")
METRICS = ("rtf", "sim_s", "wall_s", "setup_s", "distance_m", "displacement_m")


def _stats(values: Iterable[float]) -> dict[str, float]:
    q25, median, q75 = np.percentile(list(values), [25, 50, 75]).tolist()
    return {"median": median, "q25": q25, "q75": q75, "iqr": q75 - q25}


def _summary(soil: str, profile: str, runs: Collection[Record]) -> Record:
    summary: Record = {
        "soil": soil,
        "profile": profile,
        "repeat_count": len(runs),
        "stages": {},
        "rates": {},
    }
    for key in METRICS:
        summary[key] = _stats(t[key] for t in runs)
    for key in ("rolls", "surface_updates"):
        if all(key in t for t in runs):
            summary[key] = _stats(t[key] for t in runs)
    summary["renderers"] = sorted({t["renderer"] for t in runs if t["renderer"]})
    for name in sorted({name for t in runs for name in t["stages"]}):
        rows = [(t["stages"][name], t["sim_s"]) for t in runs if name in t["stages"]]
        costs = [1000 * s["wall_s"] / s["calls"] for s, _ in rows if s["calls"]]
        summary["stages"][name] = {
            "trials": len(rows),
            "calls": _stats(s["calls"] for s, _ in rows),
            "ms_per_sim_s": _stats(1000 * s["wall_s"] / dt for s, dt in rows),
            "ms_per_call": _stats(costs) if costs else None,
        }
    for name in sorted({name for t in runs for name in t["rates"]}):
        rows = [(t["rates"][name], t) for t in runs if name in t["rates"]]
        summary["rates"][name] = {
            "trials": len(rows),
            "target_hz": _stats(r["target_hz"] for r, _ in rows),
            "sim_hz": _stats(r["count"] / t["sim_s"] for r, t in rows),
            "wall_hz": _stats(r["count"] / t["wall_s"] for r, t in rows),
        }
    return summary


def _aggregate(trials: list[Record]) -> tuple[list[Record], list[Record], list[Record]]:
    groups: dict[tuple[str, str], Repeats] = {}
    for t in trials:
        runs = groups.setdefault((t["soil"], t["profile"]), {})
        if t["repeat"] in runs:
            raise ValueError("Duplicate repeat within a soil and profile")
        runs[t["repeat"]] = t

    def compare(
        rows: list[Record],
        baseline: str | None,
        previous: Repeats,
        runs: Repeats,
        soil: str,
        profile: str,
    ) -> None:
        """Add the paired wall-time changes for one soil and sensor profile."""
        # Compute same-repeat, normalized wall cost differences before taking medians.
        pairs = sorted(previous.keys() & runs.keys())
        if pairs:
            costs = [
                1000
                * (
                    runs[i]["wall_s"] / runs[i]["sim_s"]
                    - previous[i]["wall_s"] / previous[i]["sim_s"]
                )
                for i in pairs
            ]
            rows.append(
                {
                    "soil": soil,
                    "profile": profile,
                    "baseline": baseline,
                    "pairs": pairs,
                    "ms_per_sim_s": _stats(costs),
                }
            )

    summaries, increments, soil_changes = [], [], []
    for soil in dict.fromkeys(t["soil"] for t in trials):
        previous, baseline = {}, None
        for profile in PROFILES:
            runs = groups.get((soil, profile), {})
            if runs:
                summaries.append(_summary(soil, profile, runs.values()))
                compare(increments, baseline, previous, runs, soil, profile)
                if soil != "rigid":
                    rigid = groups.get(("rigid", profile), {})
                    compare(soil_changes, "rigid", rigid, runs, soil, profile)
            previous, baseline = runs, profile
    return summaries, increments, soil_changes


def _csv_row(t: Record) -> Record:
    row = {k: t[k] for k in ("soil", "profile", "repeat", "start_s", "end_s", *METRICS, "renderer")}
    for name in ("rolls", "surface_updates", "warmup_s", "pose_count"):
        row[name] = t.get(name)
    row["warnings"] = " | ".join(t["warnings"])
    for kind in ("stages", "rates"):
        for name, measurement in t[kind].items():
            for key, value in measurement.items():
                row[f"{kind}.{name}.{key}"] = value
    return row


def _range(stats: dict[str, float] | None, spec: str = ".3f") -> str:
    if stats is None:
        return "—"
    return f"{stats['median']:{spec}} [{stats['q25']:{spec}}, {stats['q75']:{spec}}]"


def _report(
    machine: Mapping[str, object],
    settings: Mapping[str, object],
    summaries: list[Record],
    increments: list[Record],
    soil_changes: list[Record],
    warnings: list[str],
) -> str:
    lines = [
        "# Gazebo drive performance",
        "",
        (
            "RTF is simulated seconds divided by elapsed wall seconds. At 1× the simulation keeps "
            "pace with real time. Brackets give the 25th and 75th percentiles around the median. "
            "Path is total horizontal travel and net is straight-line displacement."
        ),
        "",
        "| Soil | Profile | Runs | RTF | Sim s | Wall s | Path m | Net m | Setup s |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for s in summaries:
        metrics = ("rtf", "sim_s", "wall_s", "distance_m", "displacement_m", "setup_s")
        values = " | ".join(
            _range(s[k]) if k in ("rtf", "wall_s", "distance_m") else f"{s[k]['median']:.3f}"
            for k in metrics
        )
        lines.append(f"| {s['soil']} | {s['profile']} | {s['repeat_count']} | {values} |")
    if warnings:
        lines.extend(["", "## Warnings", "", *[f"- {w}" for w in warnings]])
    if increments:
        lines.extend(
            [
                "",
                "## Cost of enabling each layer",
                "",
                (
                    "Each pair uses the same repeat and soil. Positive differences mean more wall time "
                    "per simulated second. Negative differences can reflect noise and concurrent work."
                ),
                "",
                "| Soil | Change | Pairs | Added ms per sim s |",
                "|---|---|---:|---:|",
            ]
        )
        for row in increments:
            lines.append(
                f"| {row['soil']} | {row['baseline']} → {row['profile']} | "
                f"{len(row['pairs'])} | {_range(row['ms_per_sim_s'], '+.2f')} |"
            )
    if soil_changes:
        lines.extend(
            [
                "",
                "## Contact models compared with rigid contact",
                "",
                (
                    "Each pair uses the same profile and repeat. These differences include changes "
                    "in terrain updates and the actual path traveled under each contact model."
                ),
                "",
                "| Profile | Change | Pairs | Added ms per sim s |",
                "|---|---|---:|---:|",
            ]
        )
        for row in soil_changes:
            lines.append(
                f"| {row['profile']} | rigid → {row['soil']} | "
                f"{len(row['pairs'])} | {_range(row['ms_per_sim_s'], '+.2f')} |"
            )
    lines.extend(
        [
            "",
            "## Measured stages",
            "",
            (
                "Timers include nested work and can overlap across threads. Do not sum them. "
                "Each row uses runs that reported that timer. Per-call figures use each run’s mean "
                "and exclude runs with zero calls. Python timers count only the part of a call inside "
                "the measured window, so a partial call may appear shorter. "
                "The server timer includes rocker and soil work through entry to PostUpdate. "
                "Soil contact is nested in soil. Native render covers the shared OGRE 2 sensor pass. "
                "Native rates count received images and processed scans. Photometric rates count "
                "published images and scans."
            ),
            "",
        ]
    )
    for s in summaries:
        lines.extend([f"### {s['soil']} · {s['profile']}", ""])
        if s["renderers"]:
            lines.extend(["Photometric backend " + ", ".join(s["renderers"]), ""])
        if "rolls" in s:
            lines.extend(
                [
                    (
                        f"Terrain window rolls {_range(s['rolls'], '.2g')} · "
                        f"SCM surface updates {_range(s['surface_updates'], '.2g')}"
                    ),
                    "",
                ]
            )
        if s["rates"]:
            lines.extend(
                [
                    "| Stream | Runs | Target Hz | Per sim s | Per wall s |",
                    "|---|---:|---:|---:|---:|",
                ]
            )
            for name, rate in s["rates"].items():
                lines.append(
                    f"| `{name}` | {rate['trials']} | {rate['target_hz']['median']:g} | "
                    f"{_range(rate['sim_hz'], '.2f')} | {_range(rate['wall_hz'], '.2f')} |"
                )
            lines.append("")
        if s["stages"]:
            lines.extend(
                [
                    "| Timer | Runs | Calls | ms per call | ms per sim s |",
                    "|---|---:|---:|---:|---:|",
                ]
            )
            for name, stage in s["stages"].items():
                lines.append(
                    f"| `{name}` | {stage['trials']} | {stage['calls']['median']:g} | "
                    f"{_range(stage['ms_per_call'], '.4g')} | {_range(stage['ms_per_sim_s'], '.4g')} |"
                )
            lines.append("")
    for heading, data in [("Machine", machine), ("Settings", settings)]:
        lines.extend([f"## {heading}", ""])
        for key, value in data.items():
            text = value if isinstance(value, str) else json.dumps(value, ensure_ascii=False)
            lines.append(f"- **{key.replace('_', ' ')}** {text}")
        lines.append("")
    return "\n".join(lines)


def write_report(
    out: Path, machine: Mapping[str, object], settings: Mapping[str, object], trials: list[Record]
) -> Record:
    """Write machine-readable trial data, a Markdown report and a terminal overview."""
    if not trials:
        raise ValueError("No completed benchmark trials")
    summaries, increments, soil_changes = _aggregate(trials)
    report = {
        "machine": machine,
        "settings": settings,
        "trials": trials,
        "summaries": summaries,
        "increments": increments,
        "soil_changes": soil_changes,
    }
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    rows = [_csv_row(t) for t in trials]
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with (out / "trials.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    warnings = [
        f"{t['soil']} {t['profile']} run {t['repeat']} — {w}" for t in trials for w in t["warnings"]
    ]
    (out / "report.md").write_text(
        _report(machine, settings, summaries, increments, soil_changes, warnings)
    )
    print("Soil          Profile  Runs  RTF [p25, p75]             Path (m)")
    for s in summaries:
        print(
            f"{s['soil']:<14}{s['profile']:<9}{s['repeat_count']:<6}{_range(s['rtf']):<27}"
            f"{s['distance_m']['median']:.3f}"
        )
    print(f"{len(warnings)} warnings. See {out / 'report.md'} for stage timings and sensor rates.")
    return report
