"""Build the offline side-view blade study gallery from validated exports."""

import csv
import html
import json
from pathlib import Path

from analysis.rotor_blades.blade_rpm_response import BLADES


ROOT = Path("videoanalysis")
RESULTS = ROOT / "results"


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def link(path: Path, label: str) -> str:
    if not path.exists():
        raise FileNotFoundError(path)
    return f'<a href="{html.escape(path.relative_to(ROOT).as_posix(), quote=True)}">{html.escape(label)}</a>'


def image(path: Path, caption: str) -> str:
    return f'<figure>{link(path, caption)}<br><img loading="lazy" src="{path.relative_to(ROOT).as_posix()}" alt="{html.escape(caption, quote=True)}"><figcaption>{html.escape(caption)}</figcaption></figure>'


def table(headers: list[str], rows: list[list[str]]) -> str:
    return ("<table><thead><tr>" + "".join(f"<th>{html.escape(value)}</th>" for value in headers)
            + "</tr></thead><tbody>" + "".join("<tr>" + "".join(f"<td>{value}</td>" for value in row) + "</tr>" for row in rows)
            + "</tbody></table>")


def main() -> None:
    directories = sorted(path.parent.parent for path in RESULTS.glob("*_sideview/phase_guided/comparison.json"))
    if len(directories) != 4:
        raise ValueError(f"Expected original plus three eligible sibling studies, found {len(directories)}")
    sections = []
    summary_rows = []
    threshold_rows = []
    for directory in directories:
        name = directory.name.removesuffix("_sideview")
        comparison = read_json(directory / "phase_guided" / "comparison.json")
        threshold = read_json(directory / "threshold_sensitivity.json")
        old = comparison["baseline"]["primary_row"]
        new = comparison["baseline_plus_guided"]["primary_row"]
        added_primary = new["blade_passes"] - old["blade_passes"]
        summary_rows.append([
            f'<a href="#{name}">{html.escape(name)}</a>', str(new["revolutions"]),
            f'{old["blade_passes"]} &rarr; {new["blade_passes"]} / {new["expected_passes"]}',
            f'+{added_primary}',
            f'{old["any_position_revolutions"]} &rarr; {new["any_position_revolutions"]} ({100 * new["any_position_revolutions"] / new["revolutions"]:.1f}%)',
            f'{old["all_four_revolutions"]} &rarr; {new["all_four_revolutions"]}',
        ])
        threshold_rows.append([
            html.escape(name.split("_")[0]), str(threshold["primary_row_positions"]),
            str(threshold["all_variants_survived"]), str(threshold["all_variants_within_two_pixels"]),
            f'{threshold["position_range_median_pixels"]:.2f}', f'{threshold["position_range_p95_pixels"]:.2f}',
        ])
        contents = [f'<section id="{name}"><h2>{html.escape(name)}</h2>']
        contents.append("<p>" + " | ".join(
            link(directory / "phase_guided" / filename, label)
            for filename, label in (
                ("blade_positions.csv", "Per-passage positions/RPM CSV"), ("events.json", "Full event measurements"),
                ("curve_fits.csv", "Quadratic coefficients"), ("comparison.json", "Coverage comparison"),
                ("proposals.csv", "Rejected/accepted proposals"),
            )) + " | " + link(directory / "threshold_sensitivity.csv", "Threshold sensitivity CSV") + "</p>")
        contents.append(
            f'<p>Newly measured primary-row passes: <b>{added_primary}</b>. '
            f'Overlapping original/guided positions: {comparison["overlap_comparison_count"]}; median absolute difference '
            f'{comparison["overlap_median_absolute_x_difference_pixels"]:.3f} pixels, 95th percentile '
            f'{comparison["overlap_p95_absolute_x_difference_pixels"]:.3f} pixels. This is consistency, not independent accuracy.</p>'
        )
        contents.append(image(directory / "phase_guided" / "blade_positions_vs_rpm.png", "Per-blade measured image position versus motor-derived rotor RPM"))
        contents.append(image(directory / "phase_guided" / "blade_rpm_curves.png", "Overlapping descriptive quadratic fits; no extrapolation"))
        if (directory / "collective_response.json").exists():
            collective = read_json(directory / "collective_response.json")
            alignment = read_json(directory / "rpm_video_alignment.json")
            fit = alignment["fit"]
            contents.append(
                f'<p>Video &rarr; experiment receipt axis: add <b>{fit["telemetry_seconds_equals_video_seconds_plus"]:.2f} seconds</b>. '
                f'Per-turn motor-integral RMS mismatch: {fit["relative_cycle_rmse_percent"]:.2f}%. '
                'This fitted signal alignment is not a UTC camera timestamp or a subframe synchronization accuracy claim.</p>'
            )
            contents.append(image(directory / "blade_collective_timeline.png", "Blade positions, rotor RPM and active collective on one fitted receipt timeline"))
            contents.append(
                f'<p>Settled active-hold, steady-speed measurements before segmentation robustness: '
                f'{collective["eligible_before_threshold_validation"]}; after requiring three surviving threshold variants '
                f'within two pixels: <b>{collective["eligible_collective_rows"]}</b>. '
                + link(directory / "collective_measurements.csv", "All associations and exclusion reasons")
                + " | " + link(directory / "collective_response.json", "Collective statistics and exact windows") + "</p>"
            )
            for band in collective["bands"]:
                if not band["plot"]:
                    contents.append(
                        f'<p>{band["rotor_rpm_center"]:.1f} rotor RPM: {band["eligible_samples"]} robust settled observations, '
                        'but insufficient replicated collective variation for a response curve.</p>'
                    )
                    continue
                contents.append(image(directory / band["plot"], f'Settled collective response at {band["rotor_rpm_center"]:.1f} rotor RPM, within +/-3% motor RPM'))
                rows = []
                for blade, details in band["blades"].items():
                    absolute = details["absolute_position_levels"]
                    relative = details["root_relative_levels"]
                    if len(absolute) < 2:
                        rows.append([BLADES[blade][0], str(details["samples"]), "Insufficient replicated range", "&mdash;", "&mdash;"])
                        continue
                    extent = f'{absolute[0]["collective_fraction_bin_center"] * 100:.0f}% &rarr; {absolute[-1]["collective_fraction_bin_center"] * 100:.0f}%'
                    relative_delta = f'{details["root_relative_high_minus_low_pixels"]:+.2f}' if len(relative) >= 2 else "&mdash;"
                    rows.append([BLADES[blade][0], str(details["samples"]), extent,
                                 f'{details["absolute_high_minus_low_pixels"]:+.2f}', relative_delta])
                contents.append(table(["Blade", "Accepted samples", "Replicated collective range", "High minus low x (pixels)",
                                       "High minus low root-relative x (pixels)"], rows))
                contents.append("<p>Endpoints can differ by blade; this table is not a matched-endpoint comparison across blades. "
                                "Positive means rightward at the higher electrical collective. Lines join observed bin medians, not fitted physical laws.</p>")
        else:
            with (directory / "phase_guided" / "curve_fits.csv").open(newline="") as stream:
                fits = list(csv.DictReader(stream))
            contents.append(table(
                ["Blade", "Samples", "Quadratic R squared", "Residual RMS (pixels)"],
                [[BLADES[row["blade"]][0], row["samples"], f'{float(row["r_squared"]):.3f}',
                  f'{float(row["residual_rmse_pixels"]):.2f}'] for row in fits],
            ))
            contents.append("<p>Collective command was fixed at 0.342 in the original experiment. "
                            "Yellow following blue now has R squared approximately 0.007: the earlier apparent speed trend is not supported by the larger sample.</p>")
        contents.append("<details><summary>Recovered-measurement visual evidence</summary>"
                        + image(directory / "phase_guided" / "recovered_validation.jpg", "Representative recovered passages; crosses show interpolated positions, not exact-frame manual labels")
                        + "</details></section>")
        sections.extend(contents)
    ineligible = []
    for path in sorted(RESULTS.glob("*_sideview/eligibility.json")):
        data = read_json(path)
        name = data["experiment"]
        contacts = list((ROOT / "inventory" / name).glob("video-fd149bea-*_contact.jpg"))
        if len(contacts) != 1:
            raise ValueError(f"Expected exactly one side contact sheet for {name}")
        extra = " Saved telemetry/snapshot missing." if "114153" in name else " Snapshot incomplete; no valid rotating sequence."
        ineligible.append([
            html.escape(name), f'{data["observed_seconds"]:.1f}', str(data["decoded_frames"]),
            f'{data["validated_blue_passages"]} blue / {data["validated_red_passages"]} red',
            "No validated full rotating excursions." + extra,
            link(contacts[0], "Side contact sheet") + " | " + link(path, "Full-decode eligibility"),
        ])
    document = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>RAWES side-view blade mapping study</title><style>
body{font:16px/1.6 system-ui,sans-serif;max-width:1450px;margin:35px auto;padding:0 24px;color:#182330;background:#f8fafc}
h1,h2,h3{line-height:1.2}h2{padding-top:25px}a{color:#1454a0}img{max-width:100%;height:auto;background:white}
table{border-collapse:collapse;display:block;overflow:auto;background:white;margin:20px 0;width:100%}
td,th{padding:10px 12px;border:1px solid #d5dce3;text-align:left;vertical-align:top}th{background:#e8eef5}
section{border-top:3px solid #d9e3ed;margin-top:45px}figure{margin:30px 0}figcaption{font-size:.9em;color:#435567}
.notice{border-left:6px solid #db9b25;background:#fff3d4;padding:15px 25px}.good{border-left:6px solid #16825d;background:#e8f7ed;padding:15px 25px}
code{background:#e8eef5;padding:2px 6px}pre{white-space:pre-wrap;background:#e8eef5;padding:20px}li{margin:8px 0}
</style></head><body><h1>Side-view blade mapping: RPM-guided recovery and collective response</h1>
<p>Offline study of the original November recording and all six December sibling experiments.
Only concrete saved recordings, MAVLink exports, parameters and captured scripts were used; no journal queries or hardware operations.
Quantitative front-view tracking was discarded: those cameras delivered roughly 7-9 frames per second versus roughly 30 for the side views.</p>
<div class="good"><b>Bottom line:</b> RPM-guided, image-confirmed phase selection recovered more real blade passages without relaxing the original measurement gates.
The best collective recording is <b>20261202T111229Z_step-collective_c1843e3e</b>: approximately <b>54.2 rotor RPM</b>
through a long stepped collective sweep. Its yellow-following-blue trace changes substantially, but not as a smooth universal collective law.</div>
<h2>What changed, and how much better?</h2>
<p>Baseline and guided methods are compared on the same independently observed blue-to-blue intervals.
The combined method retains an existing passage unless a guided one adds a strict superset of measured image rows.
"Pass" means one blade in one revolution; "some information" means at least one measured blade in that revolution.
The table uses the <b>primary image row y=260</b>, the same row used for RPM and collective conclusions.</p>
""" + table(["Experiment", "Observed revolutions", "Measured passes: baseline to combined", "New passes",
             "Revolutions with some information", "All-four revolutions"], summary_rows) + """
<p>For the original experiment: <b>151 to 193 primary-row passes (+27.8%)</b>, and <b>55/67 to 64/67 revolutions with information
(82.1% to 95.5%)</b>. These are detector-yield improvements, not a 95.5% absolute accuracy claim.
Across the four mapped recordings, <b>353 additional primary-row blade passes</b> were measured.
Counting any of the three rows gives 153 to 195 passes in the original and 372 additional passes across all four recordings,
but that more permissive count is not the main quality metric.</p>
<div class="notice"><b>Auxiliary-row caution:</b> the raw event exports retain original y=160/y=360 measurements for auditability.
Some December auxiliary-row fits select implausible background features, despite passing the original uniqueness/width gates.
Those rows were not threshold-audited and are <b>not used for the RPM or collective conclusions</b>.
Use the primary-row plots and the explicit threshold-robust subset, not raw auxiliary fits, for quantitative interpretation.</div>
<h2>Most useful collective finding</h2>
<ul><li>At approximately 54.2 rotor RPM, yellow following blue has a replicated median x of about
<b>1060.19 pixels at 35% collective</b> versus <b>1048.84 at 45%</b> and <b>1047.22 at 85%</b>.
The 35% to 85% change is <b>-12.97 pixels</b> in the image and <b>-5.70 pixels</b> after subtracting the cyan root reference.
This feature survives the stricter threshold test; root/body movement explains part, not all, of the image displacement.</li>
<li>Red and blue are much more stable over that same high-speed sweep. Yellow following red is mostly visible at low collective;
its lack of high-collective data is <b>missing visibility, not proof of no response</b>.</li>
<li>The other two experiments do <b>not</b> yield the same signed yellow response: at their 35%/100% holds, yellow following blue
moves rightward. The samples are different runs and operating histories; identities of the two yellow blades are temporal passage
labels, not independently established black-tip identities. Do not combine these into one physical calibration.</li>
<li>The rapid 0.5-second collective steps in the later sweep were excluded from settled response plots. Only the longer holds
support equilibrium-like comparisons; even those are not controlled causal measurements.</li></ul>
<h2>Image robustness audit</h2>
<p>All accepted primary-row measurements were independently re-decoded at three prespecified white/wood thresholds:
(200,25), (215,35), (230,45). Original-threshold results reproduced within one millionth of a pixel.
Perturbations can make a passage unmeasurable; these losses are reported rather than silently ignored.</p>
""" + table(["Experiment", "Primary positions", "All 3 thresholds survive", "All 3 within 2 pixels",
             "Median range, survivors (pixels)", "95th percentile range, survivors (pixels)"], threshold_rows) + """
<div class="notice"><b>Important qualification:</b> approximately half the December positions fail the strict three-threshold audit,
mostly by becoming ambiguous or unmeasurable under a perturbation. Therefore the RPM maps retain and expose all originally accepted
measurements, but <b>collective-response plots use only threshold-robust observations</b>. This sacrifices yield and may introduce
visibility selection bias. Surviving threshold spread is not an accuracy bound.</div>
<h2>Measurement definition and safeguards</h2>
<ul><li>Image x is measured at fixed image rows 160, 260 and 360, at the observed uppermost cyan-root-marker phase; primary row is 260.
This is <b>not a direct measurement of the nearest-camera blade tip</b>. Blur, clipping and perspective prevent that stronger claim.
No pixel-to-length or pixel-to-angle calibration was available.</li>
<li>Actual presentation timestamps are used; nominal container frame rates and random frame seeking are not trusted.
All side videos were fully decoded, including the long, unfinalized recording that has no saved telemetry.</li>
<li>Motor-shaft RPM is divided by the user-supplied 10.88 ratio. RPM is integrated between independently observed blue passages;
turns disagreeing by more than 5% or lacking complete telemetry are excluded from phase refinement. There is no extrapolation.</li>
<li>Predicted phase alone never creates a measurement: six observed marker points, at least five local samples,
marker residual at most two pixels, observed bracketing and at most 0.06 seconds of phase correction are required.
Position interpolation still needs three bracketed image samples within 0.065 seconds, with original width/uniqueness gates.</li>
<li>December gaps are joined only when actual observed segments are separated by at most 0.5 seconds and motor-implied travel
of at most 0.22 turns. No synthetic connector observation is inserted. Denominators are observed complete excursions,
not a manually certified count of every physical revolution.</li>
<li>Collective is reconstructed from recorded servo outputs:
<code>((servo1 + servo2 + servo3) / 3 - 1275) / 350</code>, for the captured H3 mixer and trims.
The active sweep input was <code>RAWES_THR</code>; <code>RAWES_COL</code> stayed at 0.342, and latched <code>OL_COL</code>
alone is not evidence that a command was currently applied. This is electrical output, <b>not measured blade pitch</b>.</li>
<li>Collective association requires observed armed active mode-3 hold, nearby actual servo telemetry within 0.15 seconds,
command/output agreement within 0.01, at least two seconds after a command and half a second before the next.
Steady RPM means within 3% of a modal band for at least 12 seconds and at least ten estimated turns.
Local passage RPM must also lie in that band.</li>
<li>No yaw-rate exclusion was imposed. Cyclic control, yaw, rig attitude, root motion and changing perspective remain confounders.
Root-relative offsets remove translation only, not full rigid-body motion. Error bars are bin interquartile spread, not confidence intervals.</li>
<li>RPM quadratics are descriptive fits over observed ranges. In the collective-sweep recordings their RPM association is confounded
by collective and time; they are not isolated speed-response laws.</li></ul>
<h2>Recordings that do not support rotating-blade maps</h2>
<p>All frames of these side recordings were decoded. Supported roots were visible throughout, but no validated blue/red rotating excursions
or fixed-phase blade events were found. Duration alone does not make a four-blade rotating map identifiable.</p>
""" + table(["Experiment", "Seconds", "Decoded frames", "Validated passages", "Reason", "Evidence"], ineligible) + """
<h2>Per-experiment maps, overlapping curves and collective plots</h2>
""" + "".join(sections) + """
<section><h2>Reproduction and exports</h2><p>
""" + link(ROOT / "inventory" / "inventory.json", "Complete saved-file inventory") + " | " + link(ROOT / "inventory" / "videos.csv", "All video timing metadata") + """
</p><p>Reusable analysis modules are in the repository's analysis package. From the repository root:</p>
<pre>uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_experiment_maps &lt;December-experiment-name&gt;
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_measurement_validation &lt;side-video-path&gt; &lt;analysis-directory&gt; --camera december-side
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.blade_collective_response &lt;December-experiment-name&gt;
uv run --no-sync --with opencv-python-headless python -m analysis.rotor_blades.rotor_study_report</pre>
<p>Paths and exact flags for the original baseline and synchronization are documented in the corresponding module docstrings.
Per-event raw measurements, rejected proposals, inconsistent motor-turn flags, threshold failures and collective exclusions remain in CSV/JSON.
There is no smoothing of raw RPM glitches, no discarded yaw interval and no fabricated four-blade completion.</p></section>
</body></html>"""
    output = ROOT / "rotor_blade_study.html"
    output.write_text(document, encoding="utf-8")
    print(f"Saved {output.resolve()}; {len(directories)} mapped recordings, {len(ineligible)} ineligible recordings.")


if __name__ == "__main__":
    main()
