# -*- coding: utf-8 -*-
"""
Generate target-vs-actual-max comparison plots for the configured AIO sequence.

This is the standalone version of the 40-point comparison workflow. It reads
the main TXT log, finds full-output hold segments, and produces:
- force_space_target_vs_actual_max.png
- torque_space_target_vs_actual_max.png
"""

from __future__ import annotations

import io
from pathlib import Path
import re
import sys

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


LOG_PATH = r"c:/Users/pc/data_collection_zhuang_AIO_xForce_test.txt"
OUTPUT_DIR = Path("aio_force_torque_plots") / "40_point_runs"
MEASURED_SENSOR_TO_ROBOT_SIGN = -1.0
LINK_LENGTH_M = 0.06
BASELINE_T0 = 0.2
BASELINE_T1 = 0.9
AO_START_SEC = 1.2


def save_current_figure(name: str, output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(output_dir / f"{name}.png", dpi=200)
    plt.close()


def sensor_rotation_angle_deg(upper_deg: pd.Series, lower_deg: pd.Series) -> pd.Series:
    # Positive angle rotates counter-clockwise; negative rotates clockwise.
    # The upper angle is intentionally unused for this sensor-frame correction.
    _ = upper_deg
    return lower_deg - 180.0


def rotate_sensor_force_to_robot(
    sensor_fx: pd.Series,
    sensor_fy: pd.Series,
    upper_deg: pd.Series,
    lower_deg: pd.Series,
) -> tuple[pd.Series, pd.Series, pd.Series]:
    correction_deg = sensor_rotation_angle_deg(upper_deg, lower_deg)
    theta = np.deg2rad(correction_deg)
    c = np.cos(theta)
    s = np.sin(theta)
    return c * sensor_fx - s * sensor_fy, s * sensor_fx + c * sensor_fy, correction_deg


def _columns_for(ncol: int) -> tuple[list[str], str]:
    if ncol == 14:
        return [
            "time_sec", "time_nsec", "v0", "v1",
            "FHx", "FHy",
            "upper_deg", "lower_deg",
            "robot_fx_cmd", "robot_fy_cmd",
            "upper_torque", "lower_torque",
            "upper_volt", "lower_volt",
        ], "old_aio_14"
    if ncol == 16:
        return [
            "time_sec", "time_nsec", "v0", "v1",
            "FHx", "FHy", "dFHx", "dFHy",
            "upper_deg", "lower_deg",
            "robot_fx_cmd", "robot_fy_cmd",
            "upper_torque", "lower_torque",
            "upper_volt", "lower_volt",
        ], "old_aio_16"
    if ncol == 19:
        return [
            "time_sec", "time_nsec", "v0", "v1",
            "FHx", "FHy", "dFHx", "dFHy",
            "upper_deg", "lower_deg",
            "sensor_fx_cmd", "sensor_fy_cmd",
            "robot_fx_cmd", "robot_fy_cmd",
            "upper_torque", "lower_torque",
            "upper_volt", "lower_volt",
            "output_enabled",
        ], "old_aio_19"
    if ncol == 21:
        return [
            "time_sec", "time_nsec", "v0", "v1",
            "FHx", "FHy",
            "upper_deg", "lower_deg",
            "sensor_fx_cmd", "sensor_fy_cmd",
            "robot_fx_cmd", "robot_fy_cmd",
            "upper_torque", "lower_torque",
            "upper_volt", "lower_volt",
            "output_enabled",
            "d_upper_deg", "d_lower_deg",
            "upper_hold_volt", "lower_hold_volt",
        ], "old_aio_21"
    if ncol == 23:
        return [
            "time_sec", "time_nsec", "v0", "v1",
            "FHx", "FHy", "dFHx", "dFHy",
            "upper_deg", "lower_deg",
            "sensor_fx_cmd", "sensor_fy_cmd",
            "robot_fx_cmd", "robot_fy_cmd",
            "upper_torque", "lower_torque",
            "upper_volt", "lower_volt",
            "output_enabled",
            "d_upper_deg", "d_lower_deg",
            "upper_hold_volt", "lower_hold_volt",
        ], "old_aio_23"
    raise ValueError(f"No known 40-point AIO column schema for ncol={ncol}")


def _read_csv(path: str) -> pd.DataFrame:
    try:
        raw = pd.read_csv(path, header=None, encoding="latin1", on_bad_lines="skip")
    except Exception:
        text = Path(path).read_text(encoding="latin1", errors="replace")
        text = text.replace("\r\n", "\n").replace("\r", "\n").replace("\\n", "\n")
        raw = pd.read_csv(io.StringIO(text), header=None, encoding="latin1", on_bad_lines="skip")
    raw = raw.dropna(axis=1, how="all")

    if raw.shape[1] not in [14, 16, 19, 21, 23]:
        text = Path(path).read_text(encoding="latin1", errors="replace")
        text = text.replace("\r\n", "\n").replace("\r", "\n").replace("\\n", "\n")
        raw2 = pd.read_csv(io.StringIO(text), header=None, encoding="latin1", on_bad_lines="skip")
        raw2 = raw2.dropna(axis=1, how="all")
        if raw2.shape[1] in [14, 16, 19, 21, 23]:
            raw = raw2
        else:
            number_pattern = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")
            values = np.array(number_pattern.findall(text), dtype=float)
            width = 23
            remainder = len(values) % width
            if remainder:
                values = values[:len(values) - remainder]
            if len(values) == 0:
                raise ValueError("No complete 23-column rows found in flattened CSV repair.")
            raw = pd.DataFrame(values.reshape((-1, width)))
    return raw


def read_log(path: str) -> tuple[pd.DataFrame, int, str]:
    raw = _read_csv(path)
    ncol = raw.shape[1]
    columns, format_name = _columns_for(ncol)
    raw.columns = columns
    df = raw.copy()
    for col in columns:
        df[col] = pd.to_numeric(df[col], errors="coerce")
    df = df.dropna().reset_index(drop=True)
    if len(df) == 0:
        raise ValueError("No valid rows found. Check file content and CSV format.")
    return df, ncol, format_name


def prepare_dataframe(df: pd.DataFrame, ncol: int, format_name: str) -> pd.DataFrame:
    df = df.copy()
    df["time"] = df["time_sec"] + df["time_nsec"] * 1e-9
    df["time"] = df["time"] - df["time"].iloc[0]

    if "output_enabled" not in df.columns:
        df["output_enabled"] = (df["time"] > AO_START_SEC).astype(float)
    else:
        df["output_enabled"] = df["output_enabled"].clip(lower=0.0, upper=1.0)

    if "sensor_fx_cmd" not in df.columns:
        df["sensor_fx_cmd"] = 0.0
        df["sensor_fy_cmd"] = 0.0
    if "robot_fx_cmd" not in df.columns:
        df["robot_fx_cmd"] = 0.0
        df["robot_fy_cmd"] = 0.0

    df["active_robot_fx"] = df["robot_fx_cmd"] * df["output_enabled"]
    df["active_robot_fy"] = df["robot_fy_cmd"] * df["output_enabled"]
    df["target_sensor_fx"] = df["sensor_fx_cmd"] * df["output_enabled"]
    df["target_sensor_fy"] = df["sensor_fy_cmd"] * df["output_enabled"]

    if {"upper_deg", "lower_deg"}.issubset(df.columns):
        df["sensor_rotation_deg"] = sensor_rotation_angle_deg(df["upper_deg"], df["lower_deg"])

    if {"FHx", "FHy", "upper_deg", "lower_deg"}.issubset(df.columns):
        # Recompute from raw calibrated sensor-frame force so old logs written
        # with an older rotation formula still generate corrected 40-point plots.
        baseline_df = df[(df["time"] >= BASELINE_T0) & (df["time"] <= BASELINE_T1)]
        if len(baseline_df) == 0:
            baseline_df = df[df["time"] < BASELINE_T1]
        if len(baseline_df) == 0:
            raise ValueError("No baseline samples found.")
        dfx_sensor = df["FHx"] - baseline_df["FHx"].mean()
        dfy_sensor = df["FHy"] - baseline_df["FHy"].mean()
        df["dFHx"], df["dFHy"], df["sensor_rotation_deg"] = rotate_sensor_force_to_robot(
            dfx_sensor,
            dfy_sensor,
            df["upper_deg"],
            df["lower_deg"],
        )
        df["dFHx_robot"] = df["dFHx"]
        df["dFHy_robot"] = df["dFHy"]
    elif "dFHx" in df.columns and "dFHy" in df.columns:
        df["dFHx_robot"] = df["dFHx"]
        df["dFHy_robot"] = df["dFHy"]
    else:
        raise ValueError("40-point comparison needs dFHx/dFHy or FHx/FHy with angles.")

    return df


def active_command_segments(
    df: pd.DataFrame,
    enabled_threshold: float = 1e-4,
    min_samples: int = 3,
) -> list[tuple[int, int]]:
    mask = np.asarray(df["output_enabled"] > enabled_threshold)
    segments: list[tuple[int, int]] = []
    start: int | None = None

    for idx, is_active in enumerate(mask):
        if is_active and start is None:
            start = idx
        elif not is_active and start is not None:
            if idx - start >= min_samples:
                segments.append((start, idx))
            start = None

    if start is not None and len(mask) - start >= min_samples:
        segments.append((start, len(mask)))

    return segments


def add_five_bar_schematic_inset(ax, df: pd.DataFrame) -> None:
    if not {"upper_deg", "lower_deg"}.issubset(df.columns):
        return
    angles = df[["upper_deg", "lower_deg"]].apply(pd.to_numeric, errors="coerce").dropna()
    if len(angles) == 0:
        return

    upper_deg = float(angles["upper_deg"].iloc[0])
    lower_deg = float(angles["lower_deg"].iloc[0])
    theta_u = np.deg2rad(upper_deg)
    theta_l = np.deg2rad(lower_deg)

    base = np.array([0.0, 0.0])
    elbow_upper = np.array([LINK_LENGTH_M * np.cos(theta_u), LINK_LENGTH_M * np.sin(theta_u)])
    elbow_lower = np.array([LINK_LENGTH_M * np.cos(theta_l), LINK_LENGTH_M * np.sin(theta_l)])
    end_effector = elbow_upper + elbow_lower

    inset_ax = ax.inset_axes([0.58, 0.08, 0.36, 0.36], zorder=20)
    inset_ax.set_facecolor("white")
    inset_ax.patch.set_alpha(0.96)
    inset_ax.patch.set_edgecolor("0.35")
    inset_ax.patch.set_linewidth(0.8)

    upper_chain = np.vstack([base, elbow_upper, end_effector])
    lower_chain = np.vstack([base, elbow_lower, end_effector])
    inset_ax.plot(upper_chain[:, 0] * 1000.0, upper_chain[:, 1] * 1000.0, color="0.20", linewidth=1.5)
    inset_ax.plot(lower_chain[:, 0] * 1000.0, lower_chain[:, 1] * 1000.0, color="0.20", linewidth=1.5)
    inset_ax.scatter(0.0, 0.0, color="0.15", marker="s", s=34, zorder=5)
    inset_ax.scatter(
        [elbow_upper[0] * 1000.0, elbow_lower[0] * 1000.0],
        [elbow_upper[1] * 1000.0, elbow_lower[1] * 1000.0],
        color="white",
        edgecolors="0.20",
        s=28,
        zorder=6,
    )
    inset_ax.scatter(
        end_effector[0] * 1000.0,
        end_effector[1] * 1000.0,
        color="tab:red",
        edgecolors="black",
        linewidths=0.4,
        s=54,
        zorder=7,
    )

    angle_text = (
        f"upper angle = {upper_deg:.1f} deg\n"
        f"lower angle = {lower_deg:.1f} deg\n"
        f"link = {LINK_LENGTH_M:.2f} m"
    )
    if "sensor_rotation_deg" in df.columns:
        rotation = pd.to_numeric(df["sensor_rotation_deg"], errors="coerce").dropna()
        if len(rotation) > 0:
            angle_text += f"\nsensor rot = {float(rotation.iloc[0]):.1f} deg"

    inset_ax.text(
        0.02,
        0.98,
        angle_text,
        transform=inset_ax.transAxes,
        fontsize=6,
        ha="left",
        va="top",
        bbox=dict(facecolor="white", edgecolor="0.75", alpha=0.78, pad=1.2),
    )
    inset_ax.set_xlim(-120.0, 120.0)
    inset_ax.set_ylim(0.0, 120.0)
    inset_ax.set_aspect("equal", adjustable="box")
    inset_ax.set_xlabel("x [mm]", fontsize=7)
    inset_ax.set_ylabel("y [mm]", fontsize=7)
    inset_ax.tick_params(labelsize=7)
    inset_ax.grid(True, alpha=0.25)


def measured_robot_force(df: pd.DataFrame) -> tuple[pd.Series, pd.Series]:
    # The force sensor reports the endpoint reaction force. Negate it to compare
    # against the robot-frame force command applied to the endpoint.
    return (
        MEASURED_SENSOR_TO_ROBOT_SIGN * df["dFHx_robot"],
        MEASURED_SENSOR_TO_ROBOT_SIGN * df["dFHy_robot"],
    )


def sensor_inferred_torque(df: pd.DataFrame) -> tuple[pd.Series, pd.Series]:
    theta_u = np.deg2rad(df["upper_deg"])
    theta_l = np.deg2rad(df["lower_deg"])

    measured_robot_fx, measured_robot_fy = measured_robot_force(df)

    upper_torque_from_sensor = (
        measured_robot_fx * (-np.sin(theta_u) * LINK_LENGTH_M)
        + measured_robot_fy * (np.cos(theta_u) * LINK_LENGTH_M)
    )
    lower_torque_from_sensor = (
        measured_robot_fx * (-np.sin(theta_l) * LINK_LENGTH_M)
        + measured_robot_fy * (np.cos(theta_l) * LINK_LENGTH_M)
    )
    return upper_torque_from_sensor, lower_torque_from_sensor


def safe_name(text: str) -> str:
    return "".join(ch if ch.isalnum() or ch in "._-" else "_" for ch in text)


def angle_token(deg: float) -> str:
    sign = "p" if deg >= 0 else "m"
    return f"{sign}{abs(deg):06.2f}"


def initial_angle_label(df: pd.DataFrame) -> str:
    if {"upper_deg", "lower_deg"}.issubset(df.columns):
        angles = df[["upper_deg", "lower_deg"]].apply(pd.to_numeric, errors="coerce").dropna()
        if len(angles) > 0:
            upper_deg = float(angles["upper_deg"].iloc[0])
            lower_deg = float(angles["lower_deg"].iloc[0])
            label = f"upper_{angle_token(upper_deg)}deg_lower_{angle_token(lower_deg)}deg"
            if "sensor_rotation_deg" in df.columns:
                rotation = pd.to_numeric(df["sensor_rotation_deg"], errors="coerce").dropna()
                if len(rotation) > 0:
                    rot_deg = float(rotation.iloc[0])
                    label = f"sensor_rot_{angle_token(rot_deg)}deg_{label}"
            return label
    return "initial_angle_unknown"


def make_run_output_dir(base_output_dir: Path, angle_label: str) -> Path:
    run_name = safe_name(angle_label)
    run_dir = base_output_dir / run_name
    suffix = 2
    while run_dir.exists():
        run_dir = base_output_dir / f"{run_name}_{suffix:02d}"
        suffix += 1
    run_dir.mkdir(parents=True, exist_ok=False)
    return run_dir


def hold_segments(
    output_enabled: pd.Series,
    enabled_threshold: float = 0.999,
    min_samples: int = 3,
) -> list[tuple[int, int]]:
    mask = np.asarray(output_enabled >= enabled_threshold)
    segments: list[tuple[int, int]] = []
    start: int | None = None

    for idx, is_hold in enumerate(mask):
        if is_hold and start is None:
            start = idx
        elif not is_hold and start is not None:
            if idx - start >= min_samples:
                segments.append((start, idx))
            start = None

    if start is not None and len(mask) - start >= min_samples:
        segments.append((start, len(mask)))

    return segments


def segment_end_points(
    x: pd.Series,
    y: pd.Series,
    segments: list[tuple[int, int]],
    decimals: int,
) -> pd.DataFrame:
    rows: list[tuple[int, float, float, float]] = []
    for segment_idx, (start, end) in enumerate(segments):
        if end <= start:
            continue
        px = float(x.iloc[end - 1])
        py = float(y.iloc[end - 1])
        rows.append((segment_idx, px, py, float(np.hypot(px, py))))

    return pd.DataFrame(rows, columns=["segment", "x", "y", "magnitude"]).round({
        "x": decimals,
        "y": decimals,
        "magnitude": decimals,
    })


def segment_peak_points(
    x: pd.Series,
    y: pd.Series,
    segments: list[tuple[int, int]],
    decimals: int,
) -> pd.DataFrame:
    rows: list[tuple[int, float, float, float]] = []
    for segment_idx, (start, end) in enumerate(segments):
        if end <= start:
            continue
        seg_x = x.iloc[start:end].to_numpy(dtype=float)
        seg_y = y.iloc[start:end].to_numpy(dtype=float)
        mag = np.hypot(seg_x, seg_y)
        if np.isfinite(mag).any() and float(np.nanmax(mag)) > 1e-12:
            peak_pos = int(np.nanargmax(mag))
        else:
            peak_pos = len(mag) - 1
        px = float(seg_x[peak_pos])
        py = float(seg_y[peak_pos])
        rows.append((segment_idx, px, py, float(np.hypot(px, py))))

    return pd.DataFrame(rows, columns=["segment", "x", "y", "magnitude"]).round({
        "x": decimals,
        "y": decimals,
        "magnitude": decimals,
    })


def read_config_value(key: str, default: str | None = None) -> str | None:
    config_path = Path("config.txt")
    if not config_path.exists():
        config_path = Path(__file__).with_name("config.txt")
    if not config_path.exists():
        return default

    for raw_line in config_path.read_text(encoding="latin1", errors="replace").splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line or "=" not in line:
            continue
        line_key, line_value = line.split("=", 1)
        if line_key.strip() == key:
            return line_value.strip()

    return default


def read_config_int(key: str, default: int) -> int:
    value = read_config_value(key)
    if value is None:
        return default
    try:
        return int(value)
    except ValueError:
        return default


def expected_pair_count() -> int:
    mode = (read_config_value("AIO_TEST_MODE", "") or "").upper()
    if mode == "TORQUE_SEQUENCE":
        return read_config_int("AIO_TORQUE_PAIR_COUNT", 9)
    if mode == "FORCE_SEQUENCE":
        return read_config_int("AIO_FORCE_PAIR_COUNT", 9)
    return 9


def plot_point_comparison(
    target_points: pd.DataFrame,
    actual_points: pd.DataFrame,
    output_dir: Path,
    figure_name: str,
    title: str,
    xlabel: str,
    ylabel: str,
    endpoint_df: pd.DataFrame,
) -> None:
    if len(target_points) == 0 and len(actual_points) == 0:
        return

    plt.figure(figsize=(7, 7))
    if len(target_points) > 0:
        plt.scatter(
            target_points["x"],
            target_points["y"],
            color="tab:orange",
            edgecolors="black",
            linewidths=0.35,
            marker="o",
            s=54,
            alpha=0.82,
            label=f"target reference points ({len(target_points)})",
        )
    if len(actual_points) > 0:
        plt.scatter(
            actual_points["x"],
            actual_points["y"],
            color="tab:blue",
            marker="o",
            s=38,
            alpha=0.78,
            label=f"measured max records ({len(actual_points)})",
        )

    plt.axhline(0.0, color="0.35", linewidth=0.8)
    plt.axvline(0.0, color="0.35", linewidth=0.8)
    plt.xlabel(xlabel)
    plt.ylabel(ylabel)
    plt.title(title)
    plt.axis("equal")
    plt.grid(True)
    add_five_bar_schematic_inset(plt.gca(), endpoint_df)
    plt.legend()
    save_current_figure(figure_name, output_dir)


def make_40_point_comparison_plots(df: pd.DataFrame, output_dir: Path) -> None:
    direction_df = df
    expected_pairs = expected_pair_count()
    all_segments = active_command_segments(df, enabled_threshold=1e-4, min_samples=3)
    if expected_pairs > 0 and len(all_segments) > expected_pairs:
        direction_end = all_segments[expected_pairs - 1][1]
        direction_df = df.iloc[:direction_end].copy()
        print(f"[40-point] Using first {expected_pairs} active segments for comparison.")

    output_dir.mkdir(parents=True, exist_ok=True)

    if "active_robot_fx" in direction_df.columns and "active_robot_fy" in direction_df.columns:
        force_pair_x = direction_df["active_robot_fx"]
        force_pair_y = direction_df["active_robot_fy"]
    elif "robot_fx_cmd" in direction_df.columns and "robot_fy_cmd" in direction_df.columns:
        force_pair_x = direction_df["robot_fx_cmd"] * direction_df["output_enabled"]
        force_pair_y = direction_df["robot_fy_cmd"] * direction_df["output_enabled"]
    else:
        force_pair_x = direction_df["target_sensor_fx"]
        force_pair_y = direction_df["target_sensor_fy"]

    segments = hold_segments(direction_df["output_enabled"], enabled_threshold=0.999, min_samples=3)
    if expected_pairs > 0 and len(segments) != expected_pairs:
        print(
            f"[40-point] WARNING: expected {expected_pairs} full hold segments "
            f"from config, but found {len(segments)} in this log."
        )

    title_prefix = (
        f"{len(segments)}/{expected_pairs}-Step"
        if expected_pairs > 0 and len(segments) != expected_pairs
        else f"{len(segments)}-Step"
    )

    force_target_points = segment_end_points(force_pair_x, force_pair_y, segments, decimals=3)
    torque_target_points = segment_end_points(
        direction_df["upper_torque"],
        direction_df["lower_torque"],
        segments,
        decimals=6,
    )

    measured_fx, measured_fy = measured_robot_force(direction_df)
    force_actual_points = segment_peak_points(measured_fx, measured_fy, segments, decimals=3)

    upper_torque_from_sensor, lower_torque_from_sensor = sensor_inferred_torque(direction_df)
    torque_actual_points = segment_peak_points(
        upper_torque_from_sensor,
        lower_torque_from_sensor,
        segments,
        decimals=6,
    )

    force_compare = force_target_points.rename(columns={
        "x": "target_fx",
        "y": "target_fy",
        "magnitude": "target_force_magnitude",
    }).merge(
        force_actual_points.rename(columns={
            "x": "actual_fx_robot",
            "y": "actual_fy_robot",
            "magnitude": "actual_force_magnitude_robot",
        }),
        on="segment",
        how="outer",
    )
    torque_compare = torque_target_points.rename(columns={
        "x": "target_upper_torque",
        "y": "target_lower_torque",
        "magnitude": "target_torque_magnitude",
    }).merge(
        torque_actual_points.rename(columns={
            "x": "actual_upper_torque_robot",
            "y": "actual_lower_torque_robot",
            "magnitude": "actual_torque_magnitude_robot",
        }),
        on="segment",
        how="outer",
    )
    force_compare.to_csv(output_dir / "force_space_target_vs_actual_max.csv", index=False)
    torque_compare.to_csv(output_dir / "torque_space_target_vs_actual_max.csv", index=False)

    plot_point_comparison(
        force_target_points,
        force_actual_points,
        output_dir,
        "force_space_target_vs_actual_max",
        f"{title_prefix} Force Space: Target Endpoint vs Actual Max Record",
        "Robot-frame target/actual Fx [N]",
        "Robot-frame target/actual Fy [N]",
        endpoint_df=direction_df,
    )
    plot_point_comparison(
        torque_target_points,
        torque_actual_points,
        output_dir,
        "torque_space_target_vs_actual_max",
        f"{title_prefix} Torque Space: Target Endpoint vs Actual Max Record",
        "Upper joint torque [N m]",
        "Lower joint torque [N m]",
        endpoint_df=direction_df,
    )

    print(f"[40-point] Saved figures to: {output_dir.resolve()}")


def main() -> None:
    log_path = sys.argv[1] if len(sys.argv) >= 2 else LOG_PATH
    base_output_dir = Path(sys.argv[2]) if len(sys.argv) >= 3 else OUTPUT_DIR

    df, ncol, format_name = read_log(log_path)
    df = prepare_dataframe(df, ncol, format_name)
    angle_label = initial_angle_label(df)
    output_dir = make_run_output_dir(base_output_dir, angle_label)
    print(f"[40-point] Initial angle folder: {output_dir.name}")
    make_40_point_comparison_plots(df, output_dir)


if __name__ == "__main__":
    main()
