# -*- coding: utf-8 -*-
"""
Generate per-segment AIO force/torque plots directly from the TXT log.

This script does not require data_collection_zhuang_AIO_mouse_task_targets.csv.
It reads the main AIO TXT log, splits it into active output segments using
output_enabled, and saves one force-space plot plus one torque-space plot for
each segment.
"""

from __future__ import annotations

from pathlib import Path
import sys

import pandas as pd

import analyze_AIO_force_torque_core_v3_robust_reader as core


LOG_PATH = core.LOG_PATH
OUTPUT_DIR = Path(core.OUTPUT_DIR) / "txt_segment_each"


def segment_target_point(x: pd.Series, y: pd.Series) -> pd.DataFrame:
    return core.peak_or_final_point(x, y)


def make_txt_segment_plots(
    df: pd.DataFrame,
    output_dir: Path,
    pad_sec: float = 0.10,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    segments = core.active_command_segments(df, enabled_threshold=1e-4, min_samples=3)
    if not segments:
        print("[txt-segment] No active output segments found in TXT log.")
        return

    for segment_idx, (start, end) in enumerate(segments):
        active_df = df.iloc[start:end].copy()
        if len(active_df) == 0:
            continue

        t0 = float(active_df["time"].iloc[0])
        t1 = float(active_df["time"].iloc[-1])
        segment_df = df[
            (df["time"] >= t0 - pad_sec)
            & (df["time"] <= t1 + pad_sec)
        ].copy()
        if len(segment_df) == 0:
            segment_df = active_df

        force_traj = pd.DataFrame({
            "x": segment_df["active_robot_fx"],
            "y": segment_df["active_robot_fy"],
        })
        force_point = segment_target_point(
            active_df["active_robot_fx"],
            active_df["active_robot_fy"],
        )

        torque_traj = pd.DataFrame({
            "x": segment_df["upper_torque"],
            "y": segment_df["lower_torque"],
        })
        torque_point = segment_target_point(
            active_df["upper_torque"],
            active_df["lower_torque"],
        )

        if len(force_point) > 0:
            fx = float(force_point["x"].iloc[0])
            fy = float(force_point["y"].iloc[0])
        else:
            fx = fy = 0.0
        if len(torque_point) > 0:
            tu = float(torque_point["x"].iloc[0])
            tl = float(torque_point["y"].iloc[0])
        else:
            tu = tl = 0.0

        segment_slug = f"segment_{segment_idx:02d}"
        title_suffix = (
            f"{segment_slug}: target F=({fx:.3f}, {fy:.3f}) N, "
            f"tau=({tu:.6f}, {tl:.6f}) N m"
        )

        core.plot_force_space_response(
            segment_df,
            output_dir,
            f"{segment_slug}_force_space",
            f"TXT Segment Force Space {title_suffix}",
            target_points=force_point,
            target_traj=force_traj,
            target_label="logged target force",
        )
        core.plot_torque_space_response(
            segment_df,
            output_dir,
            f"{segment_slug}_torque_space",
            f"TXT Segment Torque Space {title_suffix}",
            target_points=torque_point,
            target_traj=torque_traj,
            target_label="logged target torque",
        )

    print(f"[txt-segment] Found {len(segments)} active segments.")
    print(f"[txt-segment] Saved figures to: {output_dir.resolve()}")


def main() -> None:
    log_path = sys.argv[1] if len(sys.argv) >= 2 else LOG_PATH
    output_dir = Path(sys.argv[2]) if len(sys.argv) >= 3 else OUTPUT_DIR

    df, ncol, format_name = core.read_log(log_path)
    df = core.prepare_dataframe(df, ncol, format_name)
    make_txt_segment_plots(df, output_dir)


if __name__ == "__main__":
    main()
