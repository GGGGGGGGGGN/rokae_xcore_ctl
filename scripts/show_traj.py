import argparse
import glob
import os
import shlex
import tempfile

import numpy as np


def ensure_matplotlib_cache_dir():
    cache_dir = os.path.join(tempfile.gettempdir(), "matplotlib")
    os.makedirs(cache_dir, exist_ok=True)
    os.environ.setdefault("MPLCONFIGDIR", cache_dir)


ensure_matplotlib_cache_dir()

import matplotlib.pyplot as plt


def parse_path_input(path_text, base_dir):
    if path_text is None:
        return None

    path_text = path_text.strip()
    if not path_text:
        return None

    tokens = shlex.split(path_text)
    if len(tokens) != 1:
        raise ValueError("请一次只输入一个文件路径、目录路径或通配路径。")

    path_spec = tokens[0]
    if path_spec.startswith("file://"):
        path_spec = path_spec[7:]

    path_spec = os.path.expanduser(path_spec)
    if not os.path.isabs(path_spec):
        path_spec = os.path.join(base_dir, path_spec)

    return os.path.abspath(path_spec)


def prompt_for_path(default_path_text, base_dir):
    default_path = parse_path_input(default_path_text, base_dir)
    print("请把要分析的 CSV 文件、目录，或带 *.csv 的路径直接拖到这里后回车。")
    print(f"直接回车则使用默认路径: {default_path}")

    while True:
        raw_text = input("> ").strip()
        if not raw_text:
            return default_path

        try:
            return parse_path_input(raw_text, base_dir=os.getcwd())
        except ValueError as exc:
            print(f"路径解析失败: {exc}")


def expand_csv_paths(path_spec):
    if os.path.isfile(path_spec):
        if not path_spec.lower().endswith(".csv"):
            raise ValueError(f"指定文件不是 CSV: {path_spec}")
        return [path_spec]

    if os.path.isdir(path_spec):
        csv_paths = sorted(glob.glob(os.path.join(path_spec, "*.csv")))
    else:
        csv_paths = sorted(
            path
            for path in glob.glob(path_spec)
            if os.path.isfile(path) and path.lower().endswith(".csv")
        )

    if not csv_paths:
        raise FileNotFoundError(f"未找到任何 CSV 数据: {path_spec}")

    return [os.path.abspath(path) for path in csv_paths]


def moving_average_filter(data, fs, cutoff_hz=10.0):
    if data.ndim == 1:
        data = data[:, None]
        squeeze_back = True
    else:
        squeeze_back = False

    if len(data) < 3:
        return data[:, 0] if squeeze_back else data.copy()

    approx_window = max(5, int(round(fs / max(cutoff_hz, 1e-6))))
    window_size = min(approx_window, len(data))
    if window_size % 2 == 0:
        window_size -= 1
    if window_size < 3:
        return data[:, 0] if squeeze_back else data.copy()

    kernel = np.ones(window_size, dtype=float) / window_size
    pad = window_size // 2
    filtered = np.empty_like(data, dtype=float)

    for col_idx in range(data.shape[1]):
        padded = np.pad(data[:, col_idx], (pad, pad), mode="edge")
        filtered[:, col_idx] = np.convolve(padded, kernel, mode="valid")

    return filtered[:, 0] if squeeze_back else filtered


def load_tracking_data(csv_path):
    data = np.genfromtxt(
        csv_path,
        delimiter=",",
        names=True,
        dtype=float,
        encoding="utf-8",
    )

    required_cols = ["time"]
    required_cols += [f"q_ref{i}" for i in range(1, 8)]
    required_cols += [f"q{i}" for i in range(1, 8)]
    required_cols += [f"dq_ref{i}" for i in range(1, 8)]
    required_cols += [f"dq{i}" for i in range(1, 8)]

    missing_cols = [col for col in required_cols if col not in data.dtype.names]
    if missing_cols:
        raise ValueError(f"CSV 缺少必要列: {missing_cols}")

    def load_optional_matrix(prefix):
        cols = [f"{prefix}{i}" for i in range(1, 8)]
        if all(col in data.dtype.names for col in cols):
            return np.column_stack([data[col] for col in cols])
        return None

    time = data["time"]
    q_ref = np.column_stack([data[f"q_ref{i}"] for i in range(1, 8)])
    q = np.column_stack([data[f"q{i}"] for i in range(1, 8)])
    dq_ref = np.column_stack([data[f"dq_ref{i}"] for i in range(1, 8)])
    dq = np.column_stack([data[f"dq{i}"] for i in range(1, 8)])
    optional = {
        "tau_m": load_optional_matrix("tau_m"),
        "tau_cmd": load_optional_matrix("tau_cmd"),
        "tau_residual": load_optional_matrix("tau_residual"),
        "tau_bias": load_optional_matrix("tau_bias"),
    }
    return time, q_ref, q, dq_ref, dq, optional


def slice_by_time(time, *arrays, start_time=None, end_time=None):
    mask = np.ones_like(time, dtype=bool)
    if start_time is not None:
        mask &= time >= start_time
    if end_time is not None:
        mask &= time <= end_time
    return (time[mask],) + tuple(arr[mask] for arr in arrays)


def maybe_downsample(*arrays, max_points=None):
    if max_points is None or len(arrays[0]) <= max_points:
        return arrays

    stride = int(np.ceil(len(arrays[0]) / max_points))
    return tuple(arr[::stride] for arr in arrays)


def slice_optional_data(optional, mask):
    sliced = {}
    for key, value in optional.items():
        if value is None:
            sliced[key] = None
        else:
            sliced[key] = value[mask]
    return sliced


def compute_acceleration(time, dq):
    if len(time) < 2:
        return np.zeros_like(dq)
    return np.column_stack([np.gradient(dq[:, i], time) for i in range(dq.shape[1])])


def compute_tracking_stats(q, q_ref):
    err = q - q_ref
    rmse = np.sqrt(np.mean(err**2, axis=0))
    mae = np.mean(np.abs(err), axis=0)
    max_abs = np.max(np.abs(err), axis=0)
    return err, rmse, mae, max_abs


def print_tracking_stats(rmse, mae, max_abs):
    print("\n=== q vs q_ref Tracking Summary ===")
    print("Unit of q: rad")
    print()
    print(
        f"{'Joint':<8}{'RMSE(rad)':>14}{'RMSE(deg)':>14}"
        f"{'MAE(rad)':>14}{'MaxAbs(rad)':>16}{'MaxAbs(deg)':>16}"
    )
    for joint_idx in range(7):
        rmse_deg = np.rad2deg(rmse[joint_idx])
        max_abs_deg = np.rad2deg(max_abs[joint_idx])
        print(
            f"J{joint_idx + 1:<7}"
            f"{rmse[joint_idx]:>14.6f}"
            f"{rmse_deg:>14.4f}"
            f"{mae[joint_idx]:>14.6f}"
            f"{max_abs[joint_idx]:>16.6f}"
            f"{max_abs_deg:>16.4f}"
        )


def print_optional_torque_stats(optional):
    tau_residual = optional.get("tau_residual")
    if tau_residual is None:
        tau_m = optional.get("tau_m")
        tau_cmd = optional.get("tau_cmd")
        if tau_m is not None and tau_cmd is not None:
            tau_residual = tau_m - tau_cmd
        else:
            return

    mean_abs = np.mean(np.abs(tau_residual), axis=0)
    max_abs = np.max(np.abs(tau_residual), axis=0)

    print("\n=== Torque Residual Summary ===")
    print("Residual definition: tau_residual if present, otherwise tau_m - tau_cmd")
    print(f"{'Joint':<8}{'MeanAbs(Nm)':>16}{'MaxAbs(Nm)':>16}")
    for joint_idx in range(7):
        print(
            f"J{joint_idx + 1:<7}"
            f"{mean_abs[joint_idx]:>16.4f}"
            f"{max_abs[joint_idx]:>16.4f}"
        )

    tau_bias = optional.get("tau_bias")
    if tau_bias is not None:
        mean_abs_bias = np.mean(np.abs(tau_bias), axis=0)
        print("\n=== Switch Bias Summary ===")
        print("This is the decaying handover bias added only during torque-mode transition.")
        print(f"{'Joint':<8}{'MeanAbs(Nm)':>16}")
        for joint_idx in range(7):
            print(f"J{joint_idx + 1:<7}{mean_abs_bias[joint_idx]:>16.4f}")


def plot_tracking_figure(
    time,
    q_ref,
    q,
    err,
    dq_ref,
    dq,
    dq_filtered,
    ddq,
    ddq_filtered,
    output_path,
    title_suffix="",
):
    num_joints = q.shape[1]
    fig, axes = plt.subplots(
        num_joints, 4, figsize=(28, 2.8 * num_joints), sharex="col"
    )

    if num_joints == 1:
        axes = np.array([axes])

    for joint_idx in range(num_joints):
        ax_track = axes[joint_idx, 0]
        ax_err = axes[joint_idx, 1]
        ax_vel = axes[joint_idx, 2]
        ax_acc = axes[joint_idx, 3]

        ax_track.plot(time, q_ref[:, joint_idx], label="q_ref", color="tab:blue", linewidth=1.5)
        ax_track.plot(time, q[:, joint_idx], label="q", color="tab:orange", linewidth=1.1, alpha=0.9)
        ax_track.set_ylabel(f"J{joint_idx + 1} (rad)")
        ax_track.grid(True, alpha=0.3)

        ax_err.plot(time, err[:, joint_idx], color="tab:red", linewidth=1.0)
        ax_err.axhline(0.0, color="black", linewidth=0.8, linestyle="--", alpha=0.7)
        ax_err.set_ylabel(f"J{joint_idx + 1} err")
        ax_err.grid(True, alpha=0.3)

        ax_vel.plot(time, dq_ref[:, joint_idx], label="dq_ref", color="tab:green", linewidth=1.5)
        ax_vel.plot(time, dq[:, joint_idx], label="dq raw", color="tab:purple", linewidth=1.0, alpha=0.35)
        ax_vel.plot(
            time,
            dq_filtered[:, joint_idx],
            label="dq filtered",
            color="tab:orange",
            linewidth=1.5,
            alpha=0.95,
        )
        ax_vel.set_ylabel(f"J{joint_idx + 1} (rad/s)")
        ax_vel.grid(True, alpha=0.3)

        ax_acc.plot(
            time,
            ddq[:, joint_idx],
            label="ddq raw",
            color="tab:brown",
            linewidth=1.0,
            alpha=0.35,
        )
        ax_acc.plot(
            time,
            ddq_filtered[:, joint_idx],
            label="ddq filtered",
            color="tab:red",
            linewidth=1.5,
            alpha=0.95,
        )
        ax_acc.axhline(0.0, color="black", linewidth=0.8, linestyle="--", alpha=0.7)
        ax_acc.set_ylabel(f"J{joint_idx + 1} ddq")
        ax_acc.grid(True, alpha=0.3)

        if joint_idx == 0:
            ax_track.legend(loc="upper right")
            ax_vel.legend(loc="upper right")
            ax_acc.legend(loc="upper right")

    axes[-1, 0].set_xlabel("Time (s)")
    axes[-1, 1].set_xlabel("Time (s)")
    axes[-1, 2].set_xlabel("Time (s)")
    axes[-1, 3].set_xlabel("Time (s)")
    axes[0, 0].set_title("q_ref vs q")
    axes[0, 1].set_title("Tracking Error (q - q_ref)")
    axes[0, 2].set_title("dq_ref vs dq (raw + filtered)")
    axes[0, 3].set_title("Computed ddq (raw + filtered)")

    fig.suptitle(f"Rokae Joint Tracking{title_suffix}", fontsize=16)
    fig.tight_layout(rect=[0, 0, 1, 0.985])

    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    fig.savefig(output_path, dpi=180)
    print(f"\n图已保存到: {output_path}")
    return fig


def main():
    parser = argparse.ArgumentParser(
        description="查看 CSV 中各关节 q 与 q_ref 的跟踪效果。",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    default_csv = "id_data/data1/recorded_excitation_trajectories_traj_1_spd1.0.csv"
    parser.add_argument(
        "--csv",
        "--data_path",
        dest="csv",
        type=str,
        default=None,
        help="待分析的 CSV 文件、目录，或带 *.csv 的路径。不传时会等待你拖拽输入。",
    )
    parser.add_argument(
        "--start_time",
        type=float,
        default=None,
        help="仅绘制起始时间之后的数据",
    )
    parser.add_argument(
        "--end_time",
        type=float,
        default=None,
        help="仅绘制结束时间之前的数据",
    )
    parser.add_argument(
        "--max_points",
        type=int,
        default=None,
        help="绘图最多保留的点数，过大文件时可用于降采样显示",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="保存图片后同时弹出窗口显示",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=None,
        help="输出图片路径，不传则自动保存到 results/rokae/q_tracking/",
    )
    parser.add_argument(
        "--cutoff_hz",
        type=float,
        default=10.0,
        help="速度/加速度曲线的移动平均滤波截止频率近似值（Hz）",
    )
    args = parser.parse_args()

    if args.csv is None:
        path_spec = prompt_for_path(default_csv, base_dir=os.getcwd())
    else:
        path_spec = parse_path_input(args.csv, base_dir=os.getcwd())

    csv_paths = expand_csv_paths(path_spec)
    if len(csv_paths) > 1:
        print(f"检测到 {len(csv_paths)} 个 CSV，默认分析第一个文件。")
    csv_path = csv_paths[0]
    print(f"正在分析跟踪数据: {csv_path}")

    time, q_ref, q, dq_ref, dq, optional = load_tracking_data(csv_path)
    mask = np.ones_like(time, dtype=bool)
    if args.start_time is not None:
        mask &= time >= args.start_time
    if args.end_time is not None:
        mask &= time <= args.end_time

    time, q_ref, q, dq_ref, dq = slice_by_time(
        time,
        q_ref,
        q,
        dq_ref,
        dq,
        start_time=args.start_time,
        end_time=args.end_time,
    )
    optional = slice_optional_data(optional, mask)

    if len(time) == 0:
        raise ValueError("按当前时间范围筛选后没有数据，请检查 --start_time / --end_time。")

    err, rmse, mae, max_abs = compute_tracking_stats(q, q_ref)
    dt = np.mean(np.diff(time)) if len(time) > 1 else 0.001
    fs = 1.0 / dt if dt > 0 else 1000.0
    dq_filtered = moving_average_filter(dq, fs, cutoff_hz=args.cutoff_hz)
    ddq = compute_acceleration(time, dq)
    ddq_filtered = compute_acceleration(time, dq_filtered)
    ddq_filtered = moving_average_filter(ddq_filtered, fs, cutoff_hz=args.cutoff_hz)
    print_tracking_stats(rmse, mae, max_abs)
    print_optional_torque_stats(optional)

    (
        plot_time,
        plot_q_ref,
        plot_q,
        plot_err,
        plot_dq_ref,
        plot_dq,
        plot_dq_filtered,
        plot_ddq,
        plot_ddq_filtered,
    ) = maybe_downsample(
        time,
        q_ref,
        q,
        err,
        dq_ref,
        dq,
        dq_filtered,
        ddq,
        ddq_filtered,
        max_points=args.max_points,
    )

    if args.output is None:
        stem = os.path.splitext(os.path.basename(csv_path))[0]
        output_path = os.path.abspath(
            os.path.join("results", "rokae", "q_tracking", f"{stem}_q_tracking.png")
        )
    else:
        output_path = os.path.abspath(args.output)

    title_suffix = ""
    if args.start_time is not None or args.end_time is not None:
        title_suffix = f" [{plot_time[0]:.3f}s, {plot_time[-1]:.3f}s]"

    fig = plot_tracking_figure(
        plot_time,
        plot_q_ref,
        plot_q,
        plot_err,
        plot_dq_ref,
        plot_dq,
        plot_dq_filtered,
        plot_ddq,
        plot_ddq_filtered,
        output_path=output_path,
        title_suffix=title_suffix,
    )

    if args.show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    main()
