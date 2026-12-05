import csv
import sys
import warnings
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent / "PlayerStagePythonCode"))
from ExtractPathScans import extract_path_scans

RUNS_PER_ALGORITHM = 5           # número de ejecuciones (logs) por algoritmo
TIME_STEP_SECS = 0.1             # paso de la malla temporal común [s]
LINEAR_SPEED_MOVING = 0.02       # velocidad lineal a partir de la cual el robot "se mueve" [m/s]
ANGULAR_SPEED_MOVING = 0.02      # velocidad angular a partir de la cual el robot "se mueve" [rad/s]
SAFETY_DISTANCE_METERS = 0.5     # distancia de seguridad para la métrica de riesgo [m]
SMOOTHING_WINDOW_SECS = 0.5      # ventana de suavizado antes de derivar [s]

# Señales que se promedian entre ejecuciones y cómo se completa una ejecución corta
SIGNALS_HELD_AT_FINAL_VALUE = ("x", "y", "min_obstacle_distance")   # robot parado: valor congelado
SIGNALS_SET_TO_ZERO = ("linear_velocity", "angular_velocity", "linear_acceleration", "angular_acceleration")  # robot parado: 0
AVERAGED_SIGNALS = SIGNALS_HELD_AT_FINAL_VALUE + SIGNALS_SET_TO_ZERO


def moving_average(signal, window_samples):
    """Media móvil de `window_samples` muestras manteniendo la longitud de la señal"""
    if window_samples <= 1:
        return signal
    padding_before = window_samples // 2
    padding_after = window_samples - 1 - padding_before
    padded_signal = np.pad(signal, (padding_before, padding_after), mode="edge")
    return np.convolve(padded_signal, np.ones(window_samples) / window_samples, mode="valid")


def interpolate_ignoring_nan(new_times, original_times, original_values):
    """np.interp ignorando NaN (NaN = ningún obstáculo dentro del alcance del láser)"""
    is_valid_sample = np.isfinite(original_values)
    if is_valid_sample.sum() < 2:
        return np.full(new_times.shape, np.nan)
    return np.interp(new_times, original_times[is_valid_sample], original_values[is_valid_sample])


def mean_across_runs(stacked_signals):
    """Media por columnas (instante a instante) ignorando NaN. Entrada: (n_runs, n_samples)"""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # columnas enteras de NaN -> NaN
        return np.nanmean(stacked_signals, axis=0)


def std_across_runs(stacked_signals):
    """Desviación típica muestral (ddof=1) por columnas ignorando NaN"""
    if stacked_signals.shape[0] < 2:
        return np.zeros(stacked_signals.shape[1])
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        return np.nanstd(stacked_signals, axis=0, ddof=1)


def mean_and_std(values):
    """Media y desviación típica muestral (ddof=1) de una lista de valores, ignorando NaN"""
    values = np.asarray(values, dtype=float)
    valid_values = values[np.isfinite(values)]
    if len(valid_values) == 0:
        return np.nan, np.nan
    std = float(np.std(valid_values, ddof=1)) if len(valid_values) > 1 else 0.0
    return float(np.mean(valid_values)), std


def load_run(log_filename, initial_robot_angle_rad, label):
    """Lee un log y devuelve las señales crudas (sin normalizar)"""
    odometry, laser_scans = extract_path_scans(str(log_filename), initial_robot_angle_rad)
    if odometry is None:
        raise FileNotFoundError(log_filename)

    num_samples = min(len(odometry.time), len(laser_scans.x))
    timestamps = np.asarray(odometry.time[:num_samples], dtype=float)
    robot_x = odometry.x[:num_samples]
    robot_y = odometry.y[:num_samples]
    linear_velocity = odometry.vx[:num_samples]
    angular_velocity = odometry.vth[:num_samples]

    # distancia al obstáculo más cercano en cada scan (robot y scan ya en el mismo sistema)
    min_obstacle_distance = np.full(num_samples, np.nan)
    for scan_index in range(num_samples):
        distances_to_obstacles = np.hypot(
            laser_scans.x[scan_index] - robot_x[scan_index],
            laser_scans.y[scan_index] - robot_y[scan_index],
        )
        if np.any(np.isfinite(distances_to_obstacles)):
            min_obstacle_distance[scan_index] = np.nanmin(distances_to_obstacles)

    # tiempo estrictamente creciente
    timestamps, unique_indices = np.unique(timestamps, return_index=True)
    return dict(
        label=label,
        time=timestamps,
        x=robot_x[unique_indices],
        y=robot_y[unique_indices],
        linear_velocity=linear_velocity[unique_indices],
        angular_velocity=angular_velocity[unique_indices],
        min_obstacle_distance=min_obstacle_distance[unique_indices],
    )


def normalize_run(raw_run, time_step=TIME_STEP_SECS):
    """
    Recorta al tramo de movimiento, pone t=0 al arrancar y remuestrea a malla común
    Si el robot no se mueve en el log, se conserva el log completo
    """
    raw_time = raw_run["time"]
    moving_indices = np.where(
        (np.abs(raw_run["linear_velocity"]) > LINEAR_SPEED_MOVING)
        | (np.abs(raw_run["angular_velocity"]) > ANGULAR_SPEED_MOVING)
    )[0]
    robot_moved = len(moving_indices) >= 2
    if robot_moved:
        movement_start_time = raw_time[moving_indices[0]]
        movement_end_time = raw_time[moving_indices[-1]]
    else:
        # Si el robot no se mueve se continua para que la ejecución cuente igualmente en las medias.
        movement_start_time = raw_time[0]
        movement_end_time = raw_time[-1]
    relative_time = np.arange(0.0, movement_end_time - movement_start_time, time_step)
    absolute_time = movement_start_time + relative_time

    normalized_run = dict(label=raw_run["label"], time=relative_time, robot_moved=robot_moved)
    for signal_name in ("x", "y", "linear_velocity", "angular_velocity", "min_obstacle_distance"):
        normalized_run[signal_name] = interpolate_ignoring_nan(
            absolute_time, raw_time, raw_run[signal_name]
        )

    smoothing_window_samples = max(1, int(round(SMOOTHING_WINDOW_SECS / time_step)))
    smoothed_linear_velocity = moving_average(normalized_run["linear_velocity"], smoothing_window_samples)
    smoothed_angular_velocity = moving_average(normalized_run["angular_velocity"], smoothing_window_samples)
    normalized_run["linear_acceleration"] = np.gradient(smoothed_linear_velocity, relative_time)    # [m/s²]
    normalized_run["angular_acceleration"] = np.gradient(smoothed_angular_velocity, relative_time)  # [rad/s²]
    return normalized_run


def compute_metrics(run):
    """Métricas de UNA ejecución normalizada"""
    step_lengths = np.hypot(np.diff(run["x"]), np.diff(run["y"]))
    path_length = step_lengths.sum()
    straight_line_distance = np.hypot(run["x"][-1] - run["x"][0], run["y"][-1] - run["y"][0])

    active_angular_velocity = run["angular_velocity"][
        np.abs(run["angular_velocity"]) > ANGULAR_SPEED_MOVING
    ]
    if len(active_angular_velocity) > 1:
        turn_direction_changes = int(
            np.sum(np.sign(active_angular_velocity[1:]) != np.sign(active_angular_velocity[:-1]))
        )
    else:
        turn_direction_changes = 0

    obstacle_distance = run["min_obstacle_distance"]
    has_valid_distance = np.isfinite(obstacle_distance)
    any_valid_distance = has_valid_distance.any()
    return {
        "Duración [s]": run["time"][-1],
        "Longitud trayectoria [m]": path_length,
        "Eficiencia (recta/trayectoria)": straight_line_distance / path_length if path_length > 0 else np.nan,
        "Velocidad lineal media [m/s]": np.mean(run["linear_velocity"]),
        "Velocidad lineal máx [m/s]": np.max(run["linear_velocity"]),
        "|w| medio [rad/s]": np.mean(np.abs(run["angular_velocity"])),
        "Cambios de signo de w": turn_direction_changes,
        "RMS aceleración lineal [m/s²]": np.sqrt(np.mean(run["linear_acceleration"] ** 2)),
        "RMS aceleración angular [rad/s²]": np.sqrt(np.mean(run["angular_acceleration"] ** 2)),
        "Distancia mínima a obstáculo [m]": np.nanmin(obstacle_distance) if any_valid_distance else np.nan,
        "Distancia media a obstáculo [m]": np.nanmean(obstacle_distance) if any_valid_distance else np.nan,
        f"% tiempo con d < {SAFETY_DISTANCE_METERS} m": (
            100 * np.mean(obstacle_distance[has_valid_distance] < SAFETY_DISTANCE_METERS)
            if any_valid_distance else np.nan
        ),
    }


def pad_run_to_length(run, target_num_samples):
    """Completa una ejecución corta con el robot parado hasta `target_num_samples` muestras"""
    padding_samples = target_num_samples - len(run["time"])
    padded_run = dict(label=run["label"])
    for signal_name in SIGNALS_HELD_AT_FINAL_VALUE:
        padded_run[signal_name] = np.pad(run[signal_name], (0, padding_samples), mode="edge")
    for signal_name in SIGNALS_SET_TO_ZERO:
        padded_run[signal_name] = np.pad(run[signal_name], (0, padding_samples), constant_values=0.0)
    return padded_run


def summarize_algorithm(label, normalized_runs):
    """Agrega las ejecuciones de un algoritmo: series (media, desv.) y métricas (media, desv.)"""
    num_samples = max(len(run["time"]) for run in normalized_runs)
    padded_runs = [pad_run_to_length(run, num_samples) for run in normalized_runs]

    mean_signals, std_signals = {}, {}
    for signal_name in AVERAGED_SIGNALS:
        stacked_signals = np.vstack([padded_run[signal_name] for padded_run in padded_runs])
        mean_signals[signal_name] = mean_across_runs(stacked_signals)
        std_signals[signal_name] = std_across_runs(stacked_signals)

    metrics_per_run = [compute_metrics(run) for run in normalized_runs]
    metric_names = list(metrics_per_run[0].keys())
    metrics_mean, metrics_std = {}, {}
    for metric_name in metric_names:
        metrics_mean[metric_name], metrics_std[metric_name] = mean_and_std(
            [metrics[metric_name] for metrics in metrics_per_run]
        )

    return dict(
        label=label,
        runs=normalized_runs,
        time=np.arange(num_samples) * TIME_STEP_SECS,
        mean_signals=mean_signals,
        std_signals=std_signals,
        metric_names=metric_names,
        metrics_per_run=metrics_per_run,
        metrics_mean=metrics_mean,
        metrics_std=metrics_std,
    )


def load_algorithm_runs(label, log_paths, initial_robot_angle_rad):
    """Carga y normaliza todas las ejecuciones (logs) de un algoritmo"""
    if len(log_paths) != RUNS_PER_ALGORITHM:
        raise ValueError(
            f"{label}: se esperaban {RUNS_PER_ALGORITHM} logs y hay {len(log_paths)}"
        )
    normalized_runs = []
    for run_number, log_path in enumerate(log_paths, start=1):
        try:
            raw_run = load_run(log_path, initial_robot_angle_rad, f"{label} #{run_number}")
            normalized_run = normalize_run(raw_run)
            if not normalized_run["robot_moved"]:
                print(f"AVISO: {Path(log_path).name} ({label} #{run_number}): el robot no se mueve; "
                      f"se usa el log completo ({normalized_run['time'][-1]:.1f} s) y cuenta en la media")
            normalized_runs.append(normalized_run)
        except (ValueError, IndexError) as error:
            raise ValueError(f"{Path(log_path).name}: {error}") from error
    return normalized_runs


def print_metrics_table(algorithm_summaries):
    """Tabla en terminal: media ± desviación típica de las ejecuciones de cada algoritmo"""
    metric_names = algorithm_summaries[0]["metric_names"]
    name_column_width = max(len(name) for name in metric_names) + 2
    value_column_width = 22
    print(" " * name_column_width
          + "".join(f"{summary['label']:>{value_column_width}}" for summary in algorithm_summaries))
    print(" " * name_column_width
          + "".join(f"{'(media ± desv.)':>{value_column_width}}" for _ in algorithm_summaries))
    for metric_name in metric_names:
        row = "".join(
            f"{summary['metrics_mean'][metric_name]:>{value_column_width - 9}.3f} ± "
            f"{summary['metrics_std'][metric_name]:<6.3f}"
            for summary in algorithm_summaries
        )
        print(f"{metric_name:<{name_column_width}}" + row)


def save_metrics_csv(algorithm_summaries, csv_path):
    """CSV resumen: una fila por métrica, y por algoritmo una columna de media y otra de desviación"""
    metric_names = algorithm_summaries[0]["metric_names"]
    header = ["Métrica"]
    for summary in algorithm_summaries:
        header += [f"{summary['label']} (media)", f"{summary['label']} (desv. típica)"]

    csv_path.parent.mkdir(parents=True, exist_ok=True)
    # utf-8-sig para que Excel/LibreOffice reconozcan bien tildes y símbolos (², ³)
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(header)
        for metric_name in metric_names:
            row = [metric_name]
            for summary in algorithm_summaries:
                row += [round(summary["metrics_mean"][metric_name], 4),
                        round(summary["metrics_std"][metric_name], 4)]
            writer.writerow(row)


def save_per_run_metrics_csv(algorithm_summaries, csv_path):
    """CSV de detalle: una fila por ejecución, con todas las métricas"""
    metric_names = algorithm_summaries[0]["metric_names"]
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["Algoritmo", "Ejecución", "Robot en movimiento (1=sí, 0=no)"] + metric_names)
        for summary in algorithm_summaries:
            for run_number, (run, metrics) in enumerate(
                    zip(summary["runs"], summary["metrics_per_run"]), start=1):
                writer.writerow(
                    [summary["label"], run_number, int(run["robot_moved"])]
                    + [round(float(metrics[metric_name]), 4) for metric_name in metric_names]
                )


def plot_results(algorithm_summaries, output_dir=None):
    algorithm_colors = ["tab:blue", "tab:red", "tab:green", "tab:orange"]

    # Trayectorias: ejecuciones individuales (finas) y trayectoria media (gruesa)
    trajectory_figure, trajectory_axes = plt.subplots(figsize=(7, 6))
    for summary, color in zip(algorithm_summaries, algorithm_colors):
        for run_index, run in enumerate(summary["runs"]):
            trajectory_axes.plot(run["x"], run["y"], color=color, alpha=0.3, linewidth=1, label="Ejecuciones individuales" if run_index == 0 and color == algorithm_colors[0] else None)
        mean_x = summary["mean_signals"]["x"]
        mean_y = summary["mean_signals"]["y"]
        trajectory_axes.plot(mean_x, mean_y, color=color, linewidth=2.5, label=f"{summary['label']} (media)")
        trajectory_axes.plot(mean_x[0], mean_y[0], "o", color=color)
        trajectory_axes.plot(mean_x[-1], mean_y[-1], "s", color=color)
    trajectory_axes.set_aspect("equal", adjustable="datalim")
    trajectory_axes.grid(True)
    trajectory_axes.set_xlabel("x (m)")
    trajectory_axes.set_ylabel("y (m)")
    trajectory_axes.set_title("Trayectorias (o = inicio, □ = fin)")
    trajectory_axes.legend()

    # Señales en el tiempo: media ± 1 desviación típica
    time_series_figure, time_series_axes = plt.subplots(5, 1, figsize=(10, 11), sharex=True)
    signals_to_plot = [
        ("linear_velocity", "Velocidad lineal [m/s]"),
        ("angular_velocity", "Velocidad angular [rad/s]"),
        ("linear_acceleration", "Aceleración lineal [m/s²]"),
        ("angular_acceleration", "Aceleración angular [rad/s²]"),
        ("min_obstacle_distance", "Distancia al obstáculo más cercano [m]"),
    ]
    for axes, (signal_name, y_label) in zip(time_series_axes, signals_to_plot):
        for summary, color in zip(algorithm_summaries, algorithm_colors):
            mean_signal = summary["mean_signals"][signal_name]
            std_signal = summary["std_signals"][signal_name]
            axes.plot(summary["time"], mean_signal, color=color,
                      label=f"{summary['label']} (media de {len(summary['runs'])} ejecuciones)")
            axes.fill_between(summary["time"], mean_signal - std_signal, mean_signal + std_signal,
                              color=color, alpha=0.2)
        axes.set_ylabel(y_label)
        axes.grid(True)
    time_series_axes[-1].axhline(
        SAFETY_DISTANCE_METERS, color="k", linestyle="--", linewidth=0.8,
        label=f"d seguridad = {SAFETY_DISTANCE_METERS} m",
    )
    time_series_axes[-1].set_xlabel("Tiempo desde el inicio del movimiento (s)")
    time_series_axes[0].legend()
    time_series_axes[-1].legend()
    time_series_axes[0].set_title("Media ± 1 desviación típica entre ejecuciones")
    time_series_figure.tight_layout()

    if output_dir is not None:
        output_dir.mkdir(parents=True, exist_ok=True)
        trajectory_figure.savefig(output_dir / "trayectorias.png", dpi=150)
        time_series_figure.savefig(output_dir / "series_temporales.png", dpi=150)

    plt.show()


def find_algorithm_logs(comparative_dir):
    """
    Devuelve {etiqueta: [logs]} para una carpeta de comparativa.
    Cada subcarpeta (Algoritmo_A, Algoritmo_B, ...) es un algoritmo; sus logs se
    buscan recursivamente y se ordenan por nombre (= por fecha de grabación)
    """
    algorithm_dirs = sorted(path for path in comparative_dir.iterdir() if path.is_dir())
    return {
        algorithm_dir.name.replace("_", " "): sorted(algorithm_dir.rglob("*.log"))
        for algorithm_dir in algorithm_dirs
    }


def run_comparative(comparative_dir, results_dir, initial_robot_angle_rad):
    """Procesa una comparativa completa: tabla, CSVs y gráficas"""
    algorithm_logs = find_algorithm_logs(comparative_dir)
    if len(algorithm_logs) < 2:
        raise ValueError("se necesitan al menos dos carpetas de algoritmo")

    algorithm_summaries = [
        summarize_algorithm(
            label, load_algorithm_runs(label, log_paths, initial_robot_angle_rad)
        )
        for label, log_paths in algorithm_logs.items()
    ]

    print_metrics_table(algorithm_summaries)
    save_metrics_csv(algorithm_summaries, results_dir / "metricas_comparativa.csv")
    save_per_run_metrics_csv(algorithm_summaries, results_dir / "metricas_por_ejecucion.csv")
    plot_results(algorithm_summaries, output_dir=results_dir)
    plt.close("all")


# ---------------------------------------------------------------------------------------------- main
if __name__ == "__main__":
    project_dir = Path(__file__).resolve().parent
    logs_root_dir = project_dir / "Logs"
    results_root_dir = project_dir / "Resultados" / "Comparativa_1" # Modificar por la comparativa deseada

    # Ángulo inicial: debe ser EL MISMO en todos los logs
    initial_robot_angle_rad = np.radians(45)

    # Comparativas a procesar: las indicadas por línea de comandos o, si no hay, todas
    requested_names = sys.argv[1:]
    if requested_names:
        comparative_dirs = [logs_root_dir / name for name in requested_names]
    else:
        comparative_dirs = sorted(path for path in logs_root_dir.iterdir() if path.is_dir())

    if not comparative_dirs:
        print(f"No se ha encontrado ninguna comparativa en {logs_root_dir}")

    for comparative_dir in comparative_dirs:
        print(f"\n--- {comparative_dir.name} ---")
        try:
            run_comparative(comparative_dir, results_root_dir / comparative_dir.name, initial_robot_angle_rad)
        except (ValueError, FileNotFoundError, NotADirectoryError) as error:
            print(f"ERROR en {comparative_dir.name}: {error}")
