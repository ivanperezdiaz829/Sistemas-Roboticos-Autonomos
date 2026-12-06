import csv
import os
import sys
import warnings
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib import cm
from matplotlib.colors import Normalize
from mpl_toolkits.mplot3d.art3d import Line3DCollection

sys.path.insert(0, str(Path(__file__).resolve().parent / "PlayerStagePythonCode"))
from ExtractPathScans import extract_path_scans

RUNS_PER_ALGORITHM = 5           # número de ejecuciones (logs) por algoritmo
TIME_STEP_SECS = 0.1             # paso de la malla temporal común [s]
LINEAR_SPEED_MOVING = 0.02       # velocidad lineal a partir de la cual el robot "se mueve" [m/s]
ANGULAR_SPEED_MOVING = 0.02      # velocidad angular a partir de la cual el robot "se mueve" [rad/s]
SAFETY_DISTANCE_METERS = 0.5     # distancia de seguridad para la métrica de riesgo [m]
SMOOTHING_WINDOW_SECS = 0.5      # ventana de suavizado antes de derivar [s]

GENERAL_RESULTS_DIR_NAME = "Representación_3D"   # carpeta de Resultados/ con las figuras 3D generales
SHOW_3D_FIGURES = True                           # abrir las figuras 3D en ventanas interactivas (se pueden girar)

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


# Zona de representación 3D realizada con la ayuda de la IA Generativa (Claude.ai) de Anthropic. Se ha adaptado a la estructura de datos y estilo del código original.
@dataclass
class Odometria:
    t: np.ndarray    # tiempo [s]
    x: np.ndarray    # posición [m]
    y: np.ndarray
    yaw: np.ndarray  # orientación [rad]
    v: np.ndarray    # velocidad lineal [m/s]
    w: np.ndarray    # velocidad angular [rad/s]


@dataclass
class Laser:
    t: np.ndarray            # tiempo de cada barrido [s]
    angulos: np.ndarray      # ángulos del haz [rad] (comunes a todos los barridos)
    rangos: np.ndarray       # matriz (n_barridos, n_haces) [m]
    rango_max: float


@dataclass
class Ejecucion:
    nombre: str
    algoritmo: str
    odo: Odometria
    laser: Laser
    extra: dict = field(default_factory=dict)


def _decodificar_laser(datos):
    """Devuelve (min_angle, resolution, max_range, ranges) o None."""
    vals = [float(d) for d in datos]
    # cabecera SCAN: id, min, max, res, max_range, count  (6 valores)
    # cabecera SCANPOSE: id, px, py, pa, min, max, res, max_range, count (9)
    for n_cab in (6, 9, 5):
        if len(vals) <= n_cab:
            continue
        count = int(round(vals[n_cab - 1]))
        resto = vals[n_cab:]
        if count <= 0:
            continue
        if len(resto) == 2 * count:          # rango + intensidad
            rangos = np.array(resto[0::2])
        elif len(resto) == count:            # solo rangos
            rangos = np.array(resto)
        else:
            continue
        cab = vals[:n_cab]
        if n_cab == 5:        # sin id: min, max, res, max_range, count
            min_a, res, rmax = cab[0], cab[2], cab[3]
        else:
            min_a, res, rmax = cab[-5], cab[-3], cab[-2]
        return min_a, res, rmax, rangos
    return None


def leer_log(ruta, algoritmo=None, interfaz_pos=0, interfaz_laser=0):
    """Lee un log de writelog y devuelve una Ejecucion."""
    t_pos, pos = [], []
    t_las, scans = [], []
    min_a = res = rmax = None

    with open(ruta, "r", errors="replace") as f:
        for linea in f:
            if not linea.strip() or linea.lstrip().startswith("#"):
                continue
            tok = linea.split()
            if len(tok) < 8:
                continue
            try:
                t = float(tok[0])
            except ValueError:
                continue
            interfaz, indice = tok[3], int(tok[4])
            tipo, subtipo = int(tok[5]), int(tok[6])
            datos = tok[7:]
            if tipo != 1:                      # solo mensajes de datos
                continue

            if interfaz == "position2d" and indice == interfaz_pos and subtipo == 1:
                if len(datos) >= 6:
                    pos.append([float(d) for d in datos[:6]])
                    t_pos.append(t)

            elif interfaz == "laser" and indice == interfaz_laser:
                dec = _decodificar_laser(datos)
                if dec is None:
                    continue
                a0, r, rm, rangos = dec
                if scans and len(rangos) != len(scans[0]):
                    continue                    # barrido incompleto
                min_a, res, rmax = a0, r, rm
                scans.append(rangos)
                t_las.append(t)

    if not pos:
        raise ValueError(f"{ruta}: no hay datos de position2d:{interfaz_pos}")
    if not scans:
        raise ValueError(f"{ruta}: no hay datos de laser:{interfaz_laser}")

    pos = np.array(pos)
    t_pos = np.array(t_pos)
    x, y, yaw, vx, vy, va = pos.T

    # Stage publica la velocidad comandada en vx/va. Si el log no la trae
    # (todo ceros), se estima derivando la pose.
    if np.allclose(vx, 0) and np.allclose(va, 0) and len(t_pos) > 2:
        dt = np.gradient(t_pos)
        dt[dt == 0] = np.nan
        vx = np.hypot(np.gradient(x), np.gradient(y)) / dt
        va = np.gradient(np.unwrap(yaw)) / dt
        vx, va = np.nan_to_num(vx), np.nan_to_num(va)

    rangos = np.vstack(scans)
    angulos = min_a + res * np.arange(rangos.shape[1])

    nombre = str(ruta).replace("\\", "/").split("/")[-1]
    if algoritmo is None:
        n = nombre.lower()
        algoritmo = "ND" if "nd" in n and "vfh" not in n else ("VFH" if "vfh" in n else "?")

    return Ejecucion(
        nombre=nombre,
        algoritmo=algoritmo,
        odo=Odometria(t_pos, x, y, np.unwrap(yaw), vx, va),
        laser=Laser(np.array(t_las), angulos, rangos, rmax),
    )


def distancia_minima(laser: Laser):
    """Distancia al obstáculo más cercano en cada barrido (descarta lecturas
    fuera de rango: <= 0 o >= rango máximo)."""
    r = laser.rangos.astype(float).copy()
    r[(r <= 0.0) | (r >= laser.rango_max * 0.999)] = np.nan
    d = np.nanmin(np.where(np.isnan(r), np.inf, r), axis=1)
    d[np.isinf(d)] = laser.rango_max
    return d


# Figuras 3D de una comparativa (resultados generales):
#   1. 3d_espacio_tiempo.png: trayectoria (x, y, t) coloreada por la distancia al obstáculo
#   2. 3d_laser_tiempo.png:   superficie del láser (ángulo, t, cercanía)
PALETA_ALG = ["tab:blue", "tab:red", "tab:green", "tab:orange"]
COLOR_ALG = {}                # etiqueta del algoritmo -> color (lo rellena asignar_colores)
CMAP_DIST = "RdYlGn"          # rojo = cerca del obstáculo, verde = lejos


def asignar_colores(etiquetas):
    """Un color por algoritmo, en orden (el mismo orden que en las gráficas 2D)."""
    for indice, etiqueta in enumerate(etiquetas):
        COLOR_ALG[etiqueta] = PALETA_ALG[indice % len(PALETA_ALG)]


def preparar(ejec, umbral_v, umbral_w=None):
    """Recorta la ejecución al intervalo de movimiento, pone t = 0 al inicio
    del movimiento e interpola la distancia mínima a los instantes de
    odometría. Devuelve un diccionario con las series.

    El robot "se mueve" cuando |v| > umbral_v (o |w| > umbral_w, si se indica).
    Si no se mueve en todo el log, se conserva el log completo (se_movio=False)
    para que la ejecución cuente igualmente."""
    o, las = ejec.odo, ejec.laser
    en_movimiento = np.abs(o.v) > umbral_v
    if umbral_w is not None:
        en_movimiento = en_movimiento | (np.abs(o.w) > umbral_w)
    mov = np.flatnonzero(en_movimiento)
    se_movio = len(mov) >= 2
    if se_movio:
        i0, i1 = mov[0], min(mov[-1] + 1, len(o.t) - 1)
    else:
        i0, i1 = 0, len(o.t) - 1
    sel = slice(i0, i1 + 1)
    t0 = o.t[i0]

    t = o.t[sel] - t0
    dmin_scan = distancia_minima(las)
    dmin = np.interp(o.t[sel], las.t, dmin_scan)

    def suavizar(s, n=5):
        if len(s) < n:
            return s
        k = np.ones(n) / n
        return np.convolve(np.pad(s, (n // 2, n // 2), mode="edge"), k, "valid")

    dt = np.gradient(t)
    dt[dt <= 0] = np.nan
    v, w = o.v[sel], o.w[sel]
    a = np.nan_to_num(np.gradient(suavizar(v)) / dt)
    alfa = np.nan_to_num(np.gradient(suavizar(w)) / dt)

    m_las = (las.t >= t0) & (las.t <= o.t[i1])
    return dict(
        nombre=ejec.nombre, alg=ejec.algoritmo, se_movio=se_movio, t=t,
        x=o.x[sel], y=o.y[sel], v=v, w=w, a=a, alfa=alfa, dmin=dmin,
        las_t=las.t[m_las] - t0, las_ang=las.angulos,
        las_r=las.rangos[m_las], las_rmax=las.rango_max,
    )


def media_temporal(ejecs, claves, paso=0.1):
    """Media de varias ejecuciones sobre una rejilla común de tiempo. Se
    promedia mientras siga activa al menos la mitad de las ejecuciones."""
    t_fin = np.median([e["t"][-1] for e in ejecs])
    tg = np.arange(0.0, t_fin, paso)
    res = {"t": tg}
    for k in claves:
        M = np.full((len(ejecs), len(tg)), np.nan)
        for i, e in enumerate(ejecs):
            dentro = tg <= e["t"][-1]
            M[i, dentro] = np.interp(tg[dentro], e["t"], e[k])
        res[k] = np.nanmean(M, axis=0)
    return res


def linea_coloreada(ax, xs, ys, zs, valores, norm, cmap, lw=2.0, alpha=1.0):
    pts = np.column_stack([xs, ys, zs]).reshape(-1, 1, 3)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = Line3DCollection(segs, cmap=cmap, norm=norm, linewidths=lw, alpha=alpha)
    lc.set_array(0.5 * (valores[:-1] + valores[1:]))
    ax.add_collection3d(lc)
    return lc


def limites(ejecs, clave, margen=0.05):
    lo = min(np.nanmin(e[clave]) for e in ejecs)
    hi = max(np.nanmax(e[clave]) for e in ejecs)
    d = (hi - lo) or 1.0
    return lo - margen * d, hi + margen * d


def rotulo(alg, n):
    return f"{alg} ({n} ejecucion{'es' if n != 1 else ''})"


def figura_espacio_tiempo(grupos, dseg, titulo, ruta):
    todas = [e for g in grupos.values() for e in g]
    xl, yl, tl = limites(todas, "x"), limites(todas, "y"), (0, limites(todas, "t")[1])
    dl = limites(todas, "dmin", 0)
    norm = Normalize(vmin=min(dl[0], dseg * 0.8), vmax=dl[1])
    cmap = plt.get_cmap(CMAP_DIST)

    fig = plt.figure(figsize=(19, 7))
    algs = list(grupos)
    for k, alg in enumerate(algs + ["Superpuestas"]):
        ax = fig.add_subplot(1, len(algs) + 1, k + 1, projection="3d")
        if alg == "Superpuestas":
            for a2 in algs:
                for e in grupos[a2]:
                    ax.plot(e["x"], e["y"], e["t"], color=COLOR_ALG.get(a2, "k"),
                            lw=0.8, alpha=0.35)
                m = media_temporal(grupos[a2], ["x", "y"])
                ax.plot(m["x"], m["y"], m["t"], color=COLOR_ALG.get(a2, "k"), lw=2.8,
                        label=f"{a2} (media)")
                ax.plot(m["x"], m["y"], np.zeros_like(m["t"]),
                        color=COLOR_ALG.get(a2, "k"), lw=1.2, alpha=0.5)
            ax.legend(loc="upper left")
            ax.set_title("Ambos algoritmos")
        else:
            for e in grupos[alg]:
                linea_coloreada(ax, e["x"], e["y"], e["t"], e["dmin"], norm, cmap,
                                lw=2.0)
                ax.plot(e["x"], e["y"], np.zeros_like(e["t"]), color="0.6", lw=0.8)
                peligro = e["dmin"] < dseg
                if peligro.any():
                    ax.scatter(e["x"][peligro], e["y"][peligro], e["t"][peligro],
                               marker="x", color="k", s=10, depthshade=False)
            e0 = grupos[alg][0]
            ax.scatter(e0["x"][0], e0["y"][0], 0, marker="o", s=50, color="k")
            ax.set_title(rotulo(alg, len(grupos[alg])))
        ax.set_xlim(*xl); ax.set_ylim(*yl); ax.set_zlim(*tl)
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("t (s)")
        ax.view_init(elev=22, azim=-58)

    sm = cm.ScalarMappable(norm=norm, cmap=cmap)
    cb = fig.colorbar(sm, ax=fig.axes[: len(algs)], shrink=0.6, pad=0.02,
                      location="bottom", aspect=40)
    cb.set_label(f"Distancia al obstáculo más cercano (m)  —  "
                 f"✕ = por debajo de la distancia de seguridad ({dseg} m)")
    fig.suptitle(f"{titulo}: trayectoria en el espacio-tiempo "
                 "(cuanto más vertical, más lento avanza el robot)", fontsize=13)
    fig.savefig(ruta, dpi=150, bbox_inches="tight")
    return fig


def figura_laser(grupos, dseg, titulo, ruta, rango_vis=3.0, max_filas=200):
    """Superficie de "cercanía" = rango_vis - lectura: los obstáculos aparecen
    como montañas; cuanto más alta la cresta, más cerca está el obstáculo."""
    algs = list(grupos)
    fig = plt.figure(figsize=(8.5 * len(algs), 7.5))
    t_max = max(max(e["las_t"][-1] for e in g) for g in grupos.values())
    norm = Normalize(vmin=0, vmax=rango_vis)
    cmap = plt.get_cmap("inferno")
    z_seg = rango_vis - dseg

    for k, alg in enumerate(algs):
        # ejecución representativa: la de duración mediana
        g = sorted(grupos[alg], key=lambda e: e["t"][-1])
        e = g[len(g) // 2]
        R = e["las_r"].astype(float).copy()
        R[(R <= 0) | (R >= e["las_rmax"] * 0.999)] = rango_vis   # sin eco = libre
        C = rango_vis - np.clip(R, 0, rango_vis)                   # cercanía
        T = e["las_t"]
        paso_f = max(1, len(T) // max_filas)
        paso_c = max(1, C.shape[1] // 120)
        C, T = C[::paso_f, ::paso_c], T[::paso_f]
        ang = np.degrees(e["las_ang"][::paso_c])
        A, TT = np.meshgrid(ang, T)

        ax = fig.add_subplot(1, len(algs), k + 1, projection="3d")
        ax.plot_surface(A, TT, C, facecolors=cmap(norm(C)), rstride=1, cstride=1,
                        linewidth=0, antialiased=False, shade=False, alpha=0.95)
        # cresta: obstáculo más cercano en cada barrido
        idx = np.argmax(C, axis=1)
        ax.plot(ang[idx], T, C[np.arange(len(T)), idx] + 0.03, color="c", lw=1.6,
                label="obstáculo más cercano")
        # plano de la distancia de seguridad: lo que lo atraviesa está a < dseg
        Ap, Tp = np.meshgrid([ang[0], ang[-1]], [0, t_max])
        ax.plot_surface(Ap, Tp, np.full_like(Ap, z_seg), color="tab:cyan", alpha=0.18)
        ax.set_xlim(ang[0], ang[-1]); ax.set_ylim(0, t_max); ax.set_zlim(0, rango_vis)
        ax.set_xlabel("ángulo del haz (°)"); ax.set_ylabel("t (s)")
        ax.set_zlabel("cercanía (m)")
        ax.set_title(f"{alg} — {e['nombre']}")
        ax.view_init(elev=32, azim=-60)
        ax.legend(loc="upper left")

    sm = cm.ScalarMappable(norm=norm, cmap=cmap)
    cb = fig.colorbar(sm, ax=fig.axes, shrink=0.6, pad=0.02, location="bottom",
                      aspect=40)
    cb.set_label(f"Cercanía = {rango_vis} m − lectura del láser. Las montañas son "
                 f"obstáculos; lo que atraviesa el plano azul está a menos de {dseg} m")
    fig.suptitle(f"{titulo}: lecturas del láser en el tiempo", fontsize=13)
    fig.savefig(ruta, dpi=150, bbox_inches="tight")
    return fig


def generar_figuras_3d(grupos, dseg, titulo, carpeta_salida, rango_laser=3.0,
                       mostrar=False):
    """Genera y guarda las dos figuras 3D de una comparativa.

    grupos: {etiqueta del algoritmo: [ejecuciones preparadas con preparar()]}
    carpeta_salida: se crea si no existe. Devuelve las rutas de las imágenes."""
    asignar_colores(list(grupos))
    os.makedirs(carpeta_salida, exist_ok=True)
    rutas = [os.path.join(carpeta_salida, nombre)
             for nombre in ("3d_espacio_tiempo.png", "3d_laser_tiempo.png")]
    figuras = [
        figura_espacio_tiempo(grupos, dseg, titulo, rutas[0]),
        figura_laser(grupos, dseg, titulo, rutas[1], rango_laser),
    ]
    if mostrar:
        plt.show()
    for figura in figuras:
        plt.close(figura)
    return rutas


def generate_general_3d_figures(comparative_dir, algorithm_logs, general_dir):
    """
    Figuras 3D de una comparativa (espacio-tiempo y láser en el tiempo),
    construidas con las funciones de lectura y de figuras 3D de este mismo fichero. Se guardan en
    Resultados/General/<comparativa>/
    """
    runs_by_algorithm = {}
    for label, log_paths in algorithm_logs.items():
        runs_by_algorithm[label] = []
        for log_path in log_paths:
            try:
                player_run = leer_log(log_path, algoritmo=label)
                runs_by_algorithm[label].append(
                    preparar(player_run, LINEAR_SPEED_MOVING, ANGULAR_SPEED_MOVING)
                )
            except ValueError as error:
                raise ValueError(f"{Path(log_path).name}: {error}") from error

    generar_figuras_3d(
        runs_by_algorithm,
        SAFETY_DISTANCE_METERS,
        comparative_dir.name.replace("_", " "),
        general_dir,
        mostrar=SHOW_3D_FIGURES,
    )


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

    # Resultados generales: figuras 3D en Resultados/General/<comparativa>/
    general_dir = results_dir.parent / GENERAL_RESULTS_DIR_NAME / comparative_dir.name
    try:
        generate_general_3d_figures(comparative_dir, algorithm_logs, general_dir)
    except ValueError as error:
        print(f"AVISO: no se pudieron generar las figuras 3D de {comparative_dir.name}: {error}")


# ---------------------------------------------------------------------------------------------- main
if __name__ == "__main__":
    project_dir = Path(__file__).resolve().parent
    logs_root_dir = project_dir / "Logs"
    results_root_dir = project_dir / "Resultados" # Modificar por la comparativa deseada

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
