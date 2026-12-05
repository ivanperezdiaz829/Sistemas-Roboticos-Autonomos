from types import SimpleNamespace
import numpy as np
from NextTokenLine import next_token_line


def _str2num(s):
    """Equivalente simple de str2num de MATLAB para una fila de números."""
    return np.array(s.split(), dtype=float)


def extract_path_scans(filename, th0):
    """
    IN:
        filename - nombre del fichero de log [str]
        th0      - ángulo inicial del robot [rad]
    OUT:
        path - objeto con los campos time, x, y, th, vx, vy, vth (np.ndarray)
        obs  - objeto con los campos x, y (listas de np.ndarray, uno por scan)
    EJEMPLO:
        pos, obs = extract_path_scans('mydata2018_02_26_14_42_05.log', np.radians(45))
    """
    ranger_name = "laser"
    position_name = "position2d"

    try:
        f = open(filename)
    except OSError:
        print("GetObstacles: ERROR file not found " + filename)
        return None, None

    with f:
        # Primera cabecera del ranger
        next_token_line(f, ranger_name)

        # Configuración del ranger
        ranger_line, pos = next_token_line(f, ranger_name)
        ranger_conf = _str2num(ranger_line[pos + len(ranger_name) + 1:])

        min_angle = ranger_conf[4]
        max_angle = ranger_conf[5]
        max_dist = ranger_conf[7]

        # Primera cabecera de posición
        next_token_line(f, position_name)

        time, x, y, th, vx, vy, vth = [], [], [], [], [], [], []
        obs_x, obs_y = [], []

        while True:
            # Siguiente posición
            position_line, pos = next_token_line(f, position_name)
            if position_line is None:
                break

            position_data = _str2num(position_line[:pos])
            try:
                time.append(position_data[0])
            except IndexError:
                print("ExtractPathObs2: Error reading log file")
            position_data = _str2num(position_line[pos + len(position_name) + 1:])

            # posiciones odométricas
            x.append(position_data[3])
            y.append(position_data[4])
            th.append(position_data[5])

            # velocidades odométricas
            vx.append(position_data[6])
            vy.append(position_data[7])
            vth.append(position_data[8])

            # Siguiente scan
            ranger_line, pos = next_token_line(f, ranger_name)
            if ranger_line is None:
                break

            ranger_data = _str2num(ranger_line[pos + len(ranger_name) + 1:])
            n_data = int(ranger_data[8])
            ranger_data = ranger_data[9::2]
            ranger_data[ranger_data >= max_dist] = np.nan

            angles = np.linspace(min_angle, max_angle, n_data)

            xo = ranger_data * np.cos(angles + th[-1])
            yo = ranger_data * np.sin(angles + th[-1])

            obs_x.append(xo + x[-1])
            obs_y.append(yo + y[-1])

    n_scans = len(obs_x)

    path = SimpleNamespace(
        time=np.array(time), x=np.array(x), y=np.array(y), th=np.array(th),
        vx=np.array(vx), vy=np.array(vy), vth=np.array(vth),
    )
    obs = SimpleNamespace(x=obs_x, y=obs_y)

    # Rotación de th0 (equivale a cart2pol -> sumar th0 al ángulo -> pol2cart)
    for i in range(n_scans):
        a = np.arctan2(obs.y[i], obs.x[i])
        m = np.hypot(obs.x[i], obs.y[i])
        obs.x[i] = m * np.cos(a + th0)
        obs.y[i] = m * np.sin(a + th0)

        p_theta = np.arctan2(path.y[i], path.x[i])
        p_r = np.hypot(path.x[i], path.y[i])
        path.x[i] = p_r * np.cos(p_theta + th0)
        path.y[i] = p_r * np.sin(p_theta + th0)

    return path, obs