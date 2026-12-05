import numpy as np
import matplotlib.pyplot as plt

from ExtractPathScans import extract_path_scans
 
 
def show_player_stage_log(filename, th0):
    """
    IN:
        filename - nombre del fichero de log [str]
        th0      - ángulo inicial del robot [rad]
    OUT:
        nada
    EJEMPLO:
        show_player_stage_log('mydata2018_02_26_14_42_05.log', np.radians(45))
    """
    pos, obs = extract_path_scans(filename, th0)
    if pos is None:
        return
 
    fig, ax = plt.subplots()
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
 
    trajectory_init_color = np.array([0, 1, 0])  # verde
    trajectory_last_color = np.array([1, 0, 0])  # rojo
 
    # Trayectoria (odometría)
    n = len(pos.x)
    for i in range(1, n + 1):
        lam = i / n
        color = trajectory_init_color * (1 - lam) + trajectory_last_color * lam
        ax.plot(pos.x[i - 1], pos.y[i - 1], ".", color=color)
 
    sensory_init_color = np.array([0, 1, 1])  # cian
    sensory_last_color = np.array([0, 0, 0])  # negro
 
    # Lecturas del sensor (láser)
    n = len(obs.x)
    for i in range(1, n + 1):
        lam = i / n
        color = sensory_init_color * (1 - lam) + sensory_last_color * lam
        ax.plot(obs.x[i - 1], obs.y[i - 1], ".", color=color)
 
    plt.show()
 
 
if __name__ == "__main__":
    from pathlib import Path

    log = Path(__file__).resolve().parent.parent / "Logs_SRA" / "my_log2026_11_24_15_22_52.log"
    show_player_stage_log(str(log), np.radians(45))
 