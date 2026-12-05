from NextTokenLine import next_token_line# **Visualización de Logs Player/Stage**
 
## Trayectoria odométrica y lecturas láser de un robot móvil en Python y MATLAB
 
![Python](https://img.shields.io/badge/Python-3.14-blue?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-Vector%20Math-013243?logo=numpy&logoColor=white)
![Matplotlib](https://img.shields.io/badge/Matplotlib-Plotting-orange)
![MATLAB](https://img.shields.io/badge/MATLAB-Compatible-red?logo=mathworks&logoColor=white)
 
---
 
## ¿En qué consiste?
Esta práctica de lee un fichero de log generado por **Player/Stage** y dibuja en una misma gráfica:
 
* La **trayectoria odométrica** del robot (degradado de verde a rojo según avanza el tiempo).
* Las **lecturas del láser** transformadas a coordenadas globales (degradado de cian a negro).
 
Ambas visualizaciones se rotan un ángulo inicial `th0` para alinearlas con el sistema de referencia deseado.
 
El código está disponible en dos versiones equivalentes:
 
| Versión | Carpeta | Punto de entrada |
| :--- | :--- | :--- |
| **Python** | `PlayerStagePythonCode/` | `ShowPlayerStageLog.py` |
| **MATLAB** | `PlayerStageMatlabCode/` | `ShowPlayerStageLog.m` |
 
### Funciones principales
* **`NextTokenLine`:** busca la siguiente línea del log que contiene un token (`laser` o `position2d`).
* **`ExtractPathScans`:** recorre el log y devuelve la trayectoria (`time, x, y, th, vx, vy, vth`) y los scans láser (`x{i}, y{i}`).
* **`ShowPlayerStageLog`:** llama a las anteriores y dibuja el resultado.
 
## Estructura del proyecto
 
```
Practica 4/
├── Logs_SRA/
│   └── my_log2026_11_24_15_22_52.log
├── PlayerStageMatlabCode/
│   ├── ExtractPathScans.m
│   ├── NextTokenLine.m
│   ├── ShowPlayerStageLog.m
│   └── my_log2026_11_24_15_22_52.log
└── PlayerStagePythonCode/
    ├── ExtractPathScans.py
    ├── NextTokenLine.py
    └── ShowPlayerStageLog.py
```
 
## Instalación y Uso
 
### Ejecución en Python
 
1. **Abrir un terminal en la carpeta del proyecto** (las comillas son necesarias si la ruta tiene espacios o tildes):
 
```bash
cd "/ruta/a/Practica 4"
```
 
2. **Crear el entorno virtual e instalar las dependencias** (solo la primera vez):
 
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install numpy matplotlib
```
 
   En Windows, el entorno se activa con `.venv\Scripts\activate`.
 
3. **Activar el entorno** (cada vez que se abra un terminal nuevo):
 
```bash
source .venv/bin/activate
```
 
4. **Ejecutar el script:**
 
```bash
python PlayerStagePythonCode/ShowPlayerStageLog.py
```
 
   Se abrirá una ventana de Matplotlib con la trayectoria y las lecturas del láser.
 
#### Cargar un log distinto
 
El log y el ángulo inicial se definen al final de `ShowPlayerStageLog.py`:
 
```python
if __name__ == "__main__":
    from pathlib import Path
 
    log = Path(__file__).resolve().parent.parent / "Logs_SRA" / "my_log2026_11_24_15_22_52.log"
    show_player_stage_log(str(log), np.radians(45))
```
 
* Para usar otro fichero, cambia el nombre del `.log` dentro de `Logs_SRA/`.
* El segundo argumento es el ángulo inicial `th0`, que se pasa en **radianes**. `np.radians(45)` convierte 45° a radianes.
 
También se puede usar desde otro script o consola de Python:
 
```python
import numpy as np
from ShowPlayerStageLog import show_player_stage_log
 
show_player_stage_log("ruta/al/fichero.log", np.radians(45))
```
 
#### Posibles problemas
 
* **`ModuleNotFoundError`:** los tres `.py` deben estar en la misma carpeta.
* **No se abre la ventana de la gráfica:** en Ubuntu/Debian es necesario instalar el soporte de interfaz con `sudo apt install python3-tk`.
* **`externally-managed-environment` al hacer `pip install`:** se resuelve usando el entorno virtual (paso 2).
 
### Ejecución en MATLAB
 
1. **Abrir MATLAB** y situarse en la carpeta del código:
 
```matlab
cd('/ruta/a/Practica 4/PlayerStageMatlabCode')
```
 
   Alternativamente, se puede añadir la carpeta al path:
 
```matlab
addpath('/ruta/a/Practica 4/PlayerStageMatlabCode')
```
 
2. **Llamar a la función** con el fichero de log y el ángulo inicial en radianes:
 
```matlab
ShowPlayerStageLog('my_log2026_11_24_15_22_52.log', 45/180*pi)
```
 
   Esa llamada funciona tal cual porque hay una copia del log dentro de `PlayerStageMatlabCode/`. Para usar el de `Logs_SRA/`, indica la ruta relativa:
 
```matlab
ShowPlayerStageLog('../Logs_SRA/my_log2026_11_24_15_22_52.log', 45/180*pi)
```
 
3. **Obtener los datos sin dibujar** (por ejemplo, para procesarlos):
 
```matlab
[path, obs] = ExtractPathScans('my_log2026_11_24_15_22_52.log', 45/180*pi);
```
 
   * `path.{time, x, y, th, vx, vy, vth}`: trayectoria odométrica.
   * `obs.x{i}`, `obs.y{i}`: puntos del scan láser `i`.
 
## Formato del log
 
El parser busca dos tipos de líneas:
 
* **`laser`:** la primera es la cabecera y la segunda contiene la configuración (ángulo mínimo y máximo, distancia máxima y número de datos). Las siguientes contienen las medidas. Las distancias iguales o superiores al máximo se descartan (`NaN`).
* **`position2d`:** contiene la odometría (posición `x, y, th` y velocidades `vx, vy, vth`).
 
Cada lectura de posición va seguida de un scan láser.
 
---
*Los ficheros `.m` originales (`ExtractPathScans`, `NextTokenLine`, `ShowPlayerStageLog`) forman parte del material proporcionado en la asignatura. Este software tiene fines académicos.*
 
