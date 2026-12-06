# **Visualización y Comparativa de Logs Player/Stage**

## Trayectoria odométrica, lecturas láser y comparación de algoritmos de evitación de obstáculos en Python y MATLAB

![Python](https://img.shields.io/badge/Python-3.14-blue?logo=python&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-Vector%20Math-013243?logo=numpy&logoColor=white)
![Matplotlib](https://img.shields.io/badge/Matplotlib-Plotting-orange)
![MATLAB](https://img.shields.io/badge/MATLAB-Compatible-red?logo=mathworks&logoColor=white)

---

## ¿En qué consiste?
Esta práctica lee ficheros de log generados por **Player/Stage** y permite:

1. **Visualizar un log** (`ShowPlayerStageLog`): dibuja en una misma gráfica
   * La **trayectoria odométrica** del robot (degradado de verde a rojo según avanza el tiempo).
   * Las **lecturas del láser** transformadas a coordenadas globales (degradado de cian a negro).

   Ambas se rotan un ángulo inicial `th0` para alinearlas con el sistema de referencia deseado.

2. **Comparar dos algoritmos de evitación de obstáculos** (`AnalisisComparativo.py`): cada algoritmo se ejecuta 5 veces (5 logs). El script normaliza las pruebas, promedia las 5 ejecuciones de cada algoritmo y compara la media global de A con la de B, obteniendo una tabla de métricas (en terminal y CSV) y gráficas de trayectorias, velocidades, aceleraciones y distancia al obstáculo más cercano. Además genera, como resultados generales, dos figuras 3D por comparativa (espacio-tiempo y láser en el tiempo).

El código de visualización está disponible en dos versiones equivalentes; la comparativa solo está en Python:

| Versión | Carpeta | Punto de entrada |
| :--- | :--- | :--- |
| **Python** | `PlayerStagePythonCode/` | `ShowPlayerStageLog.py` |
| **MATLAB** | `PlayerStageMatlabCode/` | `ShowPlayerStageLog.m` |
| **Python (comparativa)** | raíz del proyecto | `AnalisisComparativo.py` |

### Funciones principales
* **`NextTokenLine`:** busca la siguiente línea del log que contiene un token (`laser` o `position2d`).
* **`ExtractPathScans`:** recorre el log y devuelve la trayectoria (`time, x, y, th, vx, vy, vth`) y los scans láser (`x{i}, y{i}`).
* **`ShowPlayerStageLog`:** llama a las anteriores y dibuja el resultado.
* **`AnalisisComparativo`:** carga los 5 logs de cada algoritmo con `ExtractPathScans`, los normaliza, calcula media y desviación típica entre ejecuciones y genera tabla, CSVs y gráficas, incluidas las figuras 3D (lee los logs de `writelog` con su propio lector y no necesita más módulos que `ExtractPathScans` y `NextTokenLine`).

## Estructura del proyecto

```
Practica 4/
├── AnalisisComparativo.py
├── Logs/
│   ├── Comparativa_1/
│   │   ├── Algoritmo_A/              (5 logs .log)
│   │   └── Algoritmo_B/              (5 logs .log)
│   └── Comparativa_2/ ...
├── PlayerStageMatlabCode/
│   ├── ExtractPathScans.m
│   ├── NextTokenLine.m
│   └── ShowPlayerStageLog.m
├── PlayerStagePythonCode/
│   ├── ExtractPathScans.py
│   ├── NextTokenLine.py
│   └── ShowPlayerStageLog.py
└── Resultados/                       (se crea solo al ejecutar la comparativa)
    ├── Comparativa_1/
    │   ├── metricas_comparativa.csv
    │   ├── metricas_por_ejecucion.csv
    │   ├── trayectorias.png
    │   └── series_temporales.png
    └── General/
        └── Comparativa_1/
            ├── 3d_espacio_tiempo.png
            └── 3d_laser_tiempo.png
```

## Instalación y Uso

### Preparar el entorno de Python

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

### Visualizar un log en Python

```bash
python PlayerStagePythonCode/ShowPlayerStageLog.py
```

Se abrirá una ventana de Matplotlib con la trayectoria y las lecturas del láser.

#### Cargar un log distinto

El log y el ángulo inicial se definen al final de `ShowPlayerStageLog.py`:

```python
if __name__ == "__main__":
    from pathlib import Path

    log = Path(__file__).resolve().parent.parent / "Logs" / "Comparativa_1" / "Algoritmo_A" / "my_data2026_12_05_11_45_16.log"
    show_player_stage_log(str(log), np.radians(45))
```

* Para usar otro fichero, cambia la ruta del `.log` dentro de `Logs/`.
* El segundo argumento es el ángulo inicial `th0`, que se pasa en **radianes**. `np.radians(45)` convierte 45° a radianes.

También se puede usar desde otro script o consola de Python:

```python
import numpy as np
from ShowPlayerStageLog import show_player_stage_log

show_player_stage_log("ruta/al/fichero.log", np.radians(45))
```

### Visualizar un log en MATLAB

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
ShowPlayerStageLog('../Logs/Comparativa_1/Algoritmo_A/my_data2026_12_05_11_45_16.log', 45/180*pi)
```

   La ruta es relativa a `PlayerStageMatlabCode/`. También se puede copiar el log a esa carpeta y llamar solo con su nombre.

3. **Obtener los datos sin dibujar** (por ejemplo, para procesarlos):

```matlab
[path, obs] = ExtractPathScans('../Logs/Comparativa_1/Algoritmo_A/my_data2026_12_05_11_45_16.log', 45/180*pi);
```

   * `path.{time, x, y, th, vx, vy, vth}`: trayectoria odométrica.
   * `obs.x{i}`, `obs.y{i}`: puntos del scan láser `i`.

## Comparativa de algoritmos de evitación de obstáculos

Cada algoritmo se ejecuta **5 veces** y se compara la **media global** de las 5 ejecuciones de A con la media global de las 5 de B. Con varias ejecuciones, además de la media se obtiene la **desviación típica**, que indica cuánto varía cada algoritmo de una prueba a otra.

Cada comparativa es una carpeta dentro de `Logs/` (`Comparativa_1`, `Comparativa_2`...). El script las descubre solo y guarda los resultados de cada una en su propia carpeta de `Resultados/`.

### 1. Normalizar las pruebas (condiciones de grabación)

Para que la comparación sea justa, las 10 ejecuciones (5 de A y 5 de B) deben hacerse en las mismas condiciones:

* el mismo mundo de Stage y los mismos obstáculos (posición y forma),
* la misma pose inicial y el mismo objetivo,
* los mismos límites de velocidad lineal y angular,
* la misma configuración del láser,
* el mismo criterio de parada (por ejemplo, llegar a una distancia fija del objetivo).

### 2. Organizar los logs

Cada comparativa es una carpeta dentro de `Logs/`, con **una subcarpeta por algoritmo** que contiene sus **5 logs**:

```
Logs/
└── Comparativa_1/
    ├── Algoritmo_A/
    │   ├── my_data2026_12_05_11_37_48.log
    │   └── ... (5 logs)
    └── Algoritmo_B/
        ├── my_data2026_12_05_11_48_36.log
        └── ... (5 logs)
```

* **No hay que escribir ningún nombre de log en el código:** el script recorre las carpetas y busca los `.log` de forma recursiva (también encuentra los que estén en subcarpetas dentro de la carpeta de un algoritmo).
* El nombre de la subcarpeta, cambiando `_` por espacio, es la etiqueta del algoritmo en tablas y gráficas (`Algoritmo_A` → "Algoritmo A").
* Los logs de cada algoritmo se ordenan por nombre, que equivale a ordenarlos por fecha de grabación.
* Cada algoritmo debe tener exactamente `RUNS_PER_ALGORITHM` logs (5).
* Para una comparativa nueva, crea `Logs/Comparativa_2/` con sus dos subcarpetas de algoritmo.

El ángulo inicial se fija en el bloque principal del script y debe ser el mismo para todos los logs:

```python
initial_robot_angle_rad = np.radians(45)
```

### 3. Ejecutar

Desde `Practica 4`, con el entorno activado:

```bash
python AnalisisComparativo.py                  # procesa todas las comparativas de Logs/
python AnalisisComparativo.py Comparativa_1    # procesa solo la indicada
```

Se pueden indicar varias comparativas separadas por espacios. Cada una se procesa por separado y sus ventanas de gráficas se abren una tras otra, así que hay que cerrarlas para pasar a la siguiente. Si una comparativa falla (por ejemplo, un algoritmo con 4 logs), se muestra el error y el script continúa con las demás.

### 4. Qué hace el script

**Con cada ejecución (log):**

1. **Extrae** trayectoria, velocidades y scans láser (`ExtractPathScans`).
2. **Normaliza** la prueba:
   * pone el tiempo a 0 cuando el robot empieza a moverse,
   * recorta el log hasta que el robot se detiene,
   * si el robot **no se mueve en el log**, no se recorta y se usa el log completo (con el robot parado); la ejecución se incluye igualmente en las medias y el script lo avisa por pantalla,
   * remuestrea todas las señales a una malla temporal común (paso de 0,1 s).
3. **Calcula** las aceleraciones (derivando la velocidad ya suavizada) y la distancia al obstáculo más cercano en cada scan.
4. **Calcula las métricas** de esa ejecución.

**Con las 5 ejecuciones de cada algoritmo:**

5. **Métricas:** media y desviación típica de cada métrica entre las 5 ejecuciones.
6. **Series temporales:** media y desviación típica en cada instante. Las ejecuciones no duran lo mismo, así que las más cortas se completan con el robot parado hasta igualar la duración de la más larga: posición y distancia al obstáculo se mantienen en su último valor, y velocidades y aceleraciones valen 0.

### Resultados generados

| Salida | Dónde | Contenido |
| :--- | :--- | :--- |
| Tabla de métricas | Terminal | Media ± desviación típica de cada algoritmo (una por comparativa) |
| `metricas_comparativa.csv` | `Resultados/<comparativa>/` | Una fila por métrica; por algoritmo, una columna de media y otra de desviación típica |
| `metricas_por_ejecucion.csv` | `Resultados/<comparativa>/` | Una fila por ejecución (10 en total) con todas las métricas y una columna que indica si el robot se movió (1) o no (0) |
| `trayectorias.png` | `Resultados/<comparativa>/` | Trayectorias individuales y trayectoria media |
| `series_temporales.png` | `Resultados/<comparativa>/` | Cinco gráficas temporales con media ± desviación típica |
| `3d_espacio_tiempo.png`, `3d_laser_tiempo.png` | `Resultados/General/<comparativa>/` | Figuras 3D de la comparativa (resultados generales) |

Los CSV están codificados en UTF-8 con BOM para que Excel y LibreOffice muestren bien tildes y símbolos, y los valores van redondeados a 4 decimales. Si al abrirlos todo aparece en una sola columna, selecciona la coma como separador. `metricas_comparativa.csv` es la tabla para el informe, y `metricas_por_ejecucion.csv` sirve para ver si alguna ejecución se aleja mucho de las demás.

### Qué significa cada gráfica

**`trayectorias.png`: trayectorias en el plano XY**
Las líneas finas y transparentes son las 5 ejecuciones de cada algoritmo, y la línea gruesa es la trayectoria media. El círculo marca el inicio y el cuadrado el final de la trayectoria media. Sirve para ver cuánto se desvía cada algoritmo de la línea recta, por qué lado rodea el obstáculo y lo repetible que es.

**`series_temporales.png`: cinco gráficas con el mismo eje de tiempo** (segundos desde que el robot empieza a moverse). En todas, la línea es la media de las 5 ejecuciones y la banda sombreada es ±1 desviación típica: cuanto más ancha, menos repetible es el comportamiento en ese instante.

| Gráfica | Qué muestra | Cómo leerla |
| :--- | :--- | :--- |
| Velocidad lineal [m/s] | Velocidad hacia delante | Una caída indica que el robot frena ante el obstáculo. |
| Velocidad angular [rad/s] | Velocidad de giro | Los picos son maniobras de esquiva; las oscilaciones de signo indican zigzag. |
| Aceleración lineal [m/s²] | Derivada de la velocidad lineal | Picos grandes son frenazos o arranques bruscos. |
| Aceleración angular [rad/s²] | Derivada de la velocidad angular | Picos grandes son giros bruscos. |
| Distancia al obstáculo más cercano [m] | Mínimo de las lecturas láser en cada instante | La línea discontinua marca la distancia de seguridad (0,5 m). Por debajo, el robot está demasiado cerca. |

Los huecos en la curva de distancia significan que no había ningún obstáculo dentro del alcance del láser.

### Resultados generales: figuras 3D

Para cada comparativa, el script genera dos figuras 3D en `Resultados/General/<comparativa>/`. Se calculan dentro de `AnalisisComparativo.py` a partir de los mismos logs (los 5 de cada algoritmo) y con la misma normalización: t = 0 cuando el robot arranca, recorte al tramo de movimiento y, si el robot no se mueve en un log, uso del log completo. En la primera, cada algoritmo tiene su panel y un tercer panel superpone ambos con su media; en la segunda, cada algoritmo tiene su panel.

**`3d_espacio_tiempo.png`: trayectoria en el espacio-tiempo (x, y, t)**
* El color de la curva es la distancia al obstáculo más cercano: rojo, cerca; verde, lejos.
* Las cruces negras marcan los instantes por debajo de la distancia de seguridad.
* La sombra gris del suelo es la trayectoria 2D clásica.
* Cuanto más vertical es la curva, más lento avanza el robot.

**`3d_laser_tiempo.png`: lecturas del láser en el tiempo (ángulo, t, cercanía)**
* Una superficie por algoritmo, de una ejecución representativa (la de duración mediana).
* La altura es la cercanía (rango máximo visible menos la lectura): los obstáculos aparecen como montañas, y cuanto más alta la cresta, más cerca está el obstáculo.
* La línea cian marca el obstáculo más cercano en cada barrido y el plano azul claro la distancia de seguridad: lo que lo atraviesa está más cerca de ella.

Las ventanas son interactivas: se pueden girar con el ratón. Las figuras se guardan con la vista por defecto, y el color de cada algoritmo es el mismo que en las gráficas 2D. Se abren al terminar cada comparativa; se pueden desactivar con `SHOW_3D_FIGURES = False`, y entonces solo se guardan las imágenes.

Estas figuras usan las posiciones tal como las publica el log, sin la rotación del ángulo inicial `initial_robot_angle_rad` que sí se aplica a las trayectorias 2D, por lo que los ejes x e y no coinciden con los de `trayectorias.png`.

### Qué significa cada fila de la tabla

Cada valor de la tabla es la **media ± desviación típica de las 5 ejecuciones**. Cada métrica se calcula primero para cada ejecución y después se promedia.

| Métrica | Significado |
| :--- | :--- |
| Duración [s] | Tiempo desde que el robot arranca hasta que se detiene. |
| Longitud trayectoria [m] | Distancia total recorrida. |
| Eficiencia (recta/trayectoria) | Distancia en línea recta entre inicio y fin dividida por la longitud recorrida. Cuanto más cerca de 1, más directa es la trayectoria. |
| Velocidad lineal media / máx [m/s] | Velocidad hacia delante media y máxima. |
| \|w\| medio [rad/s] | Velocidad angular media en valor absoluto: cuánto gira en total. |
| Cambios de signo de w | Número de veces que cambia el sentido de giro; más cambios indican más oscilación. |
| RMS aceleración lineal / angular | Intensidad típica de las aceleraciones. Valores bajos indican un movimiento más suave. |
| Distancia mínima a obstáculo [m] | Punto de máximo acercamiento: la métrica de seguridad más directa. |
| Distancia media a obstáculo [m] | Margen medio que mantiene el robot con los obstáculos visibles. |
| % tiempo con d < 0.5 m | Proporción del tiempo que pasa por debajo de la distancia de seguridad. |

La desviación típica es la **muestral** (dividiendo entre n − 1). Una desviación grande respecto a la media indica que el algoritmo es poco repetible en esa métrica, y que una diferencia pequeña entre A y B puede no ser significativa.

### Parámetros ajustables

Están al principio de `AnalisisComparativo.py`:

| Constante | Valor por defecto | Función |
| :--- | :--- | :--- |
| `RUNS_PER_ALGORITHM` | 5 | Número de logs (ejecuciones) que debe tener cada algoritmo. |
| `TIME_STEP_SECS` | 0.1 | Paso de la malla temporal común [s]. |
| `LINEAR_SPEED_MOVING` | 0.02 | Velocidad lineal a partir de la cual se considera que el robot se mueve [m/s]. |
| `ANGULAR_SPEED_MOVING` | 0.02 | Velocidad angular a partir de la cual se considera que el robot se mueve [rad/s]. |
| `SAFETY_DISTANCE_METERS` | 0.5 | Distancia de seguridad usada en la gráfica y en la métrica de riesgo [m]. |
| `SMOOTHING_WINDOW_SECS` | 0.5 | Ventana de suavizado antes de derivar la velocidad [s]. |
| `SHOW_3D_FIGURES` | `True` | Abre las figuras 3D en ventanas interactivas (si es `False`, solo se guardan). |

### Limitaciones

* Los logs de `writelog` solo guardan los datos del robot, no las órdenes que envía el algoritmo. Las velocidades que se representan son las que el simulador publica en `position2d`; en Stage equivalen a la velocidad comandada, aunque este fichero no registra las órdenes directamente.
* La media temporal se hace instante a instante, así que si las ejecuciones tienen duraciones muy distintas, el tramo final de la curva media refleja sobre todo a las ejecuciones más largas, completadas con el robot parado en las demás.
* Si el robot no se mueve en un log, esa ejecución cuenta igualmente en la media usando el log completo. Esto afecta a las medias de duración, velocidades, aceleraciones y distancias, y puede alejarlas del comportamiento típico del algoritmo. La eficiencia de trayectoria no se puede calcular en esa ejecución (no hay recorrido) y se excluye de su media. Conviene revisar la columna de movimiento de `metricas_por_ejecucion.csv` para saber qué ejecuciones están en este caso.
* Con solo 5 ejecuciones por algoritmo, la desviación típica es una estimación aproximada de la variabilidad real.

## Formato del log

Cada línea tiene la forma `tiempo host robot interfaz índice tipo subtipo payload`. Las líneas que empiezan por `##` son cabecera. El tipo `004` es configuración (geometría) y el `001` son datos. El parser busca dos interfaces:

* **`laser`:** cada scan trae ángulo mínimo y máximo, resolución, alcance máximo, número de medidas y los pares `(distancia, intensidad)`. Las distancias iguales o superiores al alcance máximo se descartan (`NaN`).
* **`position2d`:** contiene la odometría (posición `x, y, th`, velocidades `vx, vy, vth` y estado de bloqueo).

Cada lectura de posición va seguida de un scan láser, a 10 Hz en el log de ejemplo.

## Posibles problemas

* **`ModuleNotFoundError`:** `ExtractPathScans.py` y `NextTokenLine.py` deben estar en `PlayerStagePythonCode/`, y `AnalisisComparativo.py` en la raíz del proyecto, junto a esa carpeta.
* **`ERROR en Comparativa_N: Algoritmo X: se esperaban 5 logs y hay N`:** la subcarpeta de ese algoritmo no tiene exactamente 5 logs `.log`. Añade o quita logs, o cambia `RUNS_PER_ALGORITHM`.
* **`ERROR ... se necesitan al menos dos carpetas de algoritmo`:** la comparativa debe tener al menos dos subcarpetas (`Algoritmo_A`, `Algoritmo_B`).
* **`AVISO: no se pudieron generar las figuras 3D de Comparativa_N: ...`:** no se encontraron datos de `position2d` o de `laser` en uno de los logs (el mensaje incluye su nombre). Las demás salidas de la comparativa ya se han guardado.
* **`AVISO: nombre_del_log.log (...): el robot no se mueve`:** ese log no contiene movimiento por encima de los umbrales. No es un error: se usa el log completo y la ejecución cuenta en la media. Si es una grabación vacía o de prueba y no quieres que cuente, quítala de la carpeta del algoritmo, o ajusta los umbrales de movimiento.
* **No se abre la ventana de la gráfica:** en Ubuntu/Debian es necesario instalar el soporte de interfaz con `sudo apt install python3-tk`.
* **`externally-managed-environment` al hacer `pip install`:** se resuelve usando el entorno virtual.

---
*Los ficheros `.m` originales (`ExtractPathScans`, `NextTokenLine`, `ShowPlayerStageLog`) forman parte del material proporcionado en la asignatura. Este software tiene fines académicos.*