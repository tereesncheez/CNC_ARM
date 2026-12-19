# Control PID del brazo real

Para analizar los registros existentes, abre la carpeta `matlab/` en MATLAB y ejecuta `process_experiments`. Lee los CSV de `datos/` y guarda las gráficas en `figures/` y las tablas en `tables/`.

## Documentación en la raíz

- `README.md` reúne el inventario y la guía de uso.
- `01_analisis_PID.md` explica el control del hombro y del codo, los ajustes y los ensayos pendientes.
- `02_extras_y_planes.md` recoge funciones del brazo, mejoras propuestas y tareas de entrega.
- `INFORME_PID_section_EN.md` es el borrador en inglés sobre calibración, control y validación experimental.

## datos/ — registros del hombro

Dos repeticiones de 420 muestras cada una con control proporcional, Kp = 6 y minPWM = 0. Cada fila contiene tiempo, consigna, posición, salida del controlador y PWM.

- `shoulder_compare_P_only_no_dead_zone_comp_Kp_6_minPWM_0_r1.csv` registra la primera prueba. La posición varía entre 116,03° y 116,27°.
- `shoulder_compare_P_only_no_dead_zone_comp_Kp_6_minPWM_0_r2.csv` registra la segunda. La posición se mantiene en 116,51° aunque cambia el PWM.

**Antes de comparar**, revisa la posición inicial. Las cabeceras indican 60° y las mediciones comienzan cerca de 116°. Ninguna prueba alcanza la referencia de 90°.

## firmware/ — programas de Arduino

- `ensayo_pid/ensayo_pid.ino` ejecuta ensayos de identificación y comparación de ganancias a 100 Hz.
- `brazo_repo_pid/brazo_repo_pid.ino` es la variante con integral en modo AUTO y tolerancias por articulación.

El programa original `brazo_repo.ino` pertenece al proyecto principal y no está en esta carpeta.

## python/ — adquisición de datos

- `registrar_pid.py` se comunica con Arduino por el puerto serie y guarda los ensayos en CSV. Requiere PySerial.

## matlab/ — análisis de las mediciones

- `process_experiments.m` agrupa los CSV por articulación y ensayo y calcula las medias de las repeticiones.
- `params_joints.m` contiene la calibración y las ganancias de referencia.
- `step_metrics.m` calcula tiempos de respuesta, sobreimpulso, errores y esfuerzo de control.
- `plot_family.m` compara las respuestas y el PWM de varios ensayos.
- `plot_final.m` representa consigna, posición, error y PWM del controlador final.
- `pid_colors.m` define los colores de las gráficas.
- `save_fig.m` exporta las gráficas a PNG y PDF.
- `write_metrics_table.m` guarda los indicadores en CSV y Markdown.

## pc_extras/ — herramientas para el PC

Estos scripts necesitan los módulos de la carpeta `pc/` del proyecto principal.

- `run_gui_log.py` abre la interfaz y guarda la telemetría del brazo en CSV.
- `generar_apilado.py` calcula secuencias de recogida y apilado mediante cinemática inversa.

## Guía rápida de los ensayos (≈30 min con el robot)

Antes de empezar: alimentación de 12 V con interruptor a mano, brazo lejos de la mesa, **Monitor serie y GUI cerrados**. Hace falta `pip install pyserial`. Cambia `COM3` por tu puerto.

1. **Comparación de ganancias (E2).** Sube `firmware/ensayo_pid/ensayo_pid.ino` y ejecuta:
   ```
   cd pid\python
   python registrar_pid.py ensayo --port COM3 --joint shoulder --plan compare
   python registrar_pid.py ensayo --port COM3 --joint elbow --plan compare
   ```
   Antes de cada prueba pregunta (Enter = ejecutar, s = saltar, q = salir) y lleva la junta sola al punto de inicio. Con más tiempo, usa `--plan all` (barridos de Kp, Kd y Ki) y `--repeats 3`.
2. **Identificación (E1, opcional):** `python registrar_pid.py identificar --port COM3 --joint shoulder` (y luego el codo).
3. **Controlador final (E3).** Vuelve a subir **`brazo_repo.ino`** (el de siempre) y ejecuta:
   ```
   python registrar_pid.py final --port COM3 --joint shoulder
   python registrar_pid.py final --port COM3 --joint elbow
   ```
   El script hace de GUI: modo teclado → AUTO → puntos. Mueve una junta y deja la otra quieta.
4. **Carga (E4):** repite el paso 3 con un cubo en la pinza, primero con `brazo_repo.ino` y después con `brazo_repo_pid.ino`.
5. **Gráficas:** en MATLAB, `cd pid/matlab` y luego `process_experiments` → `figures/exp_*.png` y `tables/exp_*.md`.
