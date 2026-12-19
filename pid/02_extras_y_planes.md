# Extras y estrategia de nota (1 dic 2026)

Fuente: "Task Programming and Extras" (diap. 2 y 7–12), comparada con el código real de `brazo/control/pc` (GUI) y `brazo/simple/brazo_repo` (firmware).

**Tipos de requisito:**
- **[OBL]** obligatorio: tarea de pick & place / apilado, robustez del PID con la carga y PID con gráficas.
- **[EXTRA]** extra que el profesor nombra explícitamente: GUI, teleoperación, auto-tuning, gain scheduling, feedforward, suavizado de trayectorias. FK/IK es "opcional pero importante".
- **[+]** mejora propia cuyo efecto en la nota **no está confirmado**.

## 1. Tabla comparativa

| Feature | Tipo | Current status | Evidencia | Missing elements | Estimated time | Effort | Hardware required | Potential grade impact | Priority |
|---|---|---|---|---|---|---|---|---|---|
| PID con gráficas medidas | OBL | **Parcial**: dos pruebas P del hombro | `brazo_repo.ino`, registros en `pid/datos` | Ensayos E2/E3 y Ki (`brazo_repo_pid.ino`) | 1–1,5 h | Bajo | Robot (solo software) | **Muy alto** | 1 |
| Pick & place / apilado | OBL | **Parcial**: grabar y reproducir a mano (teach & repeat) | Pestaña "C: Record", `secuencia.py`, `play_tick` | Medir los eslabones, generar la secuencia con IK (`generar_apilado.py`) y probar | 1,5–3 h | Medio | Robot y cubos | **Muy alto** | 2 |
| Robustez con la carga | OBL | **No demostrada** | Seguridad: watchdog, pot mal conectado, límites | Ensayo E4 con cubo, PD frente a PID | 30 min | Bajo | Robot y cubo | Alto | 3 |
| GUI | EXTRA | **Implementada** | `control/pc` (pygame): datos en vivo, actuadores, IK con plantilla, grabar, rutas, E-STOP; capturas en `control/docs/img` | Documentarla en el informe | 30 min | Muy bajo | No | Alto | 4 |
| Teleoperación (joysticks) | EXTRA | **Implementada** con joysticks físicos y teclado del PC. **Parcial** con gamepad (la clase `GamepadInput` sigue en `inputs.py`, pero se quitó de la GUI el 23 nov) | `brazo_repo.ino` modo 0, `inputs.py` | Documentar. Opcional: volver a activar el gamepad | 15 min / 1 h | Muy bajo / Bajo | Gamepad (opcional) | Medio-alto | 5 |
| FK | EXTRA | **Implementada** | `kinematics.py`, punta en plantilla en LIVE DATA | Verificarla con movimientos reales (lo pide el checklist) | 30 min | Bajo | Robot y regla | Medio | 6 |
| IK | EXTRA | **Implementada**, pero no validada (longitudes placeholder) | `inverse_kinematics.py`, pestaña IK con x,y en cm y rayos | Medir L1, L2 y la herramienta; probar 3–5 puntos de la plantilla y anotar el error en mm | 45 min | Bajo | Robot y regla | **Alto** | 2 (va con el apilado) |
| FSM | EXTRA/OBL | **Implementada** | Firmware: modos JOYSTICK, TECLADO y AUTO, con E-STOP y watchdog. PC: `play_tick` no bloqueante. `generar_apilado.py` sigue APPROACH→GRIP→LIFT→PLACE→RETURN | Dibujar el diagrama de estados en el informe | 30 min | Muy bajo | No | Medio | 7 |
| Trayectorias y suavizado | EXTRA | **Parcial**: gobernador de consigna, frenado cerca del punto, pulsos lentos, rutas alternativas y trayectoria planificada dibujada | `brazo_repo.ino`, `rutas.py` | Perfil temporal (trapezoidal) en el PC y gráficas | 3 h | Medio | Robot | Medio | 10 |
| Datos experimentales (CSV) | OBL | **Nuevo**: `registrar_pid.py` y `run_gui_log.py` | `pid/python`, `pid/pc_extras` | Usarlos | 10 min | Muy bajo | Robot | Alto | 1 |
| PID auto-tuning (relé) | EXTRA | No implementado | Pendiente de ensayo | Modo relé en `ensayo_pid.ino`, cálculo de Ku y Pu, y una tabla | 4–5 h | Medio-alto | Robot | Medio | 12 |
| Gain scheduling | EXTRA | No implementado | — | minPWM y Kp en función de la extensión o de cos θ | 3 h, después de E1 | Medio | Robot | Bajo-medio | 13 |
| Gravedad / feedforward | EXTRA | **Parcial**: minPWM es un feedforward estático (compensa la zona muerta), igual al subir y al bajar | `brazo_repo.ino` | Offset distinto al subir y al bajar, y luego un término k·cos θ | 1 h (subir/bajar) / 3 h (cos θ) | Bajo / Medio | Robot | Medio | 11 |
| Rutas alternativas y "same way back" | [+] | Implementado | `rutas.py` | Documentarlo | 15 min | Muy bajo | No | Bajo-medio | 8 |
| Coordenadas de la plantilla del profesor | [+] | Implementado | `plantilla.py` | Documentarlo | 10 min | Muy bajo | No | Bajo-medio | 8 |
| Tests automáticos (49 pytest y test del firmware en el PC) | [+] | Implementado | `control/pc/tests`, `firmware/test_host` | Mencionarlo en una línea | 10 min | Muy bajo | No | Bajo | 8 |
| Seguridad (watchdog 300 ms, pot mal conectado, límites, E-STOP, IK limitada) | OBL/[+] | Implementado | `brazo_repo.ino`, `seguridad.py` | Tabla en el informe | 20 min | Muy bajo | No | Medio | 7 |

## 2. Ordenado de menor a mayor esfuerzo

1. Documentar lo que ya existe: GUI, teleoperación, FSM, seguridad, rutas, plantilla y tests (muy bajo, unos 2 h en total repartidos).
2. `run_gui_log.py` y `registrar_pid.py` (10 min de preparación).
3. Ensayos E1–E3 (1 h).
4. Medir eslabones y validar FK/IK (45 min).
5. `brazo_repo_pid.ino` y el ensayo E4 con cubo (45 min).
6. Apilado automático (`generar_apilado.py` + pruebas, 1,5–3 h).
7. Offset distinto al subir y al bajar (1 h).
8. Perfil trapezoidal (3 h).
9. Gain scheduling (3 h) y auto-tuning por relé (4–5 h).

## 3. Ranking por beneficio/esfuerzo

1. **Ensayos E2/E3 con `registrar_pid.py`**: obligatorio, y sin ellos el apartado PID cae.
2. **Documentar los extras que ya tenéis**: cuesta casi nada y suma mucho.
3. **`brazo_repo_pid.ino` y el ensayo E4**: convierte el PD en un PID de verdad (lo exige el enunciado) y demuestra robustez.
4. **Medir eslabones, validar IK y apilado con `generar_apilado.py`**: es la tarea principal.
5. Volver a activar el gamepad.
6. Offset distinto al subir y al bajar.
7. Perfil trapezoidal.
8. Auto-tuning por relé.
9. Gain scheduling.

## 4. Planes

### Plan A — Quick wins (1–2 h), sin tocar código que funciona
1. Subir `pid/firmware/ensayo_pid/ensayo_pid.ino` y ejecutar `registrar_pid.py ensayo --joint shoulder --plan compare` y luego `--joint elbow` (25 min).
2. Volver a subir `brazo_repo.ino` y ejecutar `registrar_pid.py final --joint shoulder` y `--joint elbow` (10 min).
3. `process_experiments` en MATLAB → figuras `exp_*` en el informe (5 min).
4. Copiar `pid/pc_extras/run_gui_log.py` junto a `run_gui.py` y grabar con él la demo de la GUI (5 min).
5. Hacer capturas y escribir un párrafo por extra que ya existe (GUI, teleoperación, FK/IK, FSM, seguridad, rutas). Las capturas ya están en `control/docs/img` (30 min).

### Plan B — Grade optimization (3–5 h) = Plan A más:
6. Ensayo E1 (`identificar`) y análisis con `process_experiments`.
7. Medir L1, L2, tool_x y tool_z en `pc/arm_config.json` y validar la IK en 5 puntos de la plantilla (tabla de errores en mm) (45 min).
8. Subir `pid/firmware/brazo_repo_pid/brazo_repo_pid.ino` y repetir `final` **con un cubo en la pinza**: comparación PD frente a PID (E4) (45 min). Si se comporta igual o mejor, se queda como controlador final y el informe pasa a decir "PID".
9. Apilado: `generar_apilado.py --pick "x,y;x,y" --place="x,y" --cube <mm>` → cargar la secuencia en la pestaña Record → Play, y grabarlo con `run_gui_log.py` (1,5 h).

### Plan C — Advanced (1–2 días) = Plan B más:
10. Auto-tuning por relé: añadir `r amp dur` a `ensayo_pid.ino` (salida ±(minPWM+amp) según el signo del error), medir la amplitud a y el periodo Pu, calcular Ku = 4·amp/(π·a) y comparar las ganancias ZN y CHR con las finales (5 h).
11. Gravedad: offset de subida y bajada como función de cos θ (feedforward), con un ensayo de comparación (3 h).
12. Perfil trapezoidal en el PC: enviar consignas T intermedias desde `play_tick` y comparar las gráficas con y sin perfil (3 h).

## 5. Código entregado y dónde va

| Archivo (en `pid/`) | Dónde ponerlo | Qué cambia | Dependencias | Validación |
|---|---|---|---|---|
| `firmware/ensayo_pid/ensayo_pid.ino` | Sketch aparte (no sustituye nada) | Nada de lo existente | IDE de Arduino | Dos registros de hombro en datos/ |
| `python/registrar_pid.py` | Cualquier carpeta | — | `pip install pyserial` | Probado contra placas falsas: ensayo y final |
| `firmware/brazo_repo_pid/brazo_repo_pid.ino` | Sketch aparte: se vuelve atrás subiendo `brazo_repo.ino` | 4 cambios marcados "PID 1/12" | — | Prueba en el PC con carga pesada: el original se para 40 cuentas antes del objetivo y este llega a unas 3 |
| `pc_extras/run_gui_log.py` | `pc/`, junto a `run_gui.py` | Nada dentro de `pc/brazo` | Las de la GUI | Importa bien y crea `logs/telemetry_*.csv` |
| `pc_extras/generar_apilado.py` | `pc/` | Escribe `pc/secuencias/apilar_N.json` | Las de la GUI | Probado. Con las longitudes placeholder casi ningún punto es alcanzable, con longitudes realistas sí |
| `matlab/*.m` | Abrir la carpeta en MATLAB | — | MATLAB R2020a+ o Octave 8, sin toolboxes | Ejecutado entero en Octave 8.4 |

**Texto en inglés para el informe (extras):**
> *Task-level state machine.* The board runs a mode machine (JOYSTICKS / KEYBOARD / AUTO, plus E-STOP and a 300 ms watchdog). The PC runs a non-blocking playback machine (move → wait for "reached" or timeout → actuate gripper → dwell → next). Stacking sequences are generated from template coordinates with the IK as APPROACH → DESCEND → GRIP → LIFT → TRANSFER → PLACE(level k) → RELEASE → RETREAT.

**Cómo enseñarlo en la presentación:**
- vídeo del apilado con la GUI en pantalla dividida;
- la gráfica medida de PD frente a PID con cubo.

## 6. Checklist antes de entregar (por prioridad)

1. [ ] E2: ensayos de comparación medidos, hombro y codo (`registrar_pid.py ensayo`)
2. [ ] E3: controlador final medido, consigna frente a posición real (`registrar_pid.py final`)
3. [ ] `process_experiments` → figuras `exp_*` y tablas con tr, Mp y ts **medidos** en el informe
4. [ ] Decidir el controlador final: PD actual o `brazo_repo_pid` tras el E4 con cubo, y que el informe diga la verdad sobre cuál es
5. [ ] Medir las longitudes de los eslabones → `arm_config.json`, y validar la IK con error en mm
6. [ ] Apilado de cubos funcionando: vídeo y secuencia guardada
7. [ ] Completar el informe en inglés con los resultados medidos.
8. [ ] Documentar los extras existentes (GUI, teleoperación, FK/IK, FSM, seguridad, rutas, plantilla)
9. [ ] Revisar los parámetros medidos en E1.
10. [ ] Vídeos grabados y presentación corta (3 diapositivas de PID; ver `01_analisis_PID.md` §5)
11. [ ] Repasar el checklist de la diapositiva 10 (Close Loop PID) y de la diapositiva 12 (Extras) punto por punto
