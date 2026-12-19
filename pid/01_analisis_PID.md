# Análisis del control PID del brazo (1 dic 2026)

El controlador de `brazo_repo.ino` es un PD con compensación de zona muerta. Hay dos registros del hombro con control P sin compensación. Falta comparar las configuraciones en el brazo.

---

## 1. Qué pide el profesor (diapositivas)

**Close Loop PID**

| Diap. | Qué dice | Qué hay que poner en el informe |
|---|---|---|
| 2 | Objetivos: lazo cerrado (posición medida vs consigna), tuning empírico de Kp, Ki y Kd **de los 2 GDL principales**, extracción de datos por Serial | Un apartado por articulación (hombro y codo) con curvas medidas |
| 3 | Qué hace cada término, windup y ruido del derivativo | No hace falta teoría genérica: basta justificar cada término **en nuestro robot** |
| 4 | Gráficas "Effects of damping" (ζ de 0,1 a 1,5) y "Step response P/PI/PD/PID" | **Gráficas comparativas superpuestas** con la referencia: distintos amortiguamientos y distintos tipos de controlador |
| 5 | Diagrama de bloques del lazo (PID → PWM → motor → pot) | Diagrama del lazo **adaptado** (añadiendo minPWM, saturación, gobernador y banda de parada) |
| 6 | Bucle Arduino de ejemplo: dt, P, I, D, dirección/PWM, `Print_To_Serial(time, target, position)` | Que el código calcule con dt y saque tiempo, consigna y posición en CSV |
| 7 | Tuning heurístico (Ki = Kd = 0 → subir Kp → añadir Kd → añadir Ki pequeño) y tabla ZN / Cohen-Coon / CHR | Explicar **qué método usasteis** (heurístico, con pruebas) y por qué los otros no aplican o sí |
| 8 | Cada junta tiene distinta inercia: ajustar por separado y luego juntas; feedforward de gravedad en el hombro | Ganancias distintas por junta y comentario sobre gravedad y acoplamiento |
| 9 | Serial Plotter o PySerial; **mínimo tiempo (ms), consigna y posición real**, guardado en CSV. Gráficas con **rise time, overshoot y settling time OBLIGATORIAS** | Curvas medidas de consigna vs posición real + tabla de indicadores |
| 10 | Checklist: error bien calculado, P/I/D con dt, dirección y PWM correctos, respuesta estable sin oscilación peligrosa, CSV exportado | Que el informe deje cumplido cada punto |
| 11 | "Use the best PID possible and **explain why it is the best one**" | Comparar configuraciones malas con la final y justificar con números |

**Empirical PID Tuning** (documento, 19 págs.): avisa de que la posición es **integradora**. Por eso los métodos de curva de reacción (ZN en lazo abierto, Cohen-Coon, CHR) solo se pueden aplicar al lazo de velocidad, y el ZN en lazo cerrado sí vale para la posición. Insiste en la saturación, el anti-windup, la fricción con límites de ciclo y el periodo de muestreo, y propone una tabla de indicadores (Mp, ts ±5 %, ess, IAE, umax). Lo he seguido para las definiciones de las métricas.

**Task Programming and Extras**: lo analizo en `02_extras_y_planes.md`.

---

## 2. Qué tiene realmente nuestro proyecto

He comprobado el firmware definitivo comparando la copia del proyecto con la de tu PC (`Desktop\brazo_completo\brazo_repo\brazo_repo.ino`). Son idénticas.

| Dato | Valor | De dónde sale |
|---|---|---|
| Juntas en lazo cerrado | Hombro (pot A0, ENA 5, IN 6/7) y codo (pot A1, ENB 10, IN 12/13). La base y la pinza son servos | `brazo_repo.ino` |
| Motores | JGY-370 de 12 V con sinfín **autobloqueante**, sobre un L298N | BOM y notas del proyecto. **Las rpm exactas no están confirmadas** (el BOM recomendaba 10 rpm) |
| Sensor | Potenciómetro, media de 20 lecturas. Hombro 457 = 45° y 642 = 90° → 4,11 cuentas/°. Codo 685 = 0° y 753 = −45° → 1,51 cuentas/° (engranajes 26/44, invertido) | Calibración medida el 22 nov |
| **Tipo de controlador** | **PD** (sin Ki): `u = kp·e + kd·Δe/Δt(ms)`, `PWM = minPWM + abs((int)u)`, limitado a maxPWM | `controlarMotorEstricto()` |
| Ganancias finales | Hombro: Kp 6, Kd 1,5, minPWM 200, maxPWM 255. Codo: Kp 3, Kd 0,9, minPWM 180, maxPWM 255 | `brazo_repo.ino` |
| Ganancias anteriores | Hombro con minPWM 150 ("con 150 no se movía"). Codo Kp 2, Kd 0,9, minPWM 120 (repo del año pasado y `brazo_simple`) | Historia del código |
| Unidades | e en cuentas del ADC, Kd por **milisegundo**, salida en PWM 0–255 | Código |
| Muestreo | **No es fijo**: ≈12 ms (2 × 3,2 ms de lectura de pots + `delay(5)` + serie) | Estimado contando el código |
| Saturación y zona muerta | minPWM compensa la zona muerta y maxPWM satura. La banda proporcional es solo de 9 cuentas (2,2°) en el hombro y 25 cuentas (16,5°) en el codo | Derivado |
| Filtros | Media de 20 muestras en cada lectura del pot. El derivativo no tiene filtro | Código |
| Modo AUTO (IK / Play) | Gobernador de consigna (12 cuentas por delante, 1 cuenta dentro de las últimas 40), pulsos de 60/60 ms y parada definitiva al llegar a ±4 cuentas | Código |
| Detalles "raros" | Con u = 0 el motor gira hacia atrás a minPWM. El derivativo se calcula sobre el error y se pone a 0 en cada T | Código |
| Datos experimentales | Dos repeticiones del hombro con Kp = 6 y minPWM = 0 | `datos/` |

**Gravedad, fricción, inercia y acoplamiento.** El sinfín hace que la gravedad no mueva el brazo con el motor parado. La gravedad solo se nota al moverse: hace falta más PWM para subir que para bajar. La fricción estática domina sobre la inercia. El acoplamiento es cinemático (paralelogramo, límite hombro − codo de 20 a 160°) y dinámicamente débil, así que las juntas se pueden ajustar por separado.

**Conclusiones técnicas clave:**
1. El tiempo derivativo Kd/Kp es de 0,25 ms en el hombro y 0,30 ms en el codo. El barrido de Kd permite medir su efecto.
1. **El derivativo no hace nada.** Td = Kd/Kp = 0,25 ms, frente a un Ts de 12 ms, y aporta menos de 1 de PWM. En la práctica el control es un **P + compensación de zona muerta**.
2. Fuera de esos pocos grados el motor va saturado. Kp solo decide los últimos grados del movimiento.
3. El firmware detiene el motor al llegar para evitar inversiones de giro cerca del objetivo.
4. El ensayo E4 permite comprobar si queda error con carga.
5. La tolerancia de 4 cuentas equivale a ±1° en el hombro y a **±2,6° en el codo**. La zona de frenado de 40 cuentas equivale a 10° en el hombro y a **26° en el codo**, así que el codo tarda mucho en llegar.

---

## 3. Métodos de tuning: ¿cuál aplica?

| Método | ¿Aplica? | Por qué |
|---|---|---|
| Manual / heurístico | **Sí, es el que se usó** | Está documentado en los comentarios del código (minPWM 150 → 200 y 120 → 180, Kp del codo 2 → 3, banda de parada añadida tras el "zumbido"). Es lo que hay que contar |
| Ziegler-Nichols en lazo cerrado | Descartado | La saturación y el PWM mínimo dificultan la identificación de la ganancia crítica. |
| ZN lazo abierto, Cohen-Coon, CHR | **No** | Necesitan una respuesta FOPDT autorregulada. La posición hace una rampa y no tenemos lazo de velocidad ni sensor de velocidad |
| Relé (Åström-Hägglund) | Encaja con este lazo | El profesor lo cita como auto-tuning extra. Está en el plan C |

**No afirméis haber usado ZN, CC ni CHR.**

---

## 4. Ensayos en el brazo
- **Para medir (EXPERIMENT):** E1 a E4. La guía está en `README.md`. Los CSV que salen se procesan con `process_experiments.m`, que genera figuras `exp_*` con la etiqueta [EXPERIMENT].

### Datos que faltan y cómo conseguirlos

| Falta | Por qué hace falta | Cómo conseguirlo |
|---|---|---|
| **Curvas medidas (E2, E3)** | Son obligatorias según la diapositiva 9 | `registrar_pid.py`, unos 30 min con el robot |
| Zona muerta, velocidad y τ reales (E1) | Caracterizar los motores | `registrar_pid.py identificar` |
| Rpm del motor (etiqueta o anuncio) | Sirve para comprobar v_max | Mirar el motor o el pedido |
| Longitudes de los eslabones (L1, L2, herramienta) | Siguen como MEASURE en `config.py`. Sin ellas la IK y el apilado no aciertan | Medir con una regla, 15 min |
| Masa del cubo y su lado | Para la prueba de carga y para el apilado | Báscula o regla |
| ¿Hay notas o fotos de pruebas antiguas de ganancias? | Si las hay, tienen prioridad como "configuraciones anteriores" | Pregunta para ti |

---

## 5. Presentación oral

**Imprescindible (3 diapositivas):**
1. Diagrama del lazo con minPWM, saturación, gobernador y banda de parada, más la tabla de ganancias finales.
2. **Comparación medida** (`exp_shoulder_compare`) con la referencia superpuesta, más 3 indicadores (tr, Mp, ts) del controlador final frente a uno malo.
3. **Controlador final medido** (`exp_shoulder_final` o la secuencia): consigna frente a posición real, error y PWM.

**Si hay tiempo**, presentar el barrido de Kd y los ensayos con carga.

**Guion oral (≈40 s, en inglés):**
> Each joint uses potentiometer feedback. We tuned the PD gains and the minimum PWM by hand. In AUTO mode, the controller limits the reference and switches the motor off when the joint reaches the stop band.
