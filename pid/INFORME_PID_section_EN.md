# Closed-Loop Joint Control and PID Tuning


## 1. Closed-Loop Control Architecture

The arm has two closed-loop degrees of freedom actuated by DC motors, the **shoulder** and the **elbow**. The base and the gripper are hobby servos with their own internal position loop and are not tuned here. Each DC joint is a JGY-370 12 V worm-gear motor driven by one channel of an L298N H-bridge, with a linear potentiometer as the position sensor. The shoulder pot sits directly on the joint shaft. The elbow pot is driven through a 26:44 gear pair and turns the opposite way, which the firmware handles through its calibration. All real-time control runs on the Arduino Mega (`brazo_repo.ino`). The PC GUI only sends set-points (`T` command) and displays the 20 Hz telemetry. It never closes a loop over USB.

For each joint the loop of Fig. 1 is executed:

- the potentiometer is read with a 20-sample average (≈3.2 ms), giving θ in counts (10-bit ADC);
- the error is e = θ_d − θ, in counts;
- a PD law with dead-zone compensation computes the PWM duty;
- the sign of the output selects the H-bridge direction pins.

*[Fig. 1: block diagram. Reuse the course diagram (Close Loop PID, slide 5) and add the dead-zone compensation block, the saturation, the reference governor and the stop band described in §3.]*

The worm gearbox is **self-locking**: with the motor off, gravity cannot back-drive the link. This property shapes the whole design. Holding a pose needs no control effort, and the motor can be switched off once the joint has arrived.

## 2. Sensor calibration

**Sensor resolution.** The two-point calibrations measured on the arm (Table 1) give 4.11 counts/deg at the shoulder (0.24 deg/count) and 1.51 counts/deg at the elbow (0.66 deg/count). Because of the 26:44 reduction, the elbow pot uses a smaller range, so the elbow is almost three times coarser than the shoulder.

**Table 1 – Calibration and controller constants of the final firmware (`brazo_repo.ino`)**

| | Shoulder | Elbow | Source |
|---|---|---|---|
| Calibration points | 457 counts = 45°, 642 = 90° | 685 = 0°, 753 = −45° | measured 22 Nov |
| Resolution | 4.11 counts/deg | 1.51 counts/deg | derived |
| K_p (PWM/count) | 6.0 | 3.0 | firmware |
| K_d (PWM per count/ms) | 1.5 | 0.9 | firmware |
| K_i | 0 (none) | 0 (none) | firmware |
| minPWM (dead-zone offset) / maxPWM | 200 / 255 | 180 / 255 | firmware |
## 3. Controller Design

The control law implemented in `controlarMotorEstricto()` is

$$u_k = K_p\,e_k + K_d\,\frac{e_k-e_{k-1}}{\Delta t_{ms}},\qquad \text{PWM}_k=\min\left(\text{minPWM}+\left|\lfloor u_k\rfloor\right|,\ \text{maxPWM}\right),\quad \text{dir}=\operatorname{sign}(u_k)$$

Three engineering features surround this PD law:

1. **Dead-zone compensation (minPWM).** The firmware adds an offset to the magnitude of the PD output to help overcome static friction. The PWM command is capped at 255.
2. **Reference governor (AUTO mode).** The set-point seen by the PD is limited to 12 counts ahead of the measured position, and to 1 count inside the last 40 counts (`AUTO_ADELANTO`, `AUTO_FRENA`). In addition, the motor is pulsed 60 ms on / 60 ms off to halve the average speed of IK and playback moves.
3. **One-shot stop band.** Each motor is switched off for good when |e| ≤ 4 counts or when it passes the goal. It is not re-armed until the next target. The self-locking gearbox then holds the pose.

Some properties of the implementation matter for the analysis:

- the derivative is computed per **millisecond**, on the error (not on the measurement), and is reset at every new target;
- u = 0 drives the motor in the negative direction at minPWM, so a continuously running loop can never sit still at e = 0;
- the loop period is not fixed. It is set by the pot averaging, a `delay(5)` and the serial output, and is estimated at ≈12 ms.

## 4. PID/PD Tuning Methodology

**What was actually done (evidence in the project files).** The gains K_p = 6, K_d = 1.5 (shoulder) and K_p = 2, K_d = 0.9 (elbow) were inherited from the previous year's sketch of the same course (`todo_junto_final.ino`, PD per motor). They were then adjusted **manually and heuristically** on the robot, as the comments in the firmware history show:

- the shoulder minPWM was raised from 150 ("with 150 it did not move") to 200;
- the elbow minPWM was raised from 120 to 180, because with a maximum of 180 the elbow did not move;
- the elbow K_p was raised from 2 to 3;
- the stop band and the reference governor were added after the arm "buzzed" at minPWM around the target and "went crazy" in AUTO.

No Ziegler–Nichols, Cohen–Coon or CHR experiment was performed, and none is claimed.

**Applicability of the empirical methods of the course (Empirical PID Tuning, §3 and §10).**

- *Reaction-curve methods (ZN open loop, Cohen–Coon, CHR)* need a self-regulating FOPDT response. A position loop is integrating: a PWM step makes the angle ramp without a final value, so K, θ and τ cannot be read. They would apply to an inner speed loop, but the arm has no speed sensor and differentiating a 10-bit pot is too noisy. They are therefore **not applicable** without adding a cascade structure.
- Closed-loop Ziegler–Nichols tuning was ruled out because saturation and the PWM offset complicate the measurement of the ultimate gain.

**Comparison protocol.** Use the following conditions for each configuration.

- verify the starting pose and apply the same step to each configuration of a joint;
- in the experiment, the same sketch (`ensayo_pid.ino`, fixed 10 ms loop), the same command sequence and an automatic return to the start pose before each test.

The measured indicators are

- rise time, 10–90 %;
- settling time, ±5 % band;
- overshoot;
- steady-state error, the mean over the last 0.5 s;
- maximum |e| after reaching 90 % of the step;
- RMSE and IAE;
- control effort, as mean |PWM| and RMS PWM;
- the number of motor direction reversals, a chattering indicator.

## 5. Controller limitations
1. A four-count tolerance corresponds to ±1° at the shoulder and ±2.6° at the elbow.
2. The braking zone is defined in counts (40), which is 10° at the shoulder but 26° at the elbow, so elbow moves are slow.
3. The loop period is variable.

**Proposed improvement, `brazo_repo_pid.ino` [to be validated].** The proposal keeps the same structure and adds two changes:

- an integral term in AUTO only, I += e·Δt with Δt capped at 20 ms, clamped so that |K_i·I| ≤ 50 PWM, and reset at each target and on arrival. With K_i = 40 it acts as a **stall breaker**: when the joint stops short, the PWM rises until it breaks away again;
- a per-joint tolerance of 3 counts (shoulder, 0.7°) and 2 counts (elbow, 1.3°).

## 6. Experimental validation

The experiments are run with `pid/python/registrar_pid.py` (PySerial). Each sample logs the time, the set-point, the measured position, the controller output and the PWM, as requested in Close Loop PID, slide 9.

| Id | Sketch | What it gives | Command |
|---|---|---|---|
| E1 | `ensayo_pid.ino` | open-loop PWM steps → dead zone, v_max, τ | `registrar_pid.py identificar --joint shoulder` |
| E2 | `ensayo_pid.ino` (100 Hz, fixed T_s) | step responses for the selected gains | `registrar_pid.py ensayo --joint shoulder --plan all` |
| E3 | `brazo_repo.ino`, unmodified (20 Hz telemetry) | the deployed controller: desired vs actual, error, PWM on a multi-point sequence | `registrar_pid.py final --joint shoulder` |
| E4 | `brazo_repo.ino` and `brazo_repo_pid.ino` | E3 repeated holding a cube: robustness to payload | same as E3, cube in the gripper |

Both shoulder logs start near 116° despite a nominal starting angle of 60°. Verify the initial pose before comparing configurations.

## 7. Measurement limitations

- The potentiometers limit the precision: 0.24°/count at the shoulder and 0.66°/count at the elbow, plus noise, which also explains why a larger K_d increases chattering.
- The telemetry of the deployed sketch is only 20 Hz, enough for 1–3 s moves but coarse for the rise time. The test sketch logs at 100 Hz.
