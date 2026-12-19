# CNC_ARM

Control the robotic arm with an Arduino and a Python dashboard. The dashboard displays measured shoulder and elbow angles, commanded base and gripper servo angles, and the connection status.

**Before moving the arm**, check the wiring, calibration, and available clearance. The main firmware sets `USAR_LIMITES` to `false`, so the configured shoulder and elbow travel limits are disabled.

## Getting started

1. Open [brazo_repo.ino](brazo_repo/brazo_repo.ino) in the Arduino IDE with the Servo library installed. Select the board and serial port, upload the sketch, and close the Serial Monitor.
2. From the repository root, use Python 3.12 to install the dependencies and launch the dashboard.

   ```sh
   python -m pip install -r pc/requirements.txt
   python pc/run_gui.py
   ```

3. Select the Arduino serial port and click **Connect**. The dashboard communicates at 115200 baud. Press **R** to refresh the port list. Check the sensor readings before sending movement commands.

## Project structure

- [brazo_repo/](brazo_repo/) contains the main Arduino firmware.
- [pc/](pc/) contains the dashboard launcher and dependency list. Keep the [pc/brazo/](pc/brazo/) folder alongside `run_gui.py`. It includes the controls, serial communication, visualization, kinematics, path planning, and motion sequences.
- [pid/](pid/README.md) contains the test firmware, experimental logs, MATLAB analysis scripts, and documentation. To use the optional scripts in [pc_extras](pid/pc_extras/), copy them alongside `pc/run_gui.py`.

## Optional diagnostics

Uploading a diagnostic sketch replaces the program on the board. Upload the main firmware again before using the dashboard.

- [buscar_pinza/](buscar_pinza/) lets you check the angles at which the gripper opens and closes.
- [prueba_servos/](prueba_servos/) automatically moves the base and gripper servos at startup.
- [prueba_shoulder/](prueba_shoulder/) drives the motor at full power in 300 ms pulses without PID control or travel limits. The active code uses D5, D6, D7, and A1, although the original comments refer to the elbow. Verify the pin assignments before running this test.
