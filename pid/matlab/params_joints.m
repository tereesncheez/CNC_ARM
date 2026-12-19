function J = params_joints()
%PARAMS_JOINTS  Calibration and controller settings for the shoulder and the elbow of the arm.
%
%   J = params_joints() returns a 1x2 struct array (1 = shoulder, 2 = elbow).
%
%   Every value carries a SOURCE tag:
%     [FIRMWARE] copied from brazo_repo.ino (the sketch that runs on the robot)
%     [MEASURED] measured by the team on the real arm (2-point pot calibration)
%
%   Units used everywhere in the controller: pot counts (10-bit ADC, 0..1023),
%   PWM duty in analogWrite units (0..255), time in seconds unless noted.
%   The firmware derivative is computed per MILLISECOND (dt in ms): Kd is kept
%   in those units so that the numbers match the .ino file.

% ---------------------------------------------------------------- shoulder
J(1).name      = 'Shoulder';
J(1).raw_a     = 457;  J(1).deg_a = 45;    % [MEASURED] 22 Nov: 45 deg = 457 counts
J(1).raw_b     = 642;  J(1).deg_b = 90;    % [MEASURED] 22 Nov: 90 deg = 642 counts
J(1).Kp        = 6.0;                       % [FIRMWARE] kp2
J(1).Ki        = 0.0;                       % [FIRMWARE] no integral term in brazo_repo.ino
J(1).Kd        = 1.5;                       % [FIRMWARE] kd2 (PWM per count/ms)
J(1).minPWM    = 200;                       % [FIRMWARE] minPWM2 (dead-zone compensation)
J(1).maxPWM    = 255;                       % [FIRMWARE] maxPWM2

% ------------------------------------------------------------------- elbow
J(2).name      = 'Elbow';
J(2).raw_a     = 685;  J(2).deg_a = 0;     % [MEASURED] 22 Nov: forearm horizontal = 685
J(2).raw_b     = 753;  J(2).deg_b = -45;   % [MEASURED] 22 Nov: 45 deg down = 753 (pot via 26/44 gears, reversed)
J(2).Kp        = 3.0;                       % [FIRMWARE] kp3
J(2).Ki        = 0.0;                       % [FIRMWARE]
J(2).Kd        = 0.9;                       % [FIRMWARE] kd3
J(2).minPWM    = 180;                       % [FIRMWARE] minPWM3
J(2).maxPWM    = 255;                       % [FIRMWARE] maxPWM3

% derived quantities
for i = 1:2
    J(i).cpd = abs(J(i).raw_b - J(i).raw_a) / abs(J(i).deg_b - J(i).deg_a); % counts per degree
end
end
