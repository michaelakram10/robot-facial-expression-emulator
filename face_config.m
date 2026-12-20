function C = face_config()
%FACE_CONFIG  One place for every number shared by the Simulink twin and the hardware.
%
% Logical channels (UDP from vision_tracker.py, 1-based here):
%   1 R-Brow  2 L-Brow  3 Jaw  4 EyePan  5 EyeTilt  6 R-Lid  7 L-Lid  8 Lip  9 NeckPan  10 NeckTilt
% Neutral is 180 (ch 1-9) / 90 (ch 10). A positive offset from neutral means:
%   brows raise, jaw opens, eyes look up (tilt), lids close, lip smiles,
%   neck pan turns toward the robot's right (mirrors you), neck tilt nods down.
%
% After editing this file run  build_face_model  again (the values are compiled
% into the model's MATLAB Function blocks).

%% ---- logical channels ---------------------------------------------------
C.NEUTRAL = [180*ones(1,9) 90];
C.CH_MAX  = [360*ones(1,9) 180];
C.PRESETS = [ ...                       % 0 neutral 1 happy 2 surprised 3 angry 4 sad
    180 180 180 180 180 180 180 180 180 90;
    190 190 195 180 180 190 190 220 180 90;
    230 230 240 180 180 150 150 180 180 90;
    130 130 190 180 180 190 190 165 180 90;
    160 160 188 180 165 205 205 150 180 90];
C.FC      = [15 15 15 15 15 18 18 15 12 12];  % Hz: only smooths 30 fps packets to 50 Hz (tracker already filters)
C.TIMEOUT = 1.0;                        % s without packets -> neutral
C.LOCKED  = [];                         % logical channels held at neutral, e.g. [10]

%% ---- hardware: Arduino Uno + PCA9685, robot_head_controller.ino ----------
% FW2 firmware: one frame <A,d0..d9> per step, tenths of a degree from the calibrated
% centre in EEPROM. Older firmware gets <M,ch,deg> commands (detected automatically).
% These are the values that were tuned on the real head in facial_digital_twin.m.
C.HW.SIGN       = [-1.5 1.5 -1 1 1 -1 1 1.6 -1 1];
C.HW.POS_SCALE  = [1 1 2.5 1.2 1.2 2 2 2.0 0.7 0.7];
C.HW.MAX_DEG    = [45 45 75 45 45 80 80 65 45 45];
C.HW.LID_NEG    = 1.6;                  % eyelid logical offset gain when the offset is < 0 (opening wide)
C.HW.LID_POS    = 0.5;                  % ... and when it is > 0 (closing)
C.HW.SWAP_NECK  = true;                 % pan/tilt servos are on each other's channels
C.HW.NECK_PAN_DIR  = -1;
C.HW.NECK_TILT_DIR = -1;

C.HW.COM        = "auto";               % "auto", "COM5", "none" (twin only), "mock" (log file)
C.HW.BAUD       = 115200;
C.HW.RATE_HZ    = 50;                   % frames per second (one per model step)
C.HW.REFRESH_S  = 0.5;                  % resend every channel at least this often
C.HW.RESET_WAIT = 2.5;                  % s, the Uno reboots when the port opens

% Firmware motion model (same numbers as robot_head_controller.ino), per
% PHYSICAL channel, so the twin moves exactly like the servos do.
C.FW.US_PER_DEG = 11.1;
C.FW.TICK       = 0.020;                % s, 50 Hz servo frame
C.FW.STEP_US    = 100;                  % max pulse change per tick (<V,step>), 450 deg/s
C.FW.RESPONSE   = [90 90 80 100 100 110 110 80 60 60];   % rad/s (FW2 firmware)
C.FW.LIMIT_US   = 700;                  % default lo/hi = centre -/+ 700 us

%% ---- digital twin (CAD model from cad/fully-assembled-head.step) ---------
% Joint angle (deg) = servo angle (deg, semantic sign) * GAIN, clamped to LIM.
% DIR turns the semantic direction into the joint's rotation sense in the CAD frame.
%           RBr  LBr  Jaw  EPan ETlt RLid LLid Lip  NPan NTlt
C.TW.GAIN = [1    1    1    1    1    1    1    1    1    1  ];   % all servos drive their part 1:1
C.TW.DIR  = [-1  -1    1    1   -1    1    1   -1   -1    1  ];
% Brows stop 8 deg below neutral: from about 10 deg the CAD brow cuts into the eyelid.
C.TW.LIM  = [ -8 35;  -8 35;-3 32; -30 30; -25 25; -35 60; -35 60; -25 25; -45 45; -30 30];
end
