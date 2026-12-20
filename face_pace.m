function face_pace(cmd, dt)
% face_pace  Real-time pacing for FaceDigitalTwin that never catches up.
%   face_pace('reset')     at simulation start (StartFcn)
%   face_pace('wait', dt)  once per step, before the UDP read
%
% Simulink's own pacing runs faster than real time after a hiccup to catch up.
% Mechanics Explorer replays frames at 1x and never skips, so every catch-up
% burst stayed in its queue as permanent display delay (measured: ~1 s).
% Here a late step just starts a new schedule: frames never arrive in bursts,
% and the twin on screen stays in step with the head.

persistent t0 nextT
switch cmd
    case 'reset'
        t0 = tic; nextT = [];
    case 'wait'
        if isempty(t0), t0 = tic; end
        now = toc(t0);
        if isempty(nextT) || now > nextT + dt      % late: no catch-up
            nextT = now + dt;
            return
        end
        r = nextT - now;
        if r > 0.003, pause(r - 0.002); end        % coarse sleep (lets the GUI run)
        while toc(t0) < nextT, end                 % last ~2 ms: precise
        nextT = nextT + dt;
end
end
