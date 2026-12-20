function [raw, emo, valid, ageMs] = face_udp(action, port)
%FACE_UDP  Newest-packet UDP receiver for the Simulink twin (no queue, no lag build-up).
%
%   face_udp('open', 5005)                 model StartFcn
%   [raw, emo, valid, ageMs] = face_udp('read')   every model step
%   face_udp('close')                      model StopFcn
%
% Every step all waiting datagrams are read and only the NEWEST one is used, so
% if MATLAB ever stalls (GUI, Mechanics Explorer) no backlog of old packets builds
% up. ageMs = now - the tracker's send time (field 2), i.e. the vision->model delay.
% Packet: seq,t_epoch_s,a0..a9,emotion  (vision_tracker.py)

% Phone mode (environment FACE_PHONE=1, set by run_project -NoTracker): the built
% app measures the head pose on the sideways camera image, so its neck pan carries
% the up/down motion and its neck tilt the left/right one. They are swapped back
% here. Remove this once the app is fixed and rebuilt.
PHONE_PAN_SIGN  = 1;    % set to -1 if the twin turns the wrong way left/right
PHONE_TILT_SIGN = 1;    % set to -1 if the twin nods the wrong way up/down

persistent u phone ctl estop st
raw =[180*ones(9,1); 90]; emo = 0; valid = 0; ageMs = -1;
switch lower(action)
    case 'open'
        u = [];
        if nargin < 2, port = 5005; end
        phone = strcmp(getenv('FACE_PHONE'), '1');
        u = udpport("datagram", "IPV4", "LocalPort", port);
        fprintf('[face_udp] Listening on UDP %d\n', port);
        ctl = []; estop = false;
        st = struct('n', 0, 'gap', 0, 'last', [], 'sent', tic, 'shown', tic, 'shownN', 0);
        if phone                                  % phone_bridge.py on this PC
            ctl = udpport("datagram", "IPV4", "LocalHost", "127.0.0.1", "LocalPort", 5008);
        end
    case 'read'
        if isempty(u), return; end
        if phone
            if ctl.NumDatagramsAvailable > 0      % E-STOP button of the app
                m = read(ctl, ctl.NumDatagramsAvailable, "uint8");
                estop = strcmp(strtrim(char(m(end).Data)), 'ESTOP 1');
            end
            if toc(st.sent) >= 1                  % packet rate + Uno state for the app
                write(ctl, uint8(sprintf('STAT %.1f %d', st.n/toc(st.sent), face_hw('status'))), ...
                    "uint8", "127.0.0.1", 5009);
                st.shownN = st.shownN + st.n; st.n = 0; st.sent = tic;
            end
            if toc(st.shown) >= 5
                if st.shownN > 0
                    fprintf('[phone link] %.0f packets/s, longest gap %.0f ms\n', ...
                        st.shownN/toc(st.shown), 1000*st.gap);
                end
                st.shownN = 0; st.gap = 0; st.shown = tic;
            end
            if estop, valid = 1; end              % hold neutral
        end
        if u.NumDatagramsAvailable == 0, return; end
        d = read(u, u.NumDatagramsAvailable, "uint8");
        if phone
            st.n = st.n + numel(d);
            if ~isempty(st.last), st.gap = max(st.gap, toc(st.last)); end
            st.last = tic;
        end
        if estop, return; end
        v = sscanf(char(d(end).Data), '%f,');
        if numel(v) ~= 13 || any(~isfinite(v)), return; end
        raw = v(3:12); emo = v(13); valid = 1;
        if phone
            % undo the app's gains (yaw 1.2, pitch 1.5) and apply them to the right axis
            pan  = raw(9) - 180;  tilt = raw(10) - 90;
            raw(9)  = 180 + max(-45, min(45, PHONE_PAN_SIGN  *  1.2/1.5 * tilt));
            raw(10) =  90 + max(-40, min(40, PHONE_TILT_SIGN * -1.5/1.2 * pan));
        end
        ageMs = 1000 * (posixtime(datetime('now','TimeZone','UTC')) - v(2));
    case 'close'
        u = []; ctl = [];                             % clearing the object frees the port
end
end
