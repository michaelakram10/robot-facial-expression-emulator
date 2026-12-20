function status = face_hw(action, varargin)
%FACE_HW  Serial link from the Simulink twin to the Arduino Uno + PCA9685.
%
%   face_hw('open')               model StartFcn: open the port (waits for the Uno reset)
%   st = face_hw('send',deg,t,en) every model step: deg = 10 servo angles (deg from
%                                 centre, physical channel order), t = sim time, en = 0/1
%   face_hw('close')              model StopFcn: centre every servo, close the port
%   face_hw('status')             1 = hardware connected, 0 = twin only
%
% Port choice: environment variable FACE_COM, else face_config().HW.COM.
%   "auto"  the only free COM port (or the last one if several)
%   "COM5"  that port
%   "none"  twin only, nothing is sent
%   "mock"  no hardware, every frame is written to hw_mock_log.txt (tests)
%
% Protocol, chosen from the firmware's <P> reply:
%   FW2  <A,d0,...,d9>  one frame per step, tenths of a degree (robot_head_controller.ino)
%   FW1  <M,ch,deg>     older firmware: changed channels only, whole degrees

persistent sp cfg mode proto lastDeg lastT lastFull logFid warned
status = 0;
if isempty(mode), mode = "none"; end

switch lower(action)
    case 'open'
        [sp, mode, logFid] = closePort(sp, logFid);
        cfg = face_config();
        com = string(getenv('FACE_COM'));
        if strlength(com) == 0, com = string(cfg.HW.COM); end
        lastDeg = nan(1,10); lastT = -inf; lastFull = -inf; warned = false; proto = "FW2";
        if strcmpi(com, "mock")
            mode = "mock";
            logFid = fopen(fullfile(fileparts(mfilename('fullpath')),'hw_mock_log.txt'),'w');
            fprintf('[face_hw] MOCK mode: frames go to hw_mock_log.txt\n');
            status = 1; return;
        end
        if strcmpi(com, "auto")
            ports = serialportlist("available");
            if isempty(ports)
                fprintf('[face_hw] No COM port found: twin only (connect the Uno and restart).\n');
                mode = "none"; return;
            end
            com = ports(end);
        end
        if strcmpi(com, "none")
            fprintf('[face_hw] Hardware disabled: twin only.\n');
            mode = "none"; return;
        end
        try
            sp = serialport(com, cfg.HW.BAUD, "Timeout", 0.2);
            fprintf('[face_hw] Opened %s @ %d. Waiting %.1f s for the Uno to boot...\n', ...
                com, cfg.HW.BAUD, cfg.HW.RESET_WAIT);
            pause(cfg.HW.RESET_WAIT);
            flush(sp);
            write(sp, sprintf('<P>\n'), "char");
            pause(0.4);
            reply = '';
            if sp.NumBytesAvailable > 0, reply = read(sp, sp.NumBytesAvailable, "char"); end
            if contains(reply, 'FW2')
                proto = "FW2";
            else
                proto = "FW1";
                fprintf(2, ['[face_hw] Old firmware (no FW2): using <M,ch,deg>. Upload ' ...
                    'firmware/robot_head_controller for the fast, smooth link.\n']);
            end
            write(sp, sprintf('<V,%d>\n', cfg.FW.STEP_US), "char");   % same speed limit as the twin
            mode = "serial";
            status = 1;
            fprintf('[face_hw] Head connected (%s protocol, %d frames/s).\n', proto, cfg.HW.RATE_HZ);
        catch ME
            fprintf(2,'[face_hw] Could not open %s: %s\n  -> twin only.\n', com, ME.message);
            sp = []; mode = "none";
        end

    case 'send'
        if mode == "none", return; end
        status = 1;
        deg = double(varargin{1}(:).');
        t   = double(varargin{2});
        en  = double(varargin{3}) > 0.5;
        if ~en || t - lastT < 1/cfg.HW.RATE_HZ - 1e-6, return; end
        lastT = t;
        full = (t - lastFull) >= cfg.HW.REFRESH_S;
        if proto == "FW2"
            d10 = round(deg*10);
            if ~full && isequal(d10, lastDeg), return; end
            s = ['<A' sprintf(',%d', d10) '>'];
            lastDeg = d10;
        else
            d = round(deg);
            ch = find(full | d ~= lastDeg);
            if isempty(ch), return; end
            s = sprintf('<M,%d,%d>', [ch-1; d(ch)]);
            lastDeg = d;
        end
        if full, lastFull = t; end
        [mode, warned] = writeFrame(sp, mode, warned, [s newline]);
        if mode == "mock", fprintf(logFid, '%.3f %s\n', t, s); end

    case 'close'
        if mode == "serial"
            if proto == "FW2"
                home = ['<A' repmat(',0',1,10) '>' newline];
            else
                home = [sprintf('<M,%d,0>', 0:9) newline];
            end
            [mode, warned] = writeFrame(sp, mode, warned, home); %#ok<ASGLU>
            pause(0.3);
        end
        [sp, mode, logFid] = closePort(sp, logFid);

    case 'status'
        status = double(mode ~= "none");

    otherwise
        error('face_hw: unknown action %s', action);
end
end

function [mode, warned] = writeFrame(sp, mode, warned, s)
if mode ~= "serial", return; end
try
    write(sp, s, "char");
    if sp.NumBytesAvailable > 256                     % drain replies (READY, prints)
        read(sp, sp.NumBytesAvailable, "char");
    end
catch ME
    if ~warned
        fprintf(2,'[face_hw] Serial write failed (%s): twin only.\n', ME.message);
        warned = true;
    end
    mode = "none";
end
end

function [sp, mode, logFid] = closePort(sp, logFid) %#ok<INUSL>
if ~isempty(logFid) && logFid > 0, fclose(logFid); end
logFid = [];
sp = [];                                              % clearing the object closes the port
mode = "none";
end
