%% FaceDigitalTwin v4 - MATLAB R2024a
% CAD digital twin of the animatronic head (cad/fully-assembled-head.step) that
% drives the real Arduino Uno + PCA9685 from the SAME signal it animates.
%
%   vision_tracker.py --UDP 5005--> UdpIn (newest packet, face_udp.m) -> Condition (filter, presets, e-stop)
%       -> HwMap (servo degrees, exactly what the board receives)
%            |-> HwTx  -> face_hw.m -> USB serial <M,ch,deg> -> robot_head_controller.ino
%            '-> ServoModel (copy of the firmware's 50 Hz follower) -> TwinMap
%                 -> 21 revolute joints on the CAD bodies (Mechanics Explorer)
%
% Because the twin is fed by the servo angles sent to the board and moves through
% the firmware's own motion model, the screen and the head move together.
%
% Run:   build_face_model          (rebuild after editing face_config.m)
% Needs: Simscape Multibody, DSP System Toolbox (UDP), Instrument Control (serialport)
%        cad/bodies/*.stl (py -3.12 cad/build_bodies.py)

clear; clc;
mdl  = 'FaceDigitalTwin';
proj = fileparts(mfilename('fullpath'));
cd(proj);
C = face_config();

bodiesDir = fullfile(proj,'cad','bodies');
if ~isfile(fullfile(bodiesDir,'bodies.json'))
    error('cad/bodies is missing. Run: py -3.12 cad/build_bodies.py');
end
VIS = jsondecode(fileread(fullfile(bodiesDir,'bodies.json')));
VIS = makeLiteMeshes(VIS, bodiesDir);
addpath(bodiesDir);

if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'],'file'), delete([mdl '.slx']); end
new_system(mdl);

DT = C.FW.TICK;                                   % 50 Hz, one firmware servo frame
set_param(mdl, 'SolverType','Fixed-step', 'Solver','ode3', 'FixedStep',num2str(DT), ...
    'StartTime','0', 'StopTime','inf', 'EnablePacing','on', 'PacingRate','1');  % + face_pace.m: no catch-up
set_param(mdl, 'PreLoadFcn', ...
    'addpath(fullfile(fileparts(which(''FaceDigitalTwin'')),''cad'',''bodies''));');
set_param(mdl, 'InitFcn', ...
    'addpath(fullfile(fileparts(which(''FaceDigitalTwin'')),''cad'',''bodies''));');
set_param(mdl, 'StartFcn', 'face_pace(''reset''); face_udp(''open'',5005); face_hw(''open'');');
set_param(mdl, 'StopFcn',  'face_hw(''close''); face_udp(''close'');');

%% =========================================================
% MATLAB FUNCTION CODE (values compiled in from face_config.m)
% ==========================================================
m2s = @(v) mat2str(v, 6);

codeUdp = strjoin({ ...
'function [raw, emo, valid, ageMs] = udp_in(t)'
'% Newest UDP packet from vision_tracker.py (face_udp.m drains the socket).'
'coder.extrinsic(''face_udp'', ''face_pace'');'
'raw = [180*ones(9,1); 90]; emo = 0; valid = 0; ageMs = -1;'
['face_pace(''wait'', ' num2str(DT) ');   % real time, no catch-up bursts']
'[raw, emo, valid, ageMs] = face_udp(''read'');'
'end'}, newline);

codeCond = strjoin({ ...
'function [cmd, emoOut] = condition(raw, emoIn, valid, preset, estop, t)'
'%#codegen'
'% Logical targets -> first-order smoothing. Presets 0..4 override UDP,'
'% e-stop and a 1 s packet timeout return to neutral.'
['NEUTRAL = ' m2s(C.NEUTRAL(:)) ';']
['CH_MAX = ' m2s(C.CH_MAX(:)) ';']
['PRESETS = ' m2s(C.PRESETS) ';']
['FC = ' m2s(C.FC(:)) ';']
['TIMEOUT = ' m2s(C.TIMEOUT) ';']
['LOCKED = ' m2s(double(ismember(1:10, C.LOCKED)).') ' > 0;']
'persistent filt lastPkt tPrev held heldEmo'
'if isempty(filt)'
'    filt = NEUTRAL; lastPkt = -inf; tPrev = t; held = NEUTRAL; heldEmo = 0;'
'end'
'dt = max(t-tPrev,1e-3);'
'tPrev = t;'
'if valid'
'    held = min(max(raw(:), zeros(10,1)), CH_MAX);'
'    heldEmo = emoIn;'
'    lastPkt = t;'
'end'
'emoOut = 0;'
'if estop > 0.5'
'    target = NEUTRAL;'
'elseif preset >= 0'
'    idx = min(max(round(preset),0),4)+1;'
'    target = PRESETS(idx,:).'';'
'    emoOut = round(preset);'
'elseif (t-lastPkt) < TIMEOUT'
'    target = held;'
'    emoOut = heldEmo;'
'else'
'    target = NEUTRAL;'
'end'
'target(LOCKED) = NEUTRAL(LOCKED);'
'alpha = 1 - exp(-2*pi*FC*dt);'
'filt = filt + alpha .* (target - filt);'
'cmd = min(max(filt, zeros(10,1)), CH_MAX);'
'end'}, newline);

codeHwMap = strjoin({ ...
'function deg = hw_map(cmd)'
'%#codegen'
'% Logical channels -> servo degrees from centre, PHYSICAL channel order.'
'% Same mapping as facial_digital_twin.m build_commands (tuned on the head).'
['NEUTRAL = ' m2s(C.NEUTRAL(:)) ';']
['SIGN = ' m2s(C.HW.SIGN(:)) ';']
['POS_SCALE = ' m2s(C.HW.POS_SCALE(:)) ';']
['MAX_DEG = ' m2s(C.HW.MAX_DEG(:)) ';']
'off = cmd(:) - NEUTRAL;'
'for i = 6:7'
['    if off(i) < 0, off(i) = off(i)*' m2s(C.HW.LID_NEG) '; else, off(i) = off(i)*' m2s(C.HW.LID_POS) '; end']
'end'
['off(9) = off(9)*' m2s(C.HW.NECK_PAN_DIR) ';']
['off(10) = off(10)*' m2s(C.HW.NECK_TILT_DIR) ';']
'deg = min(max(round(off .* SIGN .* POS_SCALE * 10) / 10, -MAX_DEG), MAX_DEG);   % 0.1 deg'
iff(C.HW.SWAP_NECK, 'tmp = deg(9); deg(9) = deg(10); deg(10) = tmp;', '')
'end'}, newline);

codeHwTx = strjoin({ ...
'function hw = hw_tx(deg, t, enable)'
'% Sends the servo degrees to the Uno through face_hw.m (interpreted MATLAB).'
'coder.extrinsic(''face_hw'');'
'hw = 0;'
'hw = face_hw(''send'', deg, t, enable);'
'end'}, newline);

codeServo = strjoin({ ...
'function sdeg = servo_model(deg)'
'%#codegen'
'% robot_head_controller.ino stepChannel(): critically damped follower with a'
'% speed limit, 50 Hz. Output = servo horn angle (deg from centre) per channel.'
['US = ' m2s(C.FW.US_PER_DEG) '; DT = ' m2s(C.FW.TICK) '; STEP = ' m2s(C.FW.STEP_US) ';']
['W = ' m2s(C.FW.RESPONSE(:)) '; LIM = ' m2s(C.FW.LIMIT_US) ';']
'persistent cur vel'
'if isempty(cur), cur = zeros(10,1); vel = zeros(10,1); end'
'tgt = fix(deg(:)*US);'
'tgt = min(max(tgt, -LIM), LIM);'
'for i = 1:10'
'    w = W(i); dec = exp(-w*DT);'
'    y = cur(i) - tgt(i);'
'    tmp = (vel(i) + w*y)*DT;'
'    nxt = tgt(i) + (y + tmp)*dec;'
'    vel(i) = (vel(i) - w*tmp)*dec;'
'    mv = nxt - cur(i);'
'    if abs(mv) > STEP'
'        mv = sign(mv)*STEP; vel(i) = mv/DT;'
'    end'
'    cur(i) = cur(i) + mv;'
'    if abs(cur(i)-tgt(i)) < 0.5 && abs(vel(i)) < 10'
'        cur(i) = tgt(i); vel(i) = 0;'
'    end'
'end'
'sdeg = cur/US;'
'end'}, newline);

hwSign = sign(C.HW.SIGN) .* [ones(1,8) C.HW.NECK_PAN_DIR C.HW.NECK_TILT_DIR];
codeTwin = strjoin({ ...
'function q = twin_map(sdeg)'
'%#codegen'
'% Servo horn angles (physical order) -> 21 CAD joint angles (rad).'
'L = sdeg(:);'
iff(C.HW.SWAP_NECK, 'tmp = L(9); L(9) = L(10); L(10) = tmp;', '')
['HWSIGN = ' m2s(hwSign(:)) ';']
['GAIN = ' m2s(C.TW.GAIN(:)) ';']
['DIR = ' m2s(C.TW.DIR(:)) ';']
['LO = ' m2s(C.TW.LIM(:,1)) '; HI = ' m2s(C.TW.LIM(:,2)) ';']
'sem = min(max(L .* HWSIGN .* GAIN, LO), HI);   % + = raise/open/up/close/smile'
'a = sem .* DIR * pi/180;'
'q = zeros(21,1);'
'q(1) = a(9);  q(2) = a(10); q(3) = a(3);           % neck pan, neck tilt, jaw'
'q(4) = a(4);  q(5) = a(5);  q(6) = a(4); q(7) = a(5); % eye R pan/tilt, eye L pan/tilt'
'q(8) = a(6);  q(9) = a(7);                          % lids R, L'
'q(10) = a(1); q(11) = -a(1); q(12) = a(1);          % R brow parallelogram'
'q(13) = a(2); q(14) = -a(2); q(15) = a(2);          % L brow parallelogram'
'q(16) = a(8); q(17) = -a(8); q(18) = a(8);          % R mouth corner (gripper)'
'q(19) = -a(8); q(20) = a(8); q(21) = -a(8);         % L mouth corner (mirrored gear)'
'end'}, newline);

%% =========================================================
% SIGNAL SIDE
% ==========================================================
add_mf(mdl,'UdpIn',      [200  40 330 130], codeUdp);
add_mf(mdl,'Condition',  [420  40 580 190], codeCond);
add_mf(mdl,'HwMap',      [660  40 780 100], codeHwMap);
add_mf(mdl,'HwTx',       [880 160 1000 220], codeHwTx);
add_mf(mdl,'ServoModel', [880  40 1000 100], codeServo);
add_mf(mdl,'TwinMap',    [1080 40 1200 100], codeTwin);

add_block('simulink/Sources/Digital Clock',[mdl '/Clock'],'SampleTime',num2str(DT),'Position',[60 60 110 90]);
add_block('simulink/Sources/Constant',[mdl '/Preset'],'Value','-1','Position',[200 210 300 240]);
add_block('simulink/Sources/Constant',[mdl '/EStop'],'Value','0','Position',[200 260 300 290]);
add_block('simulink/Sources/Constant',[mdl '/HW Enable'],'Value','1','Position',[660 200 760 230]);

add_line(mdl,'Clock/1','UdpIn/1','autorouting','on');
add_line(mdl,'UdpIn/1','Condition/1','autorouting','on');
add_line(mdl,'UdpIn/2','Condition/2','autorouting','on');
add_line(mdl,'UdpIn/3','Condition/3','autorouting','on');
add_line(mdl,'Preset/1','Condition/4','autorouting','on');
add_line(mdl,'EStop/1','Condition/5','autorouting','on');
add_line(mdl,'Clock/1','Condition/6','autorouting','on');
add_line(mdl,'Condition/1','HwMap/1','autorouting','on');
add_line(mdl,'HwMap/1','ServoModel/1','autorouting','on');
add_line(mdl,'HwMap/1','HwTx/1','autorouting','on');
add_line(mdl,'Clock/1','HwTx/2','autorouting','on');
add_line(mdl,'HW Enable/1','HwTx/3','autorouting','on');
add_line(mdl,'ServoModel/1','TwinMap/1','autorouting','on');

addDisp(mdl,'Display cmd',      'Condition/1', [420 330 530 370]);
addDisp(mdl,'Display emo',      'Condition/2', [420 390 530 430]);
addDisp(mdl,'Display valid',    'UdpIn/3',     [200 330 300 370]);
addDisp(mdl,'Packet age ms',    'UdpIn/4',     [200 270 300 310]);
addDisp(mdl,'Display servo deg','HwMap/1',     [660 330 770 370]);
addDisp(mdl,'Display HW link',  'HwTx/1',      [880 260 980 300]);
add_block('simulink/Sinks/Scope',[mdl '/Scope servo'],'Position',[1080 160 1120 200]);
add_line(mdl,'ServoModel/1','Scope servo/1','autorouting','on');

NJ = 21;
add_block('simulink/Signal Routing/Demux',[mdl '/Demux q'],'Outputs',num2str(NJ), ...
    'Position',[1280 40 1290 40+30*NJ]);
add_line(mdl,'TwinMap/1','Demux q/1','autorouting','on');

%% =========================================================
% SIMSCAPE MULTIBODY: CAD bodies + joints
% Assembly frame of the STEP file: mm, face toward -Y, +Z up, robot's right = -X.
% ==========================================================
G = struct('mdl',mdl,'x',1500,'y',40,'vis',VIS);

wf = place(mdl,'World Frame',{'sm_lib/Frames and Transforms/World Frame'},[1400 40 1440 80]);
mc = place(mdl,'Mech Config',{'sm_lib/Utilities/Mechanism Configuration'},[1400 120 1440 160]);
sc = place(mdl,'Solver Config',{'nesl_utility/Solver Configuration'},[1400 200 1440 240]);
connectPorts(mdl,wf,mc);
connectPorts(mdl,sc,wf);

% stand on the floor: its underside is at z = -142.6 mm
[asm, G] = tr(G, wf, 'Rt stand on floor', [0 0 142.6]);
G = visual(G, asm, 'stand');

J = {};
[J{1}, pan,  G] = revoluteAbout(G, asm,  'NeckPan',  [-0.3 23 0],    'Z');  G = visual(G, pan, 'neck_mid');
[J{2}, head, G] = revoluteAbout(G, pan,  'NeckTilt', [0 26 -53],     'X');
G = visual(G, head, 'head_frame'); G = visual(G, head, 'head_skin'); G = visual(G, head, 'upper_teeth');
[J{3}, jaw,  G] = revoluteAbout(G, head, 'Jaw',      [0 -50 -28],    'X');
G = visual(G, jaw, 'jaw_skin'); G = visual(G, jaw, 'lower_teeth');

eyeR = [-31 -97 30];  eyeL = [31 -97 30];
[J{4}, e, G]  = revoluteAbout(G, head, 'EyeR Pan',  eyeR, 'Z');
[J{5}, e, G]  = revoluteAbout(G, e,    'EyeR Tilt', eyeR, 'X');
G = visual(G, e, 'eye_r'); G = visual(G, e, 'pupil_r');
[J{6}, e, G]  = revoluteAbout(G, head, 'EyeL Pan',  eyeL, 'Z');
[J{7}, e, G]  = revoluteAbout(G, e,    'EyeL Tilt', eyeL, 'X');
G = visual(G, e, 'eye_l'); G = visual(G, e, 'pupil_l');
[J{8}, b, G]  = revoluteAbout(G, head, 'LidR', eyeR, 'X');  G = visual(G, b, 'lid_r');
[J{9}, b, G]  = revoluteAbout(G, head, 'LidL', eyeL, 'X');  G = visual(G, b, 'lid_l');

% Eyebrows: parallelogram (upper link on the servo, lower idler), brow keeps its angle
for s = 1:2
    if s == 1, sd = 'R'; x = -16.6; k = 10; else, sd = 'L'; x = 16.6; k = 13; end
    lc = lower(sd);
    [J{k},   c, G] = revoluteAbout(G, head, ['Brow' sd ' Crank'],   [x -55.6 78.6], 'X');
    G = visual(G, c, ['brow_' lc '_upper']);
    [J{k+1}, b, G] = revoluteAbout(G, c,    ['Brow' sd ' Coupler'], [x -95.6 78.6], 'X');
    G = visual(G, b, ['brow_' lc]);
    [J{k+2}, b, G] = revoluteAbout(G, head, ['Brow' sd ' Lower'],   [x -64.6 59.5], 'X');
    G = visual(G, b, ['brow_' lc '_lower']);
end

% Mouth corners: servo gripper, gear lever + parallel arm, corner keeps its angle
grip = struct('sd',{'R','L'},'gear',{[-10.5 -55 -4],[11 -55 -4]}, ...
    'tip',{[-38.5 -67.5 -4],[39.5 -66.5 -4]},'arm',{[-4.5 -75.5 -4],[4.5 -75.5 -4]},'k',{16,19});
for s = 1:2
    g = grip(s); lc = lower(g.sd);
    [J{g.k},   c, G] = revoluteAbout(G, head, ['Smile' g.sd ' Gear'],   g.gear, 'Z');
    G = visual(G, c, ['smile_' lc '_gear']);
    [J{g.k+1}, b, G] = revoluteAbout(G, c,    ['Smile' g.sd ' Corner'], g.tip,  'Z');
    G = visual(G, b, ['smile_' lc '_corner']);
    [J{g.k+2}, b, G] = revoluteAbout(G, head, ['Smile' g.sd ' Arm'],    g.arm,  'Z');
    G = visual(G, b, ['smile_' lc '_arm']);
end

%% ---- motion inputs: Demux -> PS converter -> joint q
for k = 1:NJ
    j = J{k};
    configureMotionJoint(j);
    pos = get_param(j,'Position');
    cv = place(mdl,sprintf('q%d',k),{'nesl_utility/Simulink-PS Converter'}, ...
        [pos(1)-10 pos(4)+15 pos(1)+30 pos(4)+40]);
    setFirst(cv,{'Unit'},'rad');
    setFirst(cv,{'FilteringAndDerivatives'},'filter');
    setFirst(cv,{'SimscapeFilterOrder'},'2');
    setFirst(cv,{'InputFilterTimeConstant'},num2str(DT/2));
    add_line(mdl,sprintf('Demux q/%d',k),sprintf('q%d/1',k),'autorouting','smart');
    connectMotionSignal(mdl,cv,j);
end

%% =========================================================
% SAVE AND UPDATE
% ==========================================================
set_param(mdl,'SimMechanicsOpenEditorOnUpdate','on');
try
    set_param(mdl,'SimulationCommand','update');
catch ME
    warning('Model update reported: %s', ME.message);
end
save_system(mdl);

fprintf('\n==============================================\n');
fprintf('FaceDigitalTwin v4 created (CAD twin, %d joints).\n', NJ);
fprintf('UDP 5005 in, hardware out via face_hw.m (COM = %s).\n', C.HW.COM);
fprintf('Offline test: set block Preset = 0..4.  E-stop: EStop = 1.\n');
fprintf('Hardware off: HW Enable = 0, or FACE_COM=none.\n');
fprintf('==============================================\n');

%% =========================================================
% HELPERS
% ==========================================================
% Display meshes: big bodies are simplified (reducepatch) so Mechanics Explorer
% animates smoothly. Small parts keep every triangle.
function VIS = makeLiteMeshes(VIS, dirName)
    MAXTRI = 5000;
    for k = 1:numel(VIS)
        VIS(k).viewFile = VIS(k).file;
        if VIS(k).triangles <= MAXTRI, continue; end
        lite = strrep(VIS(k).file, '.stl', '_lite.stl');
        src = fullfile(dirName, VIS(k).file); dst = fullfile(dirName, lite);
        if ~isfile(dst) || dir(dst).datenum < dir(src).datenum
            tr = stlread(src);
            [f, v] = reducepatch(tr.ConnectivityList, tr.Points, MAXTRI);
            stlwrite(triangulation(f, v), dst);
            fprintf('lite mesh %-14s %6d -> %5d triangles\n', VIS(k).visual, VIS(k).triangles, size(f,1));
        end
        VIS(k).viewFile = lite;
    end
end

function s = iff(c, a, b)
    if c, s = a; else, s = b; end
end

function h = place(mdl,name,candidates,pos)
    h = '';
    for k = 1:numel(candidates)
        try
            add_block(candidates{k}, [mdl '/' name], 'Position',pos);
            h = [mdl '/' name];
            return;
        catch
        end
    end
    warning('Could not create block: %s',name);
end

function ok = setFirst(b,cands,val)
    ok = false;
    if isempty(b), return; end
    names = fieldnames(get_param(b,'DialogParameters'));
    for k = 1:numel(cands)
        i = find(strcmpi(names,cands{k}),1);
        if ~isempty(i)
            set_param(b,names{i},val);
            ok = true;
            return;
        end
    end
    warning('None of {%s} exist on %s.', strjoin(cands,', '), b);
end

function add_mf(mdl,name,pos,code)
    blk = [mdl '/' name];
    add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
    rt = sfroot();
    ch = rt.find('-isa','Stateflow.EMChart','Path',blk);
    if isempty(ch), error('No chart for %s', blk); end
    ch.Script = code;
end

function addDisp(mdl,name,src,pos)
    add_block('simulink/Sinks/Display',[mdl '/' name],'Position',pos);
    add_line(mdl,src,[name '/1'],'autorouting','on');
end

% Next free slot in the Simscape area (one row per chain, left to right).
function [pos, G] = slot(G, parent)
    p = get_param(parent,'Position');
    x = p(3) + 50;
    y = max(G.y, p(2));
    pos = [x y x+40 y+40];
    G.y = y + 70;
end

function [h, G] = tr(G, parent, name, t_mm)
    [pos, G] = slot(G, parent);
    h = place(G.mdl, name, {'sm_lib/Frames and Transforms/Rigid Transform'}, pos);
    setFirst(h,{'TranslationMethod'},'Cartesian');
    setFirst(h,{'TranslationCartesianOffset'},mat2str(t_mm/1000, 8));
    connectPorts(G.mdl, parent, h);
end

% Rotation that maps the joint's Z axis onto +X (sense = +1) or undoes it (-1).
function [h, G] = rotX(G, parent, name, sense)
    [pos, G] = slot(G, parent);
    h = place(G.mdl, name, {'sm_lib/Frames and Transforms/Rigid Transform'}, pos);
    setFirst(h,{'RotationMethod'},'StandardAxis');
    setFirst(h,{'RotationStandardAxis'},'+Y');
    setFirst(h,{'RotationAngle'},num2str(90*sense));
    connectPorts(G.mdl, parent, h);
end

% Revolute joint about an axis ('X' or 'Z') through point P (assembly mm).
% parentAsm/childAsm are assembly-origin frames of the parent and child bodies.
function [j, childAsm, G] = revoluteAbout(G, parentAsm, name, P, axis)
    G.y = G.y + 20;
    [f, G] = tr(G, parentAsm, ['Rt ' name ' pivot'], P);
    if axis == 'X', [f, G] = rotX(G, f, ['Rt ' name ' axis'], +1); end
    [pos, G] = slot(G, f);
    j = place(G.mdl, ['J ' name], {'sm_lib/Joints/Revolute Joint'}, pos);
    connectPorts(G.mdl, f, j);
    f = j;
    if axis == 'X', [f, G] = rotX(G, f, ['Rt ' name ' axis back'], -1); end
    [childAsm, G] = tr(G, f, ['Rt ' name ' origin'], -P);
end

function G = visual(G, frame, vname)
    v = G.vis(strcmp({G.vis.visual}, vname));
    if isempty(v), error('No visual %s in bodies.json', vname); end
    [pos, G] = slot(G, frame);
    h = place(G.mdl, ['S ' vname], {'sm_lib/Body Elements/File Solid'}, pos);
    set_param(h,'ExtGeomFileName', v.viewFile, 'UnitType','Custom', 'ExtGeomFileUnits','mm');
    set_param(h,'InertiaType','PointMass','Mass','0.02');
    set_param(h,'GraphicDiffuseColor', mat2str(v.color(:).'));
    connectPorts(G.mdl, frame, h);
end

function connectPorts(mdl,a,b)
    pa = get_param(a,'PortHandles');
    pb = get_param(b,'PortHandles');
    ha = pickPort(pa,{'RConn','LConn'});
    hb = pickPort(pb,{'LConn','RConn'});
    if isempty(ha) || isempty(hb), error('No frame ports on %s / %s', a, b); end
    add_line(mdl,ha,hb,'autorouting','on');
end

function h = pickPort(p,order)
    h = [];
    for k = 1:numel(order)
        f = order{k};
        if isfield(p,f) && ~isempty(p.(f)), h = p.(f)(1); return; end
    end
end

function configureMotionJoint(j)
    set_param(j,'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
end

function connectMotionSignal(mdl,c,j)
    pc = get_param(c,'PortHandles');
    pj = get_param(j,'PortHandles');
    cands = [];
    if isfield(pj,'LConn'), cands = [cands pj.LConn(:)']; end
    if isfield(pj,'RConn'), cands = [cands pj.RConn(:)']; end
    for k = 1:numel(cands)
        if get_param(cands(k),'Line') == -1
            add_line(mdl,pc.RConn(1),cands(k),'autorouting','on');
            return;
        end
    end
    error('No free motion input on %s', j);
end
