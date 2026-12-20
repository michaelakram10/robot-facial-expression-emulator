%% test_twin.m - offline check of FaceDigitalTwin v4 (no camera, no board needed)
% Runs every preset with the hardware link in MOCK mode, then checks that
%   1) the serial frames the Uno would receive equal the HwMap servo degrees,
%   2) the twin's ServoModel settles on the same degrees (screen == servos),
%   3) every CAD joint moves the expected way for each expression.
% Usage:  test_twin            (prints PASS/FAIL per check)

mdl = 'FaceDigitalTwin';
proj = fileparts(mfilename('fullpath'));
cd(proj);
setenv('FACE_COM','mock');
cleanup = onCleanup(@() setenv('FACE_COM',''));
if bdIsLoaded(mdl), close_system(mdl,0); end
load_system(mdl);

% temporary loggers (the model is closed without saving)
add_block('simulink/Sinks/To Workspace',[mdl '/LogDeg'],'VariableName','logDeg', ...
    'SaveFormat','Array','MaxDataPoints','inf','Position',[700 450 780 480]);
add_line(mdl,'HwMap/1','LogDeg/1','autorouting','on');
add_block('simulink/Sinks/To Workspace',[mdl '/LogServo'],'VariableName','logServo', ...
    'SaveFormat','Array','MaxDataPoints','inf','Position',[900 450 980 480]);
add_line(mdl,'ServoModel/1','LogServo/1','autorouting','on');
add_block('simulink/Sinks/To Workspace',[mdl '/LogQ'],'VariableName','logQ', ...
    'SaveFormat','Array','MaxDataPoints','inf','Position',[1100 450 1180 480]);
add_line(mdl,'TwinMap/1','LogQ/1','autorouting','on');
set_param([mdl '/EStop'],'Value','0');

names = {'NEUTRAL','HAPPY','SURPRISED','ANGRY','SAD'};
ok = true;
res = struct();
for p = 0:4
    set_param([mdl '/Preset'],'Value',num2str(p));
    so = sim(mdl,'StopTime','3','EnablePacing','off');
    deg = squeeze(so.logDeg);   if size(deg,1) ~= 10, deg = deg.'; end
    srv = squeeze(so.logServo); if size(srv,1) ~= 10, srv = srv.'; end
    q   = squeeze(so.logQ);     if size(q,1)   ~= 21, q   = q.';   end
    dEnd = deg(:,end); sEnd = srv(:,end); qEnd = rad2deg(q(:,end));

    % 1) mock serial log: last value sent per channel
    L = readlines(fullfile(proj,'hw_mock_log.txt'));
    sent = nan(10,1);
    for i = 1:numel(L)
        a = regexp(L(i),'<A((,-?\d+){10})>','tokens','once');
        if ~isempty(a), sent = str2double(split(extractAfter(a{1},1),','))/10; end
    end
    c1 = isequal(sent, dEnd);
    % 2) firmware follower reached the target (within the firmware's 0.5 us snap)
    c2 = max(abs(sEnd - min(max(fix(dEnd*11.1),-700),700)/11.1)) < 0.05;   % firmware lo/hi clamp
    fprintf('%-9s serial==HwMap %s | servo settled %s | servo deg %s\n', names{p+1}, ...
        pf(c1), pf(c2), mat2str(dEnd.'));
    fprintf('          joints(deg) neckP %5.1f neckT %5.1f jaw %5.1f eyeP %5.1f eyeT %5.1f lidR %5.1f lidL %5.1f browR %5.1f browL %5.1f smileR %5.1f\n', ...
        qEnd([1 2 3 4 5 8 9 10 13 16]));
    ok = ok && c1 && c2;
    res.(names{p+1}) = struct('deg',dEnd,'q',qEnd);
end

% 3) expression semantics in the CAD frame (see face_config TW.DIR)
S = res.SURPRISED.q; A = res.ANGRY.q; H = res.HAPPY.q; D = res.SAD.q;
checks = {
  'surprised: jaw opens (+ about X)',          S(3) > 5
  'surprised: brows rise (crank -X rotation)', S(10) < -5 && S(13) < -5
  'surprised: lids open (rotate up, -)',       S(8) < -5 && S(9) < -5
  'angry: brows lower',                        A(10) > 5 && A(13) > 5
  'happy: corners move out (R gear -)',        H(16) < -2 && H(19) > 2
  'sad: lids close (+)',                       D(8) > 5
  'sad: eyes look down (+ about X)',           D(5) > 2
  'brow coupler cancels crank (no tilt)',      abs(S(10)+S(11)) < 1e-6
};
for k = 1:size(checks,1)
    fprintf('%-45s %s\n', checks{k,1}, pf(checks{k,2}));
    ok = ok && checks{k,2};
end
close_system(mdl,0);
if ok, fprintf('\nALL CHECKS PASSED\n'); else, fprintf(2,'\nSOME CHECKS FAILED\n'); end

function s = pf(b)
    if b, s = 'PASS'; else, s = 'FAIL'; end
end
