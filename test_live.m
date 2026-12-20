function test_live(source, seconds, com)
%TEST_LIVE  Real-time test of FaceDigitalTwin v4 with live UDP input.
%   test_live              udp_test_sender.py holds the "surprised" pose (no camera)
%   test_live('tracker')   vision_tracker.py on the webcam (sit in front of it, move
%                          your face: brows, mouth, head) - the full Stage-1 pipeline
%   test_live(src, 20)     simulate 20 s (default 12)
%   test_live('tracker', 20, 'COM5')   drive the REAL head as well
% The hardware link runs in MOCK mode (hw_mock_log.txt), so no board is needed.
% Checks: UDP packets parsed at the tracker's rate, the model keeps real time,
% the serial frames equal the servo degrees that drive the CAD twin.
if nargin < 1, source = 'sender'; end
if nargin < 2, seconds = 12; end
if nargin < 3, com = 'mock'; end
mdl = 'FaceDigitalTwin';
proj = fileparts(mfilename('fullpath'));
cd(proj);
setenv('FACE_COM',com);
c0 = onCleanup(@() setenv('FACE_COM',''));
if bdIsLoaded(mdl), close_system(mdl,0); end
load_system(mdl);
c1 = onCleanup(@() close_system(mdl,0));
set_param([mdl '/Preset'],'Value','-1');
set_param([mdl '/EStop'],'Value','0');

logs = {'Condition/1','logCmd'; 'HwMap/1','logDeg'; 'UdpIn/3','logValid'; 'TwinMap/1','logQ'; 'UdpIn/4','logAge'};
for k = 1:size(logs,1)
    add_block('simulink/Sinks/To Workspace',[mdl '/L' logs{k,2}],'VariableName',logs{k,2}, ...
        'SaveFormat','Array','MaxDataPoints','inf','Position',[300+150*k 500 380+150*k 530]);
    add_line(mdl,logs{k,1},['L' logs{k,2} '/1'],'autorouting','on');
end

pose = '230,230,240,180,180,150,150,180,180,90';
runFor = seconds + 40;                                % covers model compile time
if strcmpi(source,'tracker')
    cmdline = sprintf('start "" /b py -3.12 "%s" --headless --duration %d', ...
        fullfile(proj,'vision_tracker.py'), runFor);
else
    cmdline = sprintf('start "" /b py -3.12 "%s" --pose %s --seconds %d', ...
        fullfile(proj,'udp_test_sender.py'), pose, runFor);
end
system(cmdline);

so = sim(mdl,'StopTime',num2str(seconds),'EnablePacing','on');
ti = so.SimulationMetadata.TimingInfo;

cmd = orient(so.logCmd,10); deg = orient(so.logDeg,10); q = orient(so.logQ,21);
valid = squeeze(so.logValid);
tv = (0:numel(valid)-1) * 0.02;
first = find(valid, 1);
L = "";
if strcmpi(com,'mock'), L = readlines(fullfile(proj,'hw_mock_log.txt')); end
sent = nan(10,1); nFrames = 0;
for i = 1:numel(L)
    a = regexp(L(i),'<A((,-?\d+){10})>','tokens','once');
    if ~isempty(a)
        nFrames = nFrames + 1;
        sent = str2double(split(extractAfter(a{1},1),','))/10;
    end
end

names = {'R-Brow','L-Brow','Jaw','EyePan','EyeTilt','R-Lid','L-Lid','Lip','NeckPan','NeckTilt'};
fprintf('\nsource: %s\n', source);
if isempty(first)
    fprintf(2,'NO UDP PACKETS RECEIVED\n'); return;
end
rate = nnz(valid) / (tv(end) - tv(first));
fprintf('UDP packets in Simulink : %d (%.1f per s) from t = %.1f s\n', nnz(valid), rate, tv(first));
fprintf('real time               : %.1f s wall for %d s simulated\n', ti.ExecutionElapsedWallTime, seconds);
age = squeeze(so.logAge); age = age(valid > 0 & age >= 0);
fprintf('packet age at the model : median %.0f ms, 95%% %.0f ms, max %.0f ms\n', ...
    median(age), prctile(age,95), max(age));
if strcmpi(com,'mock'), fprintf('serial frames (mock)    : %d, last = %s\n', nFrames, mat2str(sent.')); end
fprintf('%-9s %8s %8s %8s %10s\n','channel','min','max','range','servo deg');
for c = 1:10
    fprintf('%-9s %8.1f %8.1f %8.1f %10.1f\n', names{c}, min(cmd(c,first:end)), ...
        max(cmd(c,first:end)), range(cmd(c,first:end)), deg(c,end));
end
fprintf('twin joints moved (max |q| deg): %.1f\n', max(abs(rad2deg(q(:)))));

ok = rate > 10 && ti.ExecutionElapsedWallTime < seconds*1.1 && median(age) < 60;
if strcmpi(com,'mock'), ok = ok && isequal(sent, deg(:,end)); end
if strcmpi(source,'sender')
    ok = ok && max(abs(cmd(:,end) - str2double(split(pose,',')))) < 1;
end
if ok, fprintf('LIVE TEST PASSED\n'); else, fprintf(2,'LIVE TEST FAILED\n'); end
end

function a = orient(x, n)
    a = squeeze(x);
    if size(a,1) ~= n, a = a.'; end
end
