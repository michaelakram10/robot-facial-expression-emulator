function render_twin_pose(poses, outDir)
%RENDER_TWIN_POSE  Pictures of the Simscape twin in given poses (no GUI needed).
%   render_twin_pose()                          neutral + 4 presets + neck/eye test
%   render_twin_pose({'surprised',[230 230 240 180 180 150 150 180 180 90]}, 'docs')
% Each pose is a 10-channel logical command (180/90 = neutral). The model is run
% with that command fed into HwMap (so it goes through the hardware mapping and
% the firmware servo model), Transform Sensors read every CAD body's world pose,
% and the STL bodies are drawn at those poses: the picture IS the Simscape state.

mdl = 'FaceDigitalTwin';
proj = fileparts(mfilename('fullpath'));
cd(proj);
C = face_config();
if nargin < 1 || isempty(poses)
    poses = {'neutral',C.PRESETS(1,:); 'happy',C.PRESETS(2,:); 'surprised',C.PRESETS(3,:);
             'angry',C.PRESETS(4,:); 'sad',C.PRESETS(5,:);
             'look_left_up',[180 180 180 210 200 180 180 180 210 75]};
end
if nargin < 2, outDir = fullfile(proj,'docs'); end
if ~isfolder(outDir), mkdir(outDir); end
VIS = jsondecode(fileread(fullfile(proj,'cad','bodies','bodies.json')));
setenv('FACE_COM','none');
c0 = onCleanup(@() setenv('FACE_COM',''));

if bdIsLoaded(mdl), close_system(mdl,0); end
load_system(mdl);
c1 = onCleanup(@() close_system(mdl,0));

% feed a constant logical command instead of the UDP/Condition output
delete_line(mdl,'Condition/1','HwMap/1');
add_block('simulink/Sources/Constant',[mdl '/PoseCmd'],'Value',mat2str(C.NEUTRAL(:)), ...
    'Position',[560 120 620 150]);
add_line(mdl,'PoseCmd/1','HwMap/1','autorouting','on');

% one Transform Sensor per body frame
wf = get_param([mdl '/World Frame'],'PortHandles');
wport = wf.RConn(1);
solids = find_system(mdl,'SearchDepth',1,'Regexp','on','Name','^S ');
frameOf = containers.Map();
for k = 1:numel(solids)
    pc = get_param(solids{k},'PortConnectivity');
    nb = [pc.DstBlock];
    rt = nb(strcmp(get_param(nb,'MaskType'),'Rigid Transform') | ...
            contains(string(get_param(nb,'Name')),'origin') | contains(string(get_param(nb,'Name')),'floor'));
    rp = get_param(rt(1),'PortHandles');
    other = rp.RConn(1);
    frameOf(strrep(get_param(solids{k},'Name'),'S ','')) = other(1);
end
vis = keys(frameOf);
for k = 1:numel(vis)
    nm = matlab.lang.makeValidName(vis{k});
    ts = [mdl '/TS_' nm];
    add_block('sm_lib/Frames and Transforms/Transform Sensor', ts, 'Position',[100 1000+60*k 140 1040+60*k]);
    set_param(ts,'SenseR','on','SenseXYZ','on');
    p = get_param(ts,'PortHandles');
    add_line(mdl, wport, p.LConn(1), 'autorouting','off');
    add_line(mdl, frameOf(vis{k}), p.RConn(1), 'autorouting','off');
    outs = p.RConn(2:end);
    for o = 1:numel(outs)
        cv = sprintf('%s/PSout_%s_%d', mdl, nm, o);
        add_block('nesl_utility/PS-Simulink Converter', cv, 'Position',[200 1000+60*k+20*o 230 1015+60*k+20*o]);
        pc = get_param(cv,'PortHandles');
        add_line(mdl, outs(o), pc.LConn(1));
        tw = sprintf('%s/TW_%s_%d', mdl, nm, o);
        add_block('simulink/Sinks/To Workspace', tw, 'VariableName', sprintf('ts_%s_%d', nm, o), ...
            'SaveFormat','Array','MaxDataPoints','2','Position',[260 1000+60*k+20*o 320 1015+60*k+20*o]);
        add_line(mdl, sprintf('PSout_%s_%d/1', nm, o), sprintf('TW_%s_%d/1', nm, o));
    end
end

for i = 1:size(poses,1)
    set_param([mdl '/PoseCmd'],'Value',mat2str(poses{i,2}(:)));
    so = sim(mdl,'StopTime','3','EnablePacing','off');
    f = figure('Visible','off','Position',[0 0 1500 820],'Color','w');
    views = {[-30 14],[0 -1 0],[1 0 0]};
    for v = 1:3
        ax = axes('Parent',f,'Position',[(v-1)/3 0 1/3 0.93]); hold(ax,'on'); axis(ax,'equal'); axis(ax,'off');
        for k = 1:numel(vis)
            nm = matlab.lang.makeValidName(vis{k});
            a = so.(sprintf('ts_%s_1',nm)); b = so.(sprintf('ts_%s_2',nm));
            [R, t] = pickRT(a, b);
            V = VIS(strcmp({VIS.visual}, vis{k}));
            tr = stlread(fullfile(proj,'cad','bodies',V.file));
            P = (R * (double(tr.Points).'/1000) + t(:)).';
            patch(ax,'Faces',tr.ConnectivityList,'Vertices',P,'FaceColor',V.color, ...
                'EdgeColor','none','FaceLighting','gouraud','AmbientStrength',0.45);
        end
        view(ax, views{v}); axis(ax,'tight'); set(ax,'ZLim',[0.06 0.27]);
        camlight(ax,'headlight'); material(ax,'dull');
    end
    sgtitle(f, sprintf('%s   cmd = %s', poses{i,1}, mat2str(poses{i,2})), 'Interpreter','none');
    fn = fullfile(outDir, sprintf('twin_%s.png', poses{i,1}));
    exportgraphics(f, fn, 'Resolution', 90);
    close(f);
    fprintf('wrote %s\n', fn);
end
end

function [R, t] = pickRT(a, b)
    a = a(:,:,end); b = b(:,:,end);
    if numel(a) == 9, R = reshape(a,3,3); t = b(:); else, R = reshape(b,3,3); t = a(:); end
end
