function test_hardware(com)
%TEST_HARDWARE  Check the Uno and drive the real head through the Simulink twin.
%   test_hardware('COM5')
% 1) opens the port, asks the firmware for its calibration (<P>) and checks that
%    it speaks the <M,ch,deg> protocol (robot_head_controller.ino);
% 2) runs FaceDigitalTwin with Preset 0..4 (3 s each) driving the head, then
%    returns to neutral. Watch the head and the Mechanics Explorer together.
% Power the servos (5 V supply) before running. Stop at any time with Ctrl+C:
% the model's StopFcn centres every servo.
if nargin < 1, com = "COM5"; end
proj = fileparts(mfilename('fullpath'));
cd(proj);

%% 1) firmware handshake
fprintf('Opening %s ...\n', com);
sp = serialport(com, 115200, "Timeout", 0.5);
pause(2.5);                                    % the Uno reboots when the port opens
boot = '';
if sp.NumBytesAvailable > 0, boot = read(sp, sp.NumBytesAvailable, "char"); end
write(sp, sprintf('<P>\n'), "char");
pause(1.0);
reply = '';
if sp.NumBytesAvailable > 0, reply = read(sp, sp.NumBytesAvailable, "char"); end
clear sp;                                      % close the port for the model
fprintf('%s%s\n', boot, reply);
nCh = numel(regexp(reply, 'ch\d+\s+\S+\s+mode=', 'match'));
if nCh ~= 10
    error(['The board did not list 10 channels. Upload ' ...
        'firmware/robot_head_controller/robot_head_controller.ino and try again.']);
end
fprintf('Firmware OK: 10 channels, <M,ch,deg> protocol.\n\n');

%% 2) expressions through the twin
mdl = 'FaceDigitalTwin';
setenv('FACE_COM', char(com));
c0 = onCleanup(@() setenv('FACE_COM',''));
if bdIsLoaded(mdl), close_system(mdl,0); end
open_system(mdl);                              % Mechanics Explorer shows the twin
set_param([mdl '/EStop'],'Value','0');
names = {'NEUTRAL','HAPPY','SURPRISED','ANGRY','SAD'};
for p = [0 1 2 3 4 0]
    fprintf('Preset %d %s\n', p, names{p+1});
    set_param([mdl '/Preset'],'Value',num2str(p));
    sim(mdl,'StopTime','3','EnablePacing','on');
end
set_param([mdl '/Preset'],'Value','-1');
fprintf('\nDone. Did every part of the head move the same way as the twin?\n');
fprintf('If one moves the wrong way: <I,ch,1> in the Serial Monitor (then <W>),\n');
fprintf('or flip that channel in face_config.m HW.SIGN and run build_face_model.\n');
end
