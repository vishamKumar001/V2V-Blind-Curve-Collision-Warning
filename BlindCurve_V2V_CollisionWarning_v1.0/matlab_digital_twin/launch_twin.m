% launch_twin.m - Start the Blind Curved-Road V2V Digital Twin in MATLAB R2025b.
projectRoot = fileparts(mfilename('fullpath'));
addpath(projectRoot);
addpath(fullfile(projectRoot, 'src'));

app = V2VDigitalTwinApp('ProjectRoot', projectRoot, 'Visible', 'on');
fprintf('Blind-Curve V2V Collision Warning Digital Twin v1.0 launched. Default QNX target: 192.168.93.131:5000\n');
