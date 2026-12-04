function build_models(force)
% Build (or rebuild) every Simulink model of the project and export a PNG of each diagram.
%   build_models        rebuild all models
%   build_models(false) build only the models that do not exist yet
if nargin < 1, force = true; end
root = proj_root();

specs = {
    'Q1', 'q1d_static_precompensator',  'q1_params.m', @build_q1d
    'Q1', 'q1e_integral_control',       'q1_params.m', @build_q1e
    'Q1', 'q1f_disturbance_comparison', 'q1_params.m', @build_q1f
    'Q3', 'q3_state_feedback',          'q3_params.m', @build_q3
    'Q4', 'q4_block_diagram',           'q4_params.m', @build_q4};

for i = 1:size(specs, 1)
    folder = fullfile(root, specs{i, 1});
    mdl = specs{i, 2};
    file = fullfile(folder, [mdl '.slx']);
    if ~force && exist(file, 'file'), continue; end
    if bdIsLoaded(mdl), close_system(mdl, 0); end
    if exist(file, 'file'), delete(file); end

    new_system(mdl);
    setup_model(mdl, fullfile(folder, specs{i, 3}));
    specs{i, 4}(mdl);
    save_system(mdl, file);
    export_diagram(mdl);
    close_system(mdl, 0);
    fprintf('Built %s\n', file);
end
end

%% ---------------------------------------------------------------- models
function build_q1d(m)
area(m, 'Controller', [20 90 290 360], col('ctrlArea'));
area(m, 'Plant', [310 90 500 230], col('plantArea'));

blk(m, 'simulink/Sources/Step', 'Reference r', [40 145 70 175], col('src'), ...
    'Time', 't_r', 'After', 'r_amp');
blk(m, 'simulink/Math Operations/Gain', 'Precompensator N', [110 140 170 180], col('ctrl'), 'Gain', 'N_d');
sumblk(m, 'Sum', [220 150 240 170], '|+-');
plant(m, 'Plant', [340 125 460 195]);
blk(m, 'simulink/Math Operations/Gain', 'State feedback K', [340 280 420 320], col('ctrl'), ...
    'Gain', 'K_d', 'Multiplication', 'Matrix(K*u)', 'Orientation', 'left');
sinks(m, 'y', [600 80], 'Output y');
sinks(m, 'x', [600 240], 'States x');

ln(m, 'Reference r/1', 'Precompensator N/1', 'r');
ln(m, 'Precompensator N/1', 'Sum/1');
ln(m, 'Sum/1', 'Plant/1', 'u');
ln(m, 'Plant/1', 'Output y/1', 'y');
ln(m, 'Plant/1', 'To WS y/1');
ln(m, 'Plant/2', 'States x/1', 'x');
ln(m, 'Plant/2', 'To WS x/1');
ln(m, 'Plant/2', 'State feedback K/1');
ln(m, 'State feedback K/1', 'Sum/2');
end

function build_q1e(m)
area(m, 'Integral controller', [20 90 470 380], col('ctrlArea'));
area(m, 'Plant', [490 90 680 230], col('plantArea'));

blk(m, 'simulink/Sources/Step', 'Reference r', [40 145 70 175], col('src'), ...
    'Time', 't_r', 'After', 'r_amp');
sumblk(m, 'Error sum', [120 150 140 170], '|+-');
blk(m, 'simulink/Continuous/Integrator', 'Integrator', [190 140 230 180], col('ctrl'), 'InitialCondition', '0');
blk(m, 'simulink/Math Operations/Gain', 'Integral gain Ki', [280 140 340 180], col('ctrl'), 'Gain', 'Ki_e');
sumblk(m, 'Sum', [400 150 420 170], '|+-');
plant(m, 'Plant', [520 125 640 195]);
blk(m, 'simulink/Math Operations/Gain', 'State feedback K', [520 280 600 320], col('ctrl'), ...
    'Gain', 'K_e', 'Multiplication', 'Matrix(K*u)', 'Orientation', 'left');
sinks(m, 'y', [780 80], 'Output y');
sinks(m, 'x', [780 240], 'States x');

ln(m, 'Reference r/1', 'Error sum/1', 'r');
ln(m, 'Error sum/1', 'Integrator/1', 'e');
ln(m, 'Integrator/1', 'Integral gain Ki/1', 'q');
ln(m, 'Integral gain Ki/1', 'Sum/1');
ln(m, 'Sum/1', 'Plant/1', 'u');
ln(m, 'Plant/1', 'Output y/1', 'y');
ln(m, 'Plant/1', 'To WS y/1');
ln(m, 'Plant/1', 'Error sum/2');
ln(m, 'Plant/2', 'States x/1', 'x');
ln(m, 'Plant/2', 'To WS x/1');
ln(m, 'Plant/2', 'State feedback K/1');
ln(m, 'State feedback K/1', 'Sum/2');
end

function build_q1f(m)

% loop 1: static precompensator (part d)
y0 = 190;
area(m, 'Part (d): static precompensator + state feedback', [20 90 600 350], col('ctrlArea'));
blk(m, 'simulink/Sources/Step', 'Reference 1', [40 y0-15 70 y0+15], col('src'), 'Time', 't_r', 'After', 'r_amp');
blk(m, 'simulink/Math Operations/Gain', 'Precompensator N', [110 y0-20 170 y0+20], col('ctrl'), 'Gain', 'N_d');
sumblk(m, 'Sum 1', [220 y0-10 240 y0+10], '|+-');
blk(m, 'simulink/Sources/Step', 'Disturbance 1', [285 y0-90 315 y0-60], col('dist'), 'Time', 't_d', 'After', 'd_amp');
sumblk(m, 'Dist sum 1', [290 y0-10 310 y0+10], '++|');
plant(m, 'Plant 1', [380 y0-35 500 y0+35]);
blk(m, 'simulink/Math Operations/Gain', 'K (static)', [380 y0+90 460 y0+130], col('ctrl'), ...
    'Gain', 'K_d', 'Multiplication', 'Matrix(K*u)', 'Orientation', 'left');
ln(m, 'Reference 1/1', 'Precompensator N/1', 'r');
ln(m, 'Precompensator N/1', 'Sum 1/1');
ln(m, 'Sum 1/1', 'Dist sum 1/2', 'u');
ln(m, 'Disturbance 1/1', 'Dist sum 1/1', 'd');
ln(m, 'Dist sum 1/1', 'Plant 1/1');
ln(m, 'Plant 1/2', 'K (static)/1', 'x');
ln(m, 'K (static)/1', 'Sum 1/2');

% loop 2: integral control (part e)
y0 = 500;
area(m, 'Part (e): integral state feedback', [20 380 720 680], col('ctrlArea'));
blk(m, 'simulink/Sources/Step', 'Reference 2', [40 y0-15 70 y0+15], col('src'), 'Time', 't_r', 'After', 'r_amp');
sumblk(m, 'Error sum', [110 y0-10 130 y0+10], '|+-');
blk(m, 'simulink/Continuous/Integrator', 'Integrator', [170 y0-20 210 y0+20], col('ctrl'), 'InitialCondition', '0');
blk(m, 'simulink/Math Operations/Gain', 'Integral gain Ki', [250 y0-20 310 y0+20], col('ctrl'), 'Gain', 'Ki_e');
sumblk(m, 'Sum 2', [350 y0-10 370 y0+10], '|+-');
blk(m, 'simulink/Sources/Step', 'Disturbance 2', [415 y0-90 445 y0-60], col('dist'), 'Time', 't_d', 'After', 'd_amp');
sumblk(m, 'Dist sum 2', [420 y0-10 440 y0+10], '++|');
plant(m, 'Plant 2', [500 y0-35 620 y0+35]);
blk(m, 'simulink/Math Operations/Gain', 'K (integral)', [500 y0+90 580 y0+130], col('ctrl'), ...
    'Gain', 'K_e', 'Multiplication', 'Matrix(K*u)', 'Orientation', 'left');
ln(m, 'Reference 2/1', 'Error sum/1', 'r');
ln(m, 'Error sum/1', 'Integrator/1', 'e');
ln(m, 'Integrator/1', 'Integral gain Ki/1', 'q');
ln(m, 'Integral gain Ki/1', 'Sum 2/1');
ln(m, 'Sum 2/1', 'Dist sum 2/2', 'u');
ln(m, 'Disturbance 2/1', 'Dist sum 2/1', 'd');
ln(m, 'Dist sum 2/1', 'Plant 2/1');
ln(m, 'Plant 2/2', 'K (integral)/1', 'x');
ln(m, 'K (integral)/1', 'Sum 2/2');
ln(m, 'Plant 2/1', 'Error sum/2');

% comparison
blk(m, 'simulink/Signal Routing/Mux', 'Mux', [780 310 785 370], col('none'), 'Inputs', '2', 'ShowName', 'off');
blk(m, 'simulink/Sinks/Scope', 'Output comparison', [840 320 875 360], col('sink'));
blk(m, 'simulink/Sinks/To Workspace', 'To WS y', [840 400 910 425], col('ws'), ...
    'VariableName', 'y_cmp', 'SaveFormat', 'Array');
ln(m, 'Plant 1/1', 'Mux/1', 'y (static)');
ln(m, 'Plant 2/1', 'Mux/2', 'y (integral)');
ln(m, 'Mux/1', 'Output comparison/1');
ln(m, 'Mux/1', 'To WS y/1');
end

function build_q3(m)
area(m, 'Controller', [20 90 290 360], col('ctrlArea'));
area(m, 'Plant (4 states)', [310 90 500 230], col('plantArea'));

blk(m, 'simulink/Sources/Step', 'Reference r', [40 145 70 175], col('src'), 'Time', 't_r', 'After', 'r_amp');
blk(m, 'simulink/Math Operations/Gain', 'Precompensator N', [110 140 170 180], col('ctrl'), 'Gain', 'N');
sumblk(m, 'Sum', [220 150 240 170], '|+-');
plant(m, 'Plant', [340 125 460 195]);
blk(m, 'simulink/Math Operations/Gain', 'State feedback K', [340 280 420 320], col('ctrl'), ...
    'Gain', 'K', 'Multiplication', 'Matrix(K*u)', 'Orientation', 'left');
sinks(m, 'y', [600 80], 'Output y');
sinks(m, 'x', [600 240], 'States x');

ln(m, 'Reference r/1', 'Precompensator N/1', 'r');
ln(m, 'Precompensator N/1', 'Sum/1');
ln(m, 'Sum/1', 'Plant/1', 'u');
ln(m, 'Plant/1', 'Output y/1', 'y');
ln(m, 'Plant/1', 'To WS y/1');
ln(m, 'Plant/2', 'States x/1', 'x');
ln(m, 'Plant/2', 'To WS x/1');
ln(m, 'Plant/2', 'State feedback K/1');
ln(m, 'State feedback K/1', 'Sum/2');
end

function build_q4(m)
area(m, 'Plant', [380 100 820 200], col('plantArea'));
area(m, 'State feedback', [190 210 900 400], col('ctrlArea'));

y0 = 150;
blk(m, 'simulink/Sources/Step', 'Reference r', [40 y0-15 70 y0+15], col('src'), 'Time', 't_r', 'After', 'r_amp');
blk(m, 'simulink/Math Operations/Gain', 'Kp', [110 y0-20 160 y0+20], col('ctrl'), 'Gain', 'Kp');
sumblk(m, 'Sum K1', [210 y0-10 230 y0+10], '|+-');
sumblk(m, 'Sum K2', [270 y0-10 290 y0+10], '|+-');
sumblk(m, 'Sum K3', [330 y0-10 350 y0+10], '|+-');
blk(m, 'simulink/Continuous/Transfer Fcn', 'G3', [410 y0-25 480 y0+25], col('plant'), 'Numerator', '2', 'Denominator', '[1 4]');
blk(m, 'simulink/Continuous/Transfer Fcn', 'G2', [550 y0-25 620 y0+25], col('plant'), 'Numerator', '1', 'Denominator', '[1 2]');
blk(m, 'simulink/Continuous/Transfer Fcn', 'G1', [690 y0-25 760 y0+25], col('plant'), 'Numerator', '1', 'Denominator', '[1 3]');
blk(m, 'simulink/Math Operations/Gain', 'K3', [490 235 540 265], col('ctrl'), 'Gain', 'K3', 'Orientation', 'left');
blk(m, 'simulink/Math Operations/Gain', 'K2', [630 290 680 320], col('ctrl'), 'Gain', 'K2', 'Orientation', 'left');
blk(m, 'simulink/Math Operations/Gain', 'K1', [770 345 820 375], col('ctrl'), 'Gain', 'K1', 'Orientation', 'left');
blk(m, 'simulink/Sinks/Scope', 'Output y', [930 y0-20 965 y0+20], col('sink'));
blk(m, 'simulink/Sinks/To Workspace', 'To WS y', [920 70 990 95], col('ws'), 'VariableName', 'y', 'SaveFormat', 'Array');

ln(m, 'Reference r/1', 'Kp/1', 'r');
ln(m, 'Kp/1', 'Sum K1/1');
ln(m, 'Sum K1/1', 'Sum K2/1');
ln(m, 'Sum K2/1', 'Sum K3/1');
ln(m, 'Sum K3/1', 'G3/1', 'e');
ln(m, 'G3/1', 'G2/1', 'X3');
ln(m, 'G2/1', 'G1/1', 'X2');
ln(m, 'G1/1', 'Output y/1', 'X1 = Y');
ln(m, 'G1/1', 'To WS y/1');
ln(m, 'G3/1', 'K3/1');
ln(m, 'G2/1', 'K2/1');
ln(m, 'G1/1', 'K1/1');
ln(m, 'K3/1', 'Sum K3/2');
ln(m, 'K2/1', 'Sum K2/2');
ln(m, 'K1/1', 'Sum K1/2');
end

%% ---------------------------------------------------------------- building blocks
function plant(sys, name, pos)
% State-space plant  x' = A x + B u,  y = C x  built from basic blocks (outputs: y, x).
p = [sys '/' name];
add_block('built-in/Subsystem', p, 'Position', pos);
add_block('built-in/Inport', [p '/u'], 'Position', [30 73 60 87]);
add_block('simulink/Math Operations/Gain', [p '/B'], 'Position', [100 60 150 100], ...
    'Gain', 'B', 'Multiplication', 'Matrix(K*u)', 'BackgroundColor', col('plant'));
add_block('simulink/Math Operations/Sum', [p '/Sum'], 'Position', [190 70 210 90], ...
    'Inputs', '|++', 'IconShape', 'round', 'ShowName', 'off');
add_block('simulink/Continuous/Integrator', [p '/Integrator'], 'Position', [250 60 290 100], ...
    'InitialCondition', 'x0', 'BackgroundColor', col('plant'));
add_block('simulink/Math Operations/Gain', [p '/C'], 'Position', [360 60 410 100], ...
    'Gain', 'C', 'Multiplication', 'Matrix(K*u)', 'BackgroundColor', col('plant'));
add_block('simulink/Math Operations/Gain', [p '/A'], 'Position', [250 150 300 190], ...
    'Gain', 'A', 'Multiplication', 'Matrix(K*u)', 'Orientation', 'left', 'BackgroundColor', col('plant'));
add_block('built-in/Outport', [p '/y'], 'Position', [470 73 500 87]);
add_block('built-in/Outport', [p '/x'], 'Position', [470 223 500 237]);
add_line(p, 'u/1', 'B/1', 'autorouting', 'smart');
add_line(p, 'B/1', 'Sum/1', 'autorouting', 'smart');
set_param(add_line(p, 'Sum/1', 'Integrator/1', 'autorouting', 'smart'), 'Name', 'dx/dt');
set_param(add_line(p, 'Integrator/1', 'C/1', 'autorouting', 'smart'), 'Name', 'x');
add_line(p, 'Integrator/1', 'A/1', 'autorouting', 'smart');
add_line(p, 'Integrator/1', 'x/1', 'autorouting', 'smart');
add_line(p, 'A/1', 'Sum/2', 'autorouting', 'smart');
add_line(p, 'C/1', 'y/1', 'autorouting', 'smart');
set_param(p, 'BackgroundColor', col('plant'), 'Mask', 'on', ...
    'MaskDisplay', ['disp(''Plant\n\ndx/dt = Ax + Bu\ny = Cx'');' newline ...
                    'port_label(''input'', 1, ''u'');' newline ...
                    'port_label(''output'', 1, ''y'');' newline ...
                    'port_label(''output'', 2, ''x'');']);
end

function sinks(sys, var, xy, scopeName)
% Scope + To Workspace pair for one signal.
x = xy(1);  y = xy(2);
blk(sys, 'simulink/Sinks/Scope', scopeName, [x y x+35 y+40], col('sink'));
blk(sys, 'simulink/Sinks/To Workspace', ['To WS ' var], [x-10 y+70 x+60 y+95], col('ws'), ...
    'VariableName', var, 'SaveFormat', 'Array');
end

function sumblk(sys, name, pos, signs)
blk(sys, 'simulink/Math Operations/Sum', name, pos, col('none'), ...
    'Inputs', signs, 'IconShape', 'round', 'ShowName', 'off');
end

function h = blk(sys, lib, name, pos, color, varargin)
h = add_block(lib, [sys '/' name], 'Position', pos, varargin{:});
if ~isempty(color), set_param(h, 'BackgroundColor', color); end
end

function h = ln(sys, src, dst, label)
h = add_line(sys, src, dst, 'autorouting', 'smart');
if nargin > 3, set_param(h, 'Name', label); end
end

function area(sys, label, pos, color)
try
    h = add_block('built-in/Area', [sys '/' label], 'Position', pos);
    set_param(h, 'BackgroundColor', color, 'ForegroundColor', color);
catch err
    warning('build_models:area', 'Area skipped: %s', err.message);
end
end

function c = col(name)
colors = struct( ...
    'src',       '[0.82,0.94,0.82]', ...
    'dist',      '[1.00,0.82,0.82]', ...
    'ctrl',      '[1.00,0.92,0.78]', ...
    'plant',     '[0.80,0.89,1.00]', ...
    'sink',      '[0.90,0.85,1.00]', ...
    'ws',        '[0.93,0.93,0.93]', ...
    'none',      '', ...
    'ctrlArea',  '[0.95,0.95,0.95]', ...
    'plantArea', '[0.92,0.92,0.92]');
c = colors.(name);
end

%% ---------------------------------------------------------------- model setup / export
function setup_model(mdl, paramsFile)
set_param(mdl, 'StopTime', 'T_end', 'Solver', 'ode45', 'RelTol', '1e-6', 'MaxStep', '0.01', ...
    'ReturnWorkspaceOutputs', 'on', 'ShowLineDimensions', 'on');
mws = get_param(mdl, 'ModelWorkspace');
mws.DataSource = 'MATLAB Code';
mws.MATLABCode = fileread(paramsFile);
mws.reload;
end

function export_diagram(mdl)
folder = fullfile(proj_root(), 'figures');
if ~exist(folder, 'dir'), mkdir(folder); end
open_system(mdl);
set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r200', fullfile(folder, ['model_' mdl '.png']));
end
