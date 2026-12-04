function fig = new_figure(name, w, h)
% Figure with a consistent report style (size in centimetres).
if nargin < 2, w = 18; end
if nargin < 3, h = 11; end
fig = figure('Name', name, 'Color', 'w', 'Units', 'centimeters', 'Position', [2 2 w h]);
set(fig, 'DefaultAxesFontSize', 9, 'DefaultLineLineWidth', 1.5, ...
    'DefaultAxesXGrid', 'on', 'DefaultAxesYGrid', 'on', 'DefaultAxesBox', 'on', ...
    'DefaultAxesGridAlpha', 0.15, 'DefaultTextInterpreter', 'latex', ...
    'DefaultLegendInterpreter', 'latex', 'DefaultAxesTickLabelInterpreter', 'latex');
end
