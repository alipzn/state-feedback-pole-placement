function save_fig(fig, name)
% Export a figure as PNG into <root>/figures.
folder = fullfile(proj_root(), 'figures');
if ~exist(folder, 'dir'), mkdir(folder); end
exportgraphics(fig, fullfile(folder, [name '.png']), 'Resolution', 200);
end
