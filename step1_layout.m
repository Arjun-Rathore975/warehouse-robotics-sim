%% Step 1 - Build and plot the warehouse
% Run this from the warehouse-robotics-sim folder.
clear; clc; close all;
addpath('src');

W = make_warehouse();

fprintf('Grid size        : %d rows x %d cols (%.0f m x %.0f m)\n', ...
        size(W.grid,1), size(W.grid,2), ...
        size(W.grid,1)*W.cellSize, size(W.grid,2)*W.cellSize);
fprintf('Free cells       : %d of %d (%.0f%%)\n', ...
        nnz(~W.grid), numel(W.grid), 100*nnz(~W.grid)/numel(W.grid));
fprintf('Pick cells       : %d\n', size(W.picks,1));
fprintf('Packing stations : %d\n', size(W.drops,1));
fprintf('Chargers         : %d\n', size(W.chargers,1));

ax = plot_warehouse(W);
drawnow;
if ~exist('results', 'dir'); mkdir('results'); end
exportgraphics(ancestor(ax, 'figure'), fullfile('results', 'step1_layout.png'), 'Resolution', 200);
fprintf('Saved results/step1_layout.png\n');
