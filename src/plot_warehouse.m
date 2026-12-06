function ax = plot_warehouse(W, ax)
%PLOT_WAREHOUSE Draw the warehouse grid and its stations.
%   ax = plot_warehouse(W)      draws in a new figure
%   ax = plot_warehouse(W, ax)  draws in an existing axes

if nargin < 2
    figure('Color', 'w');
    ax = gca;
end
hold(ax, 'on');

% Free = white, blocked = dark grey
imagesc(ax, W.grid);
colormap(ax, [1 1 1; 0.25 0.25 0.25]);
clim(ax, [0 1]);

% Stations (plot uses x = column, y = row)
hP = plot(ax, W.picks(:,2),    W.picks(:,1),    '.', 'Color', [0.2 0.6 1], 'MarkerSize', 10);
hD = plot(ax, W.drops(:,2),    W.drops(:,1),    's', 'MarkerSize', 10, ...
          'MarkerFaceColor', [0.95 0.6 0.1], 'MarkerEdgeColor', 'k');
hC = plot(ax, W.chargers(:,2), W.chargers(:,1), '^', 'MarkerSize', 9, ...
          'MarkerFaceColor', [0.2 0.75 0.3], 'MarkerEdgeColor', 'k');

axis(ax, 'equal', 'tight');
set(ax, 'YDir', 'reverse');   % row 1 at the top, like the matrix
xlabel(ax, 'column (x)'); ylabel(ax, 'row (y)');
title(ax, 'Warehouse layout');
legend(ax, [hP hD hC], {'Pick cells', 'Packing stations', 'Chargers'}, ...
       'Location', 'southoutside', 'Orientation', 'horizontal');
end
