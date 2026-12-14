function plot_step9(res, D, base, W0)
%PLOT_STEP9 Figure for step 9: where robots wait now, the recommended
%   layout, and every proposal's result. Saves results/step9_analyst.png.
%   After running step9_ai_analyst you can redraw it in seconds with
%     plot_step9(res, D, base, W0)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1400 1000]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- top left: hotspots on the current layout
ax = nexttile(tl);
plot_warehouse(W0, ax); hold(ax, 'on');
h = D.waitHeat;  h(h == 0) = NaN;
[rr, cc] = find(~isnan(h));
scatter(ax, cc, rr, 6 + 120*h(~isnan(h))/max(h(:)), [0.85 0.2 0.2], 'filled', ...
        'MarkerFaceAlpha', 0.6, 'DisplayName', 'Robots waiting');
moveLegend(ax);
title(ax, sprintf('Now: where robots wait (%.0f orders/h)', mean(base)));

% --- top right: the recommended layout
ax = nexttile(tl);
b = find(strcmp({res.verdict}, 'BEST'), 1);
if ~isempty(b)
    best = res(b);
    plot_warehouse(best.W, ax); hold(ax, 'on');
    [rr, cc] = find(W0.grid & ~best.W.grid);
    if ~isempty(rr)
        plot(ax, cc, rr, 's', 'MarkerSize', 7, 'MarkerFaceColor', [0.2 0.7 0.3], ...
             'MarkerEdgeColor', 'none', 'DisplayName', 'Opened aisle');
    end
    nw = setdiff(best.W.drops, W0.drops, 'rows');
    if ~isempty(nw)
        plot(ax, nw(:,2), nw(:,1), 'o', 'MarkerSize', 16, 'LineWidth', 3, ...
             'Color', [0.1 0.6 0.2], 'DisplayName', 'New station');
    end
    moveLegend(ax);
    title(ax, sprintf('Recommended (%s): %.0f orders/h, %+.1f%%', best.source, best.mean, best.gain));
    subtitle(ax, best.name, 'Interpreter', 'none');
else
    plot_warehouse(W0, ax);  title(ax, 'No proposal passed both checks');
end

% --- bottom: every proposal
ax = nexttile(tl, [1 2]);
g = [res.gain];  g(isnan(g)) = 0;
cols = repmat([0.65 0.65 0.65], numel(res), 1);
isAcc = ismember({res.verdict}, {'ACCEPTED', 'BEST'});
cols(isAcc, :) = repmat([0.55 0.8 0.55], nnz(isAcc), 1);
cols(strcmp({res.verdict}, 'BEST'), :) = [0.1 0.6 0.2];
hb = barh(ax, g, 'FaceColor', 'flat');  hb.CData = cols;
lab = cell(numel(res), 1);
for k = 1:numel(res)
    nm = res(k).name;  if numel(nm) > 50, nm = [nm(1:47) '...']; end
    lab{k} = sprintf('[%s] %s', res(k).source, nm);
    if ~isnan(res(k).stations), lab{k} = sprintf('%s  (%+d stn)', lab{k}, res(k).stations); end
end
yticks(ax, 1:numel(res));  yticklabels(ax, lab);
set(ax, 'YDir', 'reverse', 'TickLabelInterpreter', 'none', 'FontSize', 10);  grid(ax, 'on');
for k = 1:numel(res)                       % value at the end of each bar
    if ~isnan(res(k).gain)
        text(ax, g(k) + 0.4, k, sprintf('%+.1f%%', g(k)), 'FontSize', 9);
    end
end
xlim(ax, [min(0, min(g)) - 1, max(g) + 5]);
xlabel(ax, 'Throughput change vs current layout (%)');
title(ax, 'All proposals: dark green = recommended, light green = accepted, grey = rejected');
% sgtitle(tl, 'Step 9: AI analyst proposes, guardrails + simulation decide', 'FontWeight', 'bold');
exportgraphics(f, fullfile('results', 'step9_analyst.png'), 'Resolution', 150);
close(f);
end

function moveLegend(ax)
    % plot_warehouse made the legend; new items join it automatically.
    % Put it under the map so it doesn't cover the warehouse.
    lg = ax.Legend;
    if ~isempty(lg), lg.Location = 'southoutside'; lg.Orientation = 'horizontal'; end
end
