function D = layout_diagnostics(W, n, seeds, opts)
%LAYOUT_DIAGNOSTICS Run the fleet and measure WHERE time is being lost.
%   D = layout_diagnostics(W, n, seeds, opts)
%
%   D.perHour     throughput per seed (orders/hour)
%   D.waitFrac    share of robot-time spent waiting for traffic
%   D.waitHeat    [rows x cols] robot-seconds spent standing still on each
%                 aisle cell (pick/drop/charger cells excluded: standing there
%                 is work, not waiting), averaged over seeds
%   D.hotspots    [K x 3] = [row col seconds] - the worst waiting cells
%   D.stationLoad [stations x 1] robot-seconds per hour spent at or queueing
%                 next to each packing station
%   D.map         text map of the warehouse with the hotspots marked (for the LLM)
G = W.grid;  [nr, nc] = size(G);
work = false(nr, nc);
s = [W.picks; W.drops; W.chargers];
work(sub2ind(size(G), s(:,1), s(:,2))) = true;
heat = zeros(nr, nc);  stLoad = zeros(size(W.drops,1), 1);
D.perHour = zeros(numel(seeds),1);  D.waitFrac = zeros(numel(seeds),1);
for k = 1:numel(seeds)
    o = opts;  o.seed = seeds(k);
    R = lifelong_sim(W, n, o);
    D.perHour(k) = R.perHour;  D.waitFrac(k) = R.waitFrac;
    for i = 1:numel(R.traj)
        P = R.traj{i};
        P = P(opts.warmup+1:end, :);                       % skip the warm-up
        still = all(diff(P, 1, 1) == 0, 2);
        cells = P([still; false], :);
        idx = sub2ind(size(G), cells(:,1), cells(:,2));
        heat = heat + reshape(accumarray(idx, 1, [nr*nc 1]), nr, nc);
        for j = 1:size(W.drops,1)                           % at the station or 1 cell from it
            stLoad(j) = stLoad(j) + nnz(sum(abs(P - W.drops(j,:)), 2) <= 1);
        end
    end
end
hours = (opts.T - opts.warmup) / 3600 * numel(seeds);
heat(work) = 0;
D.waitHeat = heat / numel(seeds);
D.stationLoad = stLoad / hours;
[v, ix] = sort(D.waitHeat(:), 'descend');
K = min(8, nnz(v > 0));
[hr, hc] = ind2sub([nr nc], ix(1:K));
D.hotspots = [hr hc round(v(1:K))];

% Text map for the LLM: # shelf/wall, P pick face, D station, C charger,
% 1-8 = waiting hotspots (1 = worst), . = free aisle
M = repmat('.', nr, nc);
M(G) = '#';
M(sub2ind(size(G), W.picks(:,1), W.picks(:,2))) = 'P';
M(sub2ind(size(G), W.chargers(:,1), W.chargers(:,2))) = 'C';
M(sub2ind(size(G), W.drops(:,1), W.drops(:,2))) = 'D';
for k = 1:K, M(hr(k), hc(k)) = char('0' + k); end
hdr1 = repmat(' ', 1, nc);  hdr2 = hdr1;
for c = 1:nc, hdr1(c) = char('0' + floor(c/10)); hdr2(c) = char('0' + mod(c,10)); end
lines = {['     ' hdr1], ['     ' hdr2]};
for r = 1:nr, lines{end+1} = sprintf('%3d  %s', r, M(r,:)); end %#ok<AGROW>
D.map = strjoin(lines, newline);
end
