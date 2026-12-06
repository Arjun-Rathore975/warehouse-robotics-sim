function C = count_conflicts(paths)
%COUNT_CONFLICTS Find collisions between robots following timed paths.
%   C = count_conflicts(paths)
%   paths  cell array, paths{i} = [K x 2] cells of robot i, one cell per timestep
%          (path(1,:) at t = 1, path(2,:) at t = 2, ...)
%
%   Convention ("disappear at target", from Stern et al. 2019): once a robot
%   reaches the end of its path it leaves the floor (e.g. docks into the
%   station) and can't collide any more.
%
%   Two conflict types (MAPF vocabulary):
%     vertex - two robots in the SAME cell at the SAME time
%     swap   - two robots swap cells between t and t+1 (head-on in an aisle)
%
%   C.vertex   number of vertex conflicts (pair x timestep)
%   C.swap     number of swap conflicts
%   C.total    vertex + swap
%   C.events   [E x 5] = [t robotA robotB row col]   (type: see C.type)
%   C.type     [E x 1] 1 = vertex, 2 = swap

n = numel(paths);
T = max(cellfun(@(p) size(p,1), paths));

% Position of every robot at every timestep (NaN once it has finished)
pos = nan(n, T, 2);
for i = 1:n
    K = size(paths{i}, 1);
    pos(i, 1:K, :) = reshape(paths{i}, 1, K, 2);
end

events = zeros(0,5);  type = zeros(0,1);
for t = 1:T
    for a = 1:n-1
        pa = squeeze(pos(a, t, :))';
        if any(isnan(pa)), continue; end
        for b = a+1:n
            pb = squeeze(pos(b, t, :))';
            if any(isnan(pb)), continue; end
            % Vertex conflict: same cell, same time
            if isequal(pa, pb)
                events(end+1,:) = [t a b pa]; type(end+1,1) = 1; %#ok<AGROW>
            end
            % Swap conflict: a goes to b's cell while b goes to a's cell
            if t < T
                na = squeeze(pos(a, t+1, :))';
                nb = squeeze(pos(b, t+1, :))';
                if ~any(isnan([na nb])) && isequal(na, pb) && isequal(nb, pa)
                    events(end+1,:) = [t a b pa]; type(end+1,1) = 2; %#ok<AGROW>
                end
            end
        end
    end
end

C.vertex = sum(type == 1);
C.swap   = sum(type == 2);
C.total  = numel(type);
C.events = events;
C.type   = type;
end
