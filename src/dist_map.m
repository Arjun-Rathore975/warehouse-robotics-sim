function D = dist_map(G, goal)
%DIST_MAP True walking distance (in moves) from every cell to GOAL, around shelves.
%   D is a column vector (one entry per grid cell, linear index), inf = unreachable.
%   Used as the A* heuristic: it never overestimates, so the search stays optimal.
%   Results are cached, because the same few goals (pick cells, stations) repeat.
persistent cache gridKey
key = sprintf('%d_%d_%d', size(G,1), size(G,2), nnz(G));
if isempty(cache) || ~strcmp(key, gridKey)
    cache = containers.Map('KeyType','double','ValueType','any');
    gridKey = key;
end
[nr, nc] = size(G);
q = sub2ind([nr nc], goal(1), goal(2));
if isKey(cache, q), D = cache(q); return; end

D = inf(nr*nc, 1);
D(q) = 0;  queue = zeros(nr*nc, 1);  queue(1) = q;  head = 1;  tail = 1;
moves = [-1 0; 1 0; 0 -1; 0 1];
while head <= tail
    cur = queue(head);  head = head + 1;
    [r, c] = ind2sub([nr nc], cur);
    for m = 1:4
        rr = r + moves(m,1);  cc = c + moves(m,2);
        if rr < 1 || rr > nr || cc < 1 || cc > nc || G(rr, cc), continue; end
        v = sub2ind([nr nc], rr, cc);
        if isinf(D(v))
            D(v) = D(cur) + 1;
            tail = tail + 1;  queue(tail) = v;
        end
    end
end
cache(q) = D;
end
