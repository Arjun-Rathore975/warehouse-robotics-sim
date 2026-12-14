%% Step 9 - AI operations analyst: an LLM proposes, the simulator decides
% Steps 1-8 built a warehouse simulator that can measure anything. Step 9
% closes the loop: an AI analyst reads the measurements and proposes layout
% changes, and every proposal has to survive two independent checks:
%
%   1. Guardrails (apply_actions): fixed rules the LLM cannot argue with -
%      only allowed actions, stations in legal places, storage kept,
%      everything still reachable.
%   2. Evidence (this script): the change is simulated over 5 seeds against
%      the same 5 seeds of the current layout. Accepted only if throughput
%      goes up by more than run-to-run noise (paired t > 2.78, i.e. 95% for
%      5 seeds).
%
% A simple rule-of-thumb proposer (rule_proposals) goes through exactly the
% same checks, so we can see whether the LLM actually beats a basic heuristic.
%
% Where the LLM proposals come from (set MODE below):
%   'api'    any OpenAI-compatible API (e.g. a free Gemini key). Set once per session:
%              setenv('LLM_API_KEY','...'); setenv('LLM_BASE_URL','...'); setenv('LLM_MODEL','...')
%   'paste'  no key needed: this script saves results/step9_prompt.txt. Paste it
%            into any chatbot, save its JSON reply as results/step9_llm_reply.txt,
%            and run again.
%   'rules'  rule-based proposals only.
clear; clc; close all;
addpath('src');
if ~exist('results', 'dir'), mkdir('results'); end

MODE  = 'paste';
n     = 24;                                           % fleet size (the knee from step 5)
opts  = struct('T', 480, 'warmup', 60, 'alloc', 'optimal', 'dropTime', 10);
evalSeeds = 1:5;                                      % paired comparison seeds
diagSeeds = 101:103;                                  % different seeds for the diagnosis
tCrit = 2.78;                                         % t(0.975, df = 4)

W0 = make_warehouse();

%% 1. Diagnose the current layout
fprintf('Diagnosing the current layout (%d runs)...\n', numel(diagSeeds));
D = layout_diagnostics(W0, n, diagSeeds, opts);
fprintf('Throughput %.0f orders/h, waiting %.0f%% of robot-time\n', mean(D.perHour), 100*mean(D.waitFrac));
fprintf('Worst waiting cells (row, col, robot-seconds per run):\n');
disp(D.hotspots);

%% 2. Ask for proposals
[sys, usr] = build_prompt(W0, D, n);
fid = fopen(fullfile('results', 'step9_prompt.txt'), 'w');
fprintf(fid, '%s\n\n%s\n', sys, usr);  fclose(fid);

P = rule_proposals(W0, D);
replyFile = fullfile('results', 'step9_llm_reply.txt');
switch MODE
    case 'api'
        fprintf('Asking the LLM (%s)...\n', getenv('LLM_MODEL'));
        reply = ask_llm(sys, usr);
        fid = fopen(replyFile, 'w');  fprintf(fid, '%s', reply);  fclose(fid);
        P = [P parse_proposals(reply, 'LLM')];
    case 'paste'
        if exist(replyFile, 'file')
            P = [P parse_proposals(fileread(replyFile), 'LLM')];
        else
            fprintf(['\nNo LLM reply yet. Open results/step9_prompt.txt, paste it into a chatbot,\n' ...
                     'save its JSON answer as results/step9_llm_reply.txt and run this again.\n' ...
                     'Carrying on with the rule-based proposals only.\n\n']);
        end
end

%% 3. Guardrails + paired simulation
fprintf('Baseline on the evaluation seeds...\n');
base = zeros(numel(evalSeeds), 1);
for k = 1:numel(evalSeeds)
    o = opts; o.seed = evalSeeds(k);
    base(k) = lifelong_sim(W0, n, o).perHour;
end

res = struct('source', {}, 'name', {}, 'verdict', {}, 'why', {}, 'storage', {}, 'stations', {}, ...
             'mean', {}, 'gain', {}, 't', {}, 'score', {}, 'W', {}, 'rationale', {});
for p = 1:numel(P)
    r = struct('source', P(p).source, 'name', P(p).name, 'verdict', 'REJECTED', 'why', '', ...
               'storage', NaN, 'stations', NaN, 'mean', NaN, 'gain', NaN, 't', NaN, 'score', NaN, ...
               'W', W0, 'rationale', P(p).rationale);
    if ~isempty(P(p).parseError)
        r.why = ['unreadable: ' P(p).parseError];
    else
        [W1, ok, why, info] = apply_actions(W0, P(p).actions);
        r.storage = info.picksLostPct;
        r.stations = size(W1.drops, 1) - size(W0.drops, 1);
        if ~ok
            r.why = ['guardrail: ' why];
        else
            fprintf('Simulating "%s"...\n', P(p).name);
            y = zeros(numel(evalSeeds), 1);
            for k = 1:numel(evalSeeds)
                o = opts; o.seed = evalSeeds(k);
                R = lifelong_sim(W1, n, o);
                assert(R.collisions == 0, 'Collision in a proposed layout');
                y(k) = R.perHour;
            end
            d = y - base;                                      % paired differences
            r.mean = mean(y);  r.gain = 100*mean(d)/mean(base);
            r.t = mean(d) / (std(d)/sqrt(numel(d)) + eps);
            r.W = W1;
            if r.t > tCrit
                r.verdict = 'ACCEPTED'; r.why = 'significant gain';
                % Cost: each extra station = 1, every 5% of storage lost = 1,
                % a pure move = 0.5. Score = % gain per unit of cost.
                cost = max(r.stations, 0) + r.storage/5;
                if cost == 0, cost = 0.5; end
                r.score = r.gain / cost;
            elseif r.t < -tCrit
                r.why = 'significantly WORSE';
            else
                r.why = 'no significant change';
            end
        end
    end
    res(end+1) = r; %#ok<SAGROW>
end

%% 4. Report
acc = find(strcmp({res.verdict}, 'ACCEPTED'));
if ~isempty(acc)
    [~, b] = max([res(acc).score]);
    res(acc(b)).verdict = 'BEST';
    res(acc(b)).why = 'highest gain per unit of cost';
end
fprintf('\nBaseline: %.0f +/- %.0f orders/h (%d robots, %d seeds)\n\n', mean(base), std(base), n, numel(evalSeeds));
fprintf('%-6s %-40s %-9s %8s %8s %9s %7s %6s %6s  %s\n', 'Source', 'Proposal', 'Verdict', '+Station', 'Storage-', ...
        'Orders/h', 'Gain', 't', 'Score', 'Reason');
for r = res
    fprintf('%-6s %-40s %-9s %8s %8s %9s %7s %6s %6s  %s\n', r.source, shorten(r.name, 40), r.verdict, ...
        num2s(r.stations, '%+d'), num2s(r.storage, '%.0f%%'), num2s(r.mean, '%.0f'), num2s(r.gain, '%+.1f%%'), ...
        num2s(r.t, '%.1f'), num2s(r.score, '%.1f'), r.why);
end
fprintf('\nScore = %% gain per unit of cost (1 extra station = 1, 5%% storage lost = 1, a move = 0.5).\n');
fprintf('Fair LLM-vs-rules check: compare proposals with the SAME number of extra stations.\n');
for k = unique([res(~isnan([res.stations])).stations])
    for src = {'rules', 'LLM'}
        m = strcmp({res.source}, src{1}) & [res.stations] == k & ~isnan([res.gain]);
        if any(m)
            fprintf('  %+d station(s), best %-5s: %+.1f%%\n', k, src{1}, max([res(m).gain]));
        end
    end
end
T = struct2table(rmfield(res(:), {'W'}));
writetable(T, fullfile('results', 'step9_proposals.csv'));

%% 5. Plot (in src/plot_step9.m, so it can be redrawn without re-simulating:
%  plot_step9(res, D, base, W0) after a run)
plot_step9(res, D, base, W0);
fprintf('\nSaved results/step9_analyst.png, step9_proposals.csv and step9_prompt.txt\n');

function s = num2s(x, fmt)
    if isnan(x), s = '-'; else, s = sprintf(fmt, x); end
end
function s = shorten(s, n)
    if numel(s) > n, s = [s(1:n-3) '...']; end
end
