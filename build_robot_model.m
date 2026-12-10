function build_robot_model(mdl)
%BUILD_ROBOT_MODEL Builds the Simulink + Stateflow model of one warehouse robot.
%   build_robot_model('robot_sim')
%
%   Blocks:
%     Logic       Stateflow chart: Idle -> ToPick -> Picking -> ToPack -> Packing
%                 -> (ToCharger -> Charging when the battery is low) -> ...
%     Navigator   MATLAB Function: plans a path with A* when the goal changes,
%                 then follows it with a Pure Pursuit controller -> v, w commands
%     Dynamics    MATLAB Function: differential-drive kinematics + motor lag +
%                 acceleration and wheel-speed limits
%     State       Integrator: [x y heading v w]
%     Battery     drain while driving/idle, charge at the charger
if nargin < 1, mdl = 'robot_sim'; end
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
load_system('sflib');

Ts = '0.05';      % controller / chart sample time (s)
set_param(mdl, 'Solver', 'ode4', 'FixedStep', Ts, 'StopTime', 'Tsim');

blk = @(name) [mdl '/' name];

% ------------------------------------------------------------------ blocks
add_block('sflib/Chart', blk('Logic'), 'Position', [330 60 480 160]);
add_block('simulink/User-Defined Functions/MATLAB Function', blk('Navigator'), 'Position', [330 230 480 330]);
add_block('simulink/User-Defined Functions/MATLAB Function', blk('Dynamics'),  'Position', [560 230 700 330]);
add_block('simulink/Continuous/Integrator', blk('State'), 'Position', [770 260 810 300], ...
          'InitialCondition', 'x0');
add_block('simulink/Discrete/Zero-Order Hold', blk('Sample'), 'Position', [230 265 260 295], 'SampleTime', Ts);
add_block('simulink/Discrete/Unit Delay', blk('Delay'), 'Position', [560 110 590 140], ...
          'SampleTime', Ts, 'InitialCondition', '0');
add_block('simulink/User-Defined Functions/MATLAB Function', blk('BatteryRate'), 'Position', [560 400 700 460]);
add_block('simulink/Continuous/Integrator', blk('Battery'), 'Position', [770 410 810 450], ...
          'InitialCondition', 'battery0', 'LimitOutput', 'on', ...
          'UpperSaturationLimit', '100', 'LowerSaturationLimit', '0');
add_block('simulink/Sinks/To Workspace', blk('LogState'),   'Position', [880 260 960 290], ...
          'VariableName', 'stateLog',   'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', blk('LogBattery'), 'Position', [880 415 960 445], ...
          'VariableName', 'batteryLog', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', blk('LogMode'),    'Position', [560 30 640 60], ...
          'VariableName', 'modeLog',    'SaveFormat', 'Timeseries');

% ----------------------------------------------------- MATLAB Function code
setCode(mdl, 'Navigator', navigatorCode());
setCode(mdl, 'Dynamics', dynamicsCode());
setCode(mdl, 'BatteryRate', batteryCode());

% ------------------------------------------------------------ Stateflow chart
buildChart(mdl);

% ------------------------------------------------------------------- wiring
% Navigator(pose, goal) -> [v, w, atGoal]
% Dynamics(state, vcmd, wcmd) -> dstate
% BatteryRate(state, charging) -> dBattery
% Logic(atGoal, battery) -> [goal, mode, charging]
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
L('State/1', 'Sample/1');
L('Sample/1', 'Navigator/1');
L('Logic/1', 'Navigator/2');
L('Navigator/1', 'Dynamics/2');
L('Navigator/2', 'Dynamics/3');
L('Navigator/3', 'Delay/1');
L('Delay/1', 'Logic/1');
L('State/1', 'Dynamics/1');
L('Dynamics/1', 'State/1');
L('State/1', 'LogState/1');
L('State/1', 'BatteryRate/1');
L('Logic/3', 'BatteryRate/2');
L('BatteryRate/1', 'Battery/1');
L('Battery/1', 'Logic/2');
L('Battery/1', 'LogBattery/1');
L('Logic/2', 'LogMode/1');

save_system(mdl);
fprintf('Built and saved %s.slx\n', mdl);
end

% =========================================================================
function setCode(mdl, name, code)
rt = sfroot;
m  = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', mdl);
b  = m.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/' name]);
b.Script = code;
end

function buildChart(mdl)
rt = sfroot;
m  = rt.find('-isa', 'Simulink.BlockDiagram', 'Name', mdl);
ch = m.find('-isa', 'Stateflow.Chart', 'Path', [mdl '/Logic']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = '0.05';

% Data: inputs first (ports 1-2), then outputs (ports 1-3)
mkData(ch, 'atGoal',   'Input',  'boolean');
mkData(ch, 'battery',  'Input',  'double');
mkData(ch, 'goal',     'Output', 'double');
mkData(ch, 'mode',     'Output', 'double');
mkData(ch, 'charging', 'Output', 'double');

% States (mode numbers are what gets logged)
w = 150; h = 80;
S.Idle      = mkState(ch, 'Idle',      sprintf('Idle\nentry: mode = 1; goal = 0; charging = 0;'),      [ 40  40 w h]);
S.ToPick    = mkState(ch, 'ToPick',    sprintf('ToPick\nentry: mode = 2; goal = 1; charging = 0;'),    [260  40 w h]);
S.Picking   = mkState(ch, 'Picking',   sprintf('Picking\nentry: mode = 3; goal = 0;'),                 [480  40 w h]);
S.ToPack    = mkState(ch, 'ToPack',    sprintf('ToPack\nentry: mode = 4; goal = 2;'),                  [480 200 w h]);
S.Packing   = mkState(ch, 'Packing',   sprintf('Packing\nentry: mode = 5; goal = 0;'),                 [260 200 w h]);
S.ToCharger = mkState(ch, 'ToCharger', sprintf('ToCharger\nentry: mode = 6; goal = 3;'),               [ 40 200 w h]);
S.Charging  = mkState(ch, 'Charging',  sprintf('Charging\nentry: mode = 7; goal = 0; charging = 1;'),  [ 40 360 w h]);

% Default transition into Idle
t = Stateflow.Transition(ch);
t.Destination = S.Idle;
t.DestinationOClock = 0;
t.SourceEndpoint = t.DestinationEndpoint - [0 30];
t.Midpoint       = t.DestinationEndpoint - [0 15];

% Job cycle (conditions are mutually exclusive, so priority never matters)
mkTrans(ch, S.Idle,      S.ToPick,    '[battery >= 30]');
mkTrans(ch, S.Idle,      S.ToCharger, '[battery < 30]');
mkTrans(ch, S.ToPick,    S.Picking,   '[atGoal]');
mkTrans(ch, S.Picking,   S.ToPack,    'after(3,sec)');
mkTrans(ch, S.ToPack,    S.Packing,   '[atGoal]');
mkTrans(ch, S.Packing,   S.ToPick,    'after(10,sec)[battery >= 30]');
mkTrans(ch, S.Packing,   S.ToCharger, 'after(10,sec)[battery < 30]');
mkTrans(ch, S.ToCharger, S.Charging,  '[atGoal]');
mkTrans(ch, S.Charging,  S.ToPick,    '[battery >= 90]');
end

function d = mkData(ch, name, scope, type)
d = Stateflow.Data(ch);
d.Name = name;  d.Scope = scope;  d.DataType = type;
if strcmp(scope, 'Output'), d.Props.InitialValue = '0'; end
end

function s = mkState(ch, ~, label, pos)
s = Stateflow.State(ch);
s.LabelString = label;
s.Position = pos;
end

function t = mkTrans(ch, a, b, label)
t = Stateflow.Transition(ch);
t.Source = a;  t.Destination = b;  t.LabelString = label;
end

% =========================================================================
function c = navigatorCode()
c = strjoin({
'function [v, w, atGoal] = Navigator(pose, goal)'
'%NAVIGATOR Plan with A* when the goal changes, then follow the path with'
'% Pure Pursuit: steer towards a point L metres ahead on the path.'
'coder.extrinsic(''plan_helper'');'
'persistent P n k lastGoal'
'if isempty(P), P = zeros(400,2); n = 0; k = 1; lastGoal = -1; end'
'v = 0; w = 0; atGoal = false;'
''
'if goal ~= lastGoal                     % new goal from the Stateflow chart'
'    lastGoal = goal;'
'    n = 0;'
'    if goal > 0'
'        Pn = zeros(400,2); nn = 0;'
'        [Pn, nn] = plan_helper(goal, pose(1), pose(2));'
'        P = Pn; n = nn; k = 1;'
'    end'
'end'
'if goal == 0 || n == 0, return; end'
''
'L = 0.8;  vmax = 1.0;  wmax = 2.0;     % lookahead (m), max speed (m/s), max turn rate (rad/s)'
'x = pose(1); y = pose(2); th = pose(3);'
'while k < n && hypot(P(k,1)-x, P(k,2)-y) < L   % move the target point along the path'
'    k = k + 1;'
'end'
'dEnd = hypot(P(n,1)-x, P(n,2)-y);'
'if dEnd < 0.15, atGoal = true; return; end'
'alpha = atan2(P(k,2)-y, P(k,1)-x) - th;        % angle to the target point'
'alpha = atan2(sin(alpha), cos(alpha));'
'if abs(alpha) > pi/3'
'    w = wmax * sign(alpha);                   % sharp corner: turn on the spot'
'else'
'    v = min(vmax, 1.2*dEnd);                  % slow down near the goal'
'    w = max(-wmax, min(wmax, 2*v*sin(alpha)/L));  % Pure Pursuit curvature'
'end'
}, newline);
end

function c = dynamicsCode()
c = strjoin({
'function dstate = Dynamics(state, vcmd, wcmd)'
'%DYNAMICS Differential-drive robot. state = [x; y; heading; v; w]'
'%   Motors follow the commands with a first-order lag, limited by'
'%   acceleration and by the maximum wheel speed.'
'b    = 0.5;    % distance between wheels (m)'
'vWh  = 1.2;    % max wheel speed (m/s)'
'tau  = 0.25;   % motor time constant (s)'
'aMax = 1.0;    % max linear acceleration (m/s^2)'
'alMax = 4.0;   % max angular acceleration (rad/s^2)'
''
'% Wheel-speed limit: scale both wheels down together if either is too fast'
'vl = vcmd - wcmd*b/2;  vr = vcmd + wcmd*b/2;'
's = max([1, abs(vl)/vWh, abs(vr)/vWh]);'
'vcmd = vcmd/s;  wcmd = wcmd/s;'
''
'v = state(4);  w = state(5);  th = state(3);'
'dv = max(-aMax,  min(aMax,  (vcmd - v)/tau));'
'dw = max(-alMax, min(alMax, (wcmd - w)/tau));'
'dstate = [v*cos(th); v*sin(th); w; dv; dw];'
}, newline);
end

function c = batteryCode()
c = strjoin({
'function dB = BatteryRate(state, charging)'
'%BATTERYRATE Battery change in % per second (accelerated so a full'
'% charge/discharge cycle fits in a 10-minute simulation).'
'idle   = 0.02;   % %/s just being switched on'
'perMps = 0.12;   % extra %/s per m/s of speed'
'charge = 1.0;    % %/s on the charger'
'dB = -(idle + perMps*abs(state(4))) + charge*charging;'
}, newline);
end
