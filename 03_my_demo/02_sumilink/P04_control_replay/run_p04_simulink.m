function trace = run_p04_simulink(outputFolder, compiler)
arguments
    outputFolder (1,1) string = fullfile(fileparts(mfilename('fullpath')), "results")
    compiler (1,1) string = "gcc"
end

dt = 1e-4;
n = 112;
time = (0:n-1)' * dt;
reset = zeros(n,1);
reset([1 111]) = 1;
loops = ones(n,1);
loops(17:32) = 3;
loops(33:88) = 7;
loops(89:90) = [5; 0];
posRef = 0.25 * ones(n,1);
posRef(35:end) = -0.25;
zerosN = zeros(n,1);
inputs = table(time, reset, loops, 0.1*ones(n,1), 0.2*ones(n,1), ...
    ones(n,1), posRef, zerosN, zerosN, zerosN, zerosN, zerosN, zerosN, 24*ones(n,1), ...
    'VariableNames', {'time_s','reset','enabled_loops','id_ref_A','iq_ref_A', ...
    'speed_ref_rad_s','position_ref_rad','ia_A','ib_A','ic_A','electrical_rad', ...
    'speed_rad_s','position_rad','bus_V'});
config = array2table([1 1 1 1 0.5 1 2 1 3], ...
    'VariableNames', {'kp_id','ki_id','kp_iq','ki_iq','kp_speed','ki_speed', ...
    'kp_position','current_limit_A','speed_limit_rad_s'});

model = 'P04_Control_Replay';
assert(~bdIsLoaded(model), 'Close P04_Control_Replay before regenerating it.');
new_system(model);
cleanup = onCleanup(@() close_system(model, 0)); %#ok<NASGU>
set_param(model, 'Solver', 'FixedStepDiscrete', 'FixedStep', num2str(dt,17), ...
    'StopTime', num2str(time(end),17), 'ReturnWorkspaceOutputs', 'on');
workspace = get_param(model, 'ModelWorkspace');
assignin(workspace, 'p04_commands', [time table2array(inputs(:,2:end))]);
add_log_path(model, 'Commands', 'p04_commands', 'command_log', 45);

% 先按模型时钟生成输入序列，再用同一时钟播放 C 输出。
scheduled = sim(model).command_log;
inputs.time_s = scheduled.time;
inputs{:,2:end} = scheduled.signals.values;
executable = build_p04_replay(outputFolder, compiler);
trace = run_p04_replay(executable, config, inputs, outputFolder);

assignin(workspace, 'p04_c_trace', [trace.time_s table2array(trace(:,2:end))]);
add_log_path(model, 'CTrace', 'p04_c_trace', 'trace_log', 135);
played = sim(model).trace_log;
assert(max(abs(played.time-trace.time_s)) < 1e-12, 'Simulink replay timestamp mismatch.');
assert(isequaln(played.signals.values, table2array(trace(:,2:end))), ...
    'Simulink replay values differ from C trace.');
assert(isequal(trace.active_loops([1 17 33 89 90 91 111]), [1;3;7;7;0;1;1]));
assert(isequal(trace.control_tick([1 17 33 89 90 91 110 111 112]), ...
    [1;1;1;56;0;1;20;1;2]));
assert(isequal(find(trace.valid == 0), [89;90]) && all(isnan(trace.duty_a([89 90]))));
assert(all(abs(trace.iq_target_A([1 17 33]) - [0.2;0.501;0.2505]) < 1e-6));
assert(all(trace.speed_target_rad_s(33:82) == 0.5) && trace.speed_target_rad_s(83) == -0.5);
assert(isequaln(trace{1:2,4:end}, trace{111:112,4:end}), 'Explicit reset changed the first two steps.');

save_system(model, fullfile(outputFolder, [model '.slx']));
fprintf('P04 PASS: %d samples, %.0f us per step, 3 loop combinations, reset and timestamp replay.\n', ...
    height(trace), 1e6 * dt);
end

function add_log_path(model, label, variable, log, y)
source = [model '/' label];
sink = [model '/' label 'Log'];
add_block('simulink/Sources/From Workspace', source, 'VariableName', variable, ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', '0.0001', 'Position', [45 y 180 y+35]);
add_block('simulink/Sinks/To Workspace', sink, 'VariableName', log, ...
    'SaveFormat', 'Structure With Time', 'Position', [255 y 385 y+35]);
add_line(model, [label '/1'], [label 'Log/1']);
end
