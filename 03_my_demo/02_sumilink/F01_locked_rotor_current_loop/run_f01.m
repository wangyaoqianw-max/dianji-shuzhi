function trace = run_f01()
% Build and run the F01 fixed-angle, zero-speed current loop.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
result = fullfile(folder, 'results');
if ~isfolder(result)
    mkdir(result);
end

cfg.Ts = 100e-6;
cfg.R = 0.44/2;
cfg.L = 230.77e-6/2;
cfg.bus = 24;
cfg.design_hz = 333.33;
cfg.kp = 2*pi*cfg.design_hz*cfg.L;
cfg.ki = 2*pi*cfg.design_hz*cfg.R;
cfg.a = exp(-cfg.R*cfg.Ts/cfg.L);
cfg.b = (1-cfg.a)/cfg.R;

firmware = fullfile(folder, '..', '..', '03_firmware', 'G431_FOC');
foc = fullfile(firmware, '04_implementation', 'impl_middleware', 'impl_foc');
control = fullfile(foc, 'foc_control');
algorithm = fullfile(foc, 'foc_algorithm');
board = fullfile(firmware, '03_platform', 'platform_common');
clear f01_controller
mex('-silent', '-outdir', folder, ['-I' fullfile(matlabroot, 'simulink', 'include')], ...
    ['-I' control], ['-I' algorithm], ['-I' board], ...
    fullfile(folder, 'f01_controller.c'), fullfile(control, 'foc_control.c'), ...
    fullfile(algorithm, 'foc_algorithm.c'));

model = 'F01_Locked_Rotor_Current_Loop';
modelFile = fullfile(folder, [model '.slx']);
if bdIsLoaded(model)
    close_system(model, 0);
end
if isfile(modelFile)
    load_system(modelFile);
    Simulink.BlockDiagram.deleteContents(model);
else
    new_system(model);
end
cleanupModel = onCleanup(@() close_system(model, 0));
num = @(x) mat2str(x, 17);
set_param(model, 'Solver', 'FixedStepDiscrete', 'FixedStep', num(cfg.Ts), ...
    'StopTime', '0.02', 'ReturnWorkspaceOutputs', 'on');
add_block('simulink/Sources/Step', [model '/dq reference'], ...
    'Time', '0.002', 'Before', '[0;0]', 'After', '[0;0.1]', ...
    'SampleTime', num(cfg.Ts), 'Position', [35 68 115 100]);
add_block('simulink/User-Defined Functions/S-Function', [model '/C current control'], ...
    'FunctionName', 'f01_controller', 'Parameters', ...
    sprintf('%.17g,%.17g,%.17g', cfg.kp, cfg.ki, cfg.bus), ...
    'Position', [190 62 310 117]);
voltageGain = cfg.bus * [2/3 -1/3 -1/3; 0 1/sqrt(3) -1/sqrt(3)];
add_block('simulink/Math Operations/Gain', [model '/Duty to dq voltage'], ...
    'Gain', num(voltageGain), 'Multiplication', 'Matrix(K*u)', ...
    'Position', [360 68 485 106]);
add_block('simulink/Discrete/Unit Delay', [model '/Apply on next tick'], ...
    'InitialCondition', '[0;0]', 'SampleTime', num(cfg.Ts), ...
    'Position', [530 68 640 106]);
add_block('simulink/Discrete/Discrete State-Space', [model '/Locked rotor RL'], ...
    'A', num(cfg.a*eye(2)), 'B', num(cfg.b*eye(2)), 'C', 'eye(2)', ...
    'D', 'zeros(2)', 'X0', '[0;0]', 'SampleTime', num(cfg.Ts), ...
    'Position', [695 65 820 110]);
add_line(model, 'dq reference/1', 'C current control/1', 'autorouting', 'on');
add_line(model, 'C current control/1', 'Duty to dq voltage/1', 'autorouting', 'on');
add_line(model, 'Duty to dq voltage/1', 'Apply on next tick/1', 'autorouting', 'on');
add_line(model, 'Apply on next tick/1', 'Locked rotor RL/1', 'autorouting', 'on');
add_line(model, 'Locked rotor RL/1', 'C current control/2', 'autorouting', 'on');
add_block('simulink/Sinks/Scope', [model '/Current scope'], ...
    'NumInputPorts', '2', 'Position', [880 150 930 202]);
add_line(model, 'dq reference/1', 'Current scope/1', 'autorouting', 'on');
add_line(model, 'Locked rotor RL/1', 'Current scope/2', 'autorouting', 'on');

logs = {
    'reference', 'dq reference/1', [45 165 145 190];
    'duty', 'C current control/1', [200 215 310 240];
    'commanded', 'Duty to dq voltage/1', [355 165 475 190];
    'applied', 'Apply on next tick/1', [530 165 640 190];
    'current', 'Locked rotor RL/1', [695 165 810 190];
};
for k = 1:size(logs, 1)
    name = logs{k, 1};
    add_block('simulink/Sinks/To Workspace', [model '/' name], ...
        'VariableName', name, 'SaveFormat', 'Timeseries', 'Position', logs{k, 3});
    add_line(model, logs{k, 2}, [name '/1'], 'autorouting', 'on');
end
out = sim(model);
t = out.current.Time;
ref = out.reference.Data;
current = out.current.Data;
duty = out.duty.Data;
applied = out.applied.Data;
commanded = out.commanded.Data;
assert(numel(t) == 201 && all(abs(diff(t)-cfg.Ts) < 1e-12), 'Unexpected sample grid.');
assert(isequal(t, out.reference.Time, out.duty.Time, out.commanded.Time, out.applied.Time));
assert(all(isfinite(duty), 'all') && all(duty >= 0 & duty <= 1, 'all'));
assert(max(abs(applied(2:end,:) - commanded(1:end-1,:)), [], 'all') < 1e-12);
residual = current(2:end,:) - cfg.a*current(1:end-1,:) - cfg.b*applied(1:end-1,:);
assert(max(abs(residual), [], 'all') < 1e-12, 'RL recurrence mismatch.');
assert(max(abs(current(t < 0.002,:)), [], 'all') < 1e-8);
assert(max(abs(current(:,1))) < 1e-6 && abs(current(end,2)-0.1) < 1e-4);

trace = array2table([t ref current commanded applied duty], 'VariableNames', ...
    {'time_s','id_ref_A','iq_ref_A','id_A','iq_A','ud_cmd_V','uq_cmd_V', ...
     'ud_applied_V','uq_applied_V','duty_a','duty_b','duty_c'});
writetable(trace, fullfile(result, 'trace.csv'));
writetable(struct2table(cfg), fullfile(result, 'parameters.csv'));
save_system(model, modelFile);

fig = figure('Visible', 'off');
cleanupFigure = onCleanup(@() close(fig));
tiledlayout(2,1);
nexttile;
plot(t*1e3, [ref(:,2) current(:,2) current(:,1)], 'LineWidth', 1.2);
grid on; ylabel('Current (A)'); legend('Iq reference','Iq','Id', 'Location','best');
nexttile;
stairs(t*1e3, [commanded(:,2) applied(:,2)], 'LineWidth', 1.2);
grid on; xlabel('Time (ms)'); ylabel('Voltage (V)');
legend('Uq commanded','Uq applied', 'Location','best');
exportgraphics(fig, fullfile(result, 'current_loop.png'), 'Resolution', 160);
fprintf('F01 passed: %d samples, Iq final %.6f A, max |Id| %.3g A, peak Iq %.6f A\n', ...
    numel(t), current(end,2), max(abs(current(:,1))), max(current(:,2)));
end
