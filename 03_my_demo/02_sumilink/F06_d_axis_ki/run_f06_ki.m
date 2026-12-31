function run_f06_ki()
folder = fileparts(mfilename('fullpath'));
f01 = fullfile(folder, '..', 'F01_locked_rotor_current_loop');
addpath(f01);
model = 'F01_Locked_Rotor_Current_Loop';
load_system(fullfile(f01, [model '.slx']));
cleanup = onCleanup(@() close_system(model, 0));
ts = 100e-6;
kis = [138.230 110.584 82.938 55.292];
traces = cell(numel(kis), 1);
metrics = zeros(numel(kis), 5);
fig = figure('Visible', 'off');
hold on;
for k = 1:numel(kis)
    in = Simulink.SimulationInput(model);
    in = in.setModelParameter('StopTime', '0.1999', 'FixedStep', '0.0001');
    set_param([model '/dq reference'], 'Time', '0.1', 'Before', '[0.1;0]', 'After', '[0.5;0]');
    in = in.setBlockParameter([model '/C current control'], ...
        'Parameters', sprintf('0.0725,%.6f,24', kis(k)));
    out = sim(in);
    t = out.current.Time;
    id = out.current.Data(:,1);
    iq = out.current.Data(:,2);
    assert(max(abs(iq)) < 1e-6, 'The ideal locked rotor model must hold Iq at zero.');
    t_ms = (t(t >= 0.1) - 0.1)*1000;
    post = id(t >= 0.1);
    enter = find(abs(post-0.5) > 0.020, 1, 'last');
    settle = 0;
    if ~isempty(enter)
        settle = enter*ts*1000;
    end
    metrics(k,:) = [kis(k), t_ms(find(post >= 0.46, 1))-t_ms(find(post >= 0.14, 1)), ...
        (max(post)-0.5)/0.4*100, settle, (mean(post(end-249:end))-0.5)*1000];
    traces{k} = table(repmat(kis(k),numel(t),1), (t-0.1)*1000, id, iq, ...
        'VariableNames', {'Ki','time_ms','Id_A','Iq_A'});
    plot(t_ms, post, 'DisplayName', sprintf('Ki %.3f', kis(k)));
end
writetable(vertcat(traces{:}), fullfile(folder,'sim_trace.csv'));
writetable(array2table(metrics, 'VariableNames', ...
    {'Ki','Rise_ms','Overshoot_pct','Settling20mA_ms','TailError_mA'}), ...
    fullfile(folder,'sim_metrics.csv'));
yline(0.5, '--', 'DisplayName', 'Reference');
grid on; xlabel('Time after step (ms)'); ylabel('Id (A)'); xlim([0 30]);
legend('Location','best');
exportgraphics(fig, fullfile(folder,'sim_compare.png'), 'Resolution',160);
close(fig);
disp(metrics);
end
