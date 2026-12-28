function run_current_validation(stages)
% F02--F04 simulations with the original C core in the primary case.
arguments
    stages (1,:) double = 2:4
end
assert(all(ismember(stages, 2:4)));
source = fileparts(mfilename('fullpath'));
root = fileparts(source);
addpath(source);
firmware = fullfile(root, '..', '03_firmware', 'G431_FOC');
foc = fullfile(firmware, '04_implementation', 'impl_middleware', 'impl_foc');
control = fullfile(foc, 'foc_control');
algorithm = fullfile(foc, 'foc_algorithm');
clear f_current_controller
mex('-silent', '-outdir', source, ['-I' fullfile(matlabroot,'simulink','include')], ...
    ['-I' control], ['-I' algorithm], ...
    ['-I' fullfile(firmware,'03_platform','platform_common')], ...
    fullfile(source,'f_current_controller.c'), fullfile(control,'foc_control.c'), ...
    fullfile(algorithm,'foc_algorithm.c'));

ts = 1e-4;
r = 0.22;
l = 115.385e-6;
fc = 333.33;
kp = 2*pi*fc*l;
ki = 2*pi*fc*r;
flux = 0.012;
folders = ["F02_small_current_tracking","F03_voltage_saturation_recovery","F04_rotating_current_loop"];
names = ["F02_Small_Current_Tracking","F03_Voltage_Saturation","F04_Rotating_Current_Loop"];
for stage = stages
    folder = fullfile(root, folders(stage-1));
    results = fullfile(folder, 'results');
    if ~isfolder(results)
        mkdir(results);
    end
    model = char(names(stage-1));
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
    cleanup = onCleanup(@() close_system(model, 0));
    ws = get_param(model,'ModelWorkspace');
    assignin(ws,'Ts',ts);
    assignin(ws,'Kp',kp);
    assignin(ws,'Ki',ki);
    assignin(ws,'Stop',0.14);
    t = (0:1400)'*ts;
    ref = zeros(numel(t),2);
    bus = 24*ones(size(t));
    ref(t >= 0.02 & t < 0.04,2) = 0.2;
    ref(t >= 0.06 & t < 0.08,2) = -0.2;
    ref(t >= 0.10 & t < 0.12,1) = 0.15;
    policies = 0;
    speeds = 0;
    caseNames = "locked";
    if stage == 3
        ref(:,:) = 0;
        ref(t >= 0.02 & t < 0.06,:) = 0.8;
        ref(t >= 0.06 & t < 0.10,:) = -0.8;
        bus(t >= 0.04 & t < 0.08) = 0.24;
        policies = 0:2;
        caseNames = ["rollback","conditional","back_calculation"];
    elseif stage == 4
        speeds = [0 100 -100];
        caseNames = ["locked","forward","reverse"];
    end
    parameters = table(ts,r,l,fc,kp,ki,flux);
    writetable(parameters,fullfile(results,'parameters.csv'));
    metrics = table();
    traces = cell(numel(caseNames),1);
    configureCase(ws,t,ref,bus,0,0,ts,r,l,flux);
    buildModel(model);
    for k = 1:numel(caseNames)
        policy = policies(min(k,numel(policies)));
        omega = speeds(min(k,numel(speeds)));
        [trace, score] = runCase(model,ws,t,ref,bus,policy,omega,ts,r,l,flux,stage,caseNames(k));
        traces{k} = trace;
        metrics = [metrics; score]; %#ok<AGROW>
        writetable(trace,fullfile(results,caseNames(k) + ".csv"));
    end
    if stage == 4
        sweepFrequency(model,ws,results,ts,r,l,flux);
        assignin(ws,'Stop',t(end));
        configureCase(ws,t,ref,bus,0,speeds(2),ts,r,l,flux);
    else
        configureCase(ws,t,ref,bus,0,0,ts,r,l,flux);
    end
    writetable(metrics,fullfile(results,'metrics.csv'));
    save_system(model,modelFile);
    plotCases(traces,caseNames,stage,results);
    disp(metrics);
    fprintf('F%02d PASS (%d cases)\n',stage,numel(caseNames));
    clear cleanup
end
end

function buildModel(model)
set_param(model,'Solver','FixedStepDiscrete','FixedStep','Ts','StopTime','Stop');
set_param(model,'ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[model '/Scenario'], ...
    'VariableName','scenario','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'SampleTime','Ts','Position',[30 60 125 95]);
add_block('simulink/User-Defined Functions/S-Function',[model '/C current control'], ...
    'FunctionName','f_current_controller','Parameters','Kp,Ki,policy','Position',[180 56 300 105]);
add_block('simulink/Signal Routing/Selector',[model '/Select dq voltage'], ...
    'InputPortWidth','10','Indices','[1 2]','Position',[355 65 440 95]);
add_block('simulink/Discrete/Unit Delay',[model '/Next tick'], ...
    'InitialCondition','[0;0]','SampleTime','Ts','Position',[485 65 540 95]);
add_block('simulink/Sources/Constant',[model '/Affine input'], ...
    'Value','1','Position',[485 135 540 160]);
add_block('simulink/Signal Routing/Mux',[model '/Plant input'], ...
    'Inputs','2','Position',[580 69 585 156]);
add_block('simulink/Discrete/Discrete State-Space',[model '/dq motor'], ...
    'A','Ad','B','Bd','C','eye(2)','D','zeros(2,3)','X0','[0;0]', ...
    'SampleTime','Ts','Position',[640 75 745 125]);
add_block('simulink/Sinks/Scope',[model '/Current scope'], ...
    'Position',[815 80 860 120]);
links = {
    'Scenario/1','C current control/1';
    'C current control/1','Select dq voltage/1';
    'Select dq voltage/1','Next tick/1';
    'Next tick/1','Plant input/1';
    'Affine input/1','Plant input/2';
    'Plant input/1','dq motor/1';
    'dq motor/1','C current control/2';
    'dq motor/1','Current scope/1'};
for k = 1:size(links,1)
    add_line(model,links{k,1},links{k,2},'autorouting','on');
end
logs = {'command','Scenario/1',[30 200 140 230];
        'controller','C current control/1',[180 200 300 230];
        'voltage','Next tick/1',[450 200 560 230];
        'current','dq motor/1',[640 200 750 230]};
for k = 1:size(logs,1)
    name = logs{k,1};
    add_block('simulink/Sinks/To Workspace',[model '/' name], ...
        'VariableName',name,'SaveFormat','Timeseries','Position',logs{k,3});
    add_line(model,logs{k,2},[name '/1'],'autorouting','on');
end
end

function [ad,bd] = configureCase(ws,t,ref,bus,policy,omega,ts,r,l,flux)
a = [-r/l omega; -omega -r/l];
b = [eye(2)/l [0;-omega*flux/l]];
zoh = expm([a b; zeros(3,5)]*ts);
ad = zoh(1:2,1:2);
rotation = [cos(omega*ts) sin(omega*ts);-sin(omega*ts) cos(omega*ts)];
bd = zoh(1:2,3:5)*blkdiag(rotation,1);
assignin(ws,'Ad',ad);
assignin(ws,'Bd',bd);
assignin(ws,'policy',policy);
assignin(ws,'scenario',[t ref bus omega*t]);
end

function [trace,score] = runCase(model,ws,t,ref,bus,policy,omega,ts,r,l,flux,stage,label)
[ad,bd] = configureCase(ws,t,ref,bus,policy,omega,ts,r,l,flux);
out = sim(model);
i = out.current.Data;
v = out.voltage.Data;
c = out.controller.Data;
assert(max(abs(out.current.Time-t)) < 1e-12 && isequal(out.command.Data(:,1:3),[ref bus]));
assert(all(isfinite(c),'all') && all(isfinite(i),'all'));
assert(all(c(:,3:5) >= 0 & c(:,3:5) <= 1,'all'));
assert(max(vecnorm(c(:,1:2),2,2)-bus/sqrt(3)) < 1e-5);
assert(max(abs(v(2:end,:)-c(1:end-1,1:2)),[],'all') < 1e-12);
assert(max(abs(i(2:end,:)-i(1:end-1,:)*ad'-[v(1:end-1,:) ones(numel(t)-1,1)]*bd'),[],'all') < 1e-11);
sat = any(c(:,6:7),2);
settleSamples = abs(mod((0:numel(t)-1)',200)) >= 150;
steadyError = max(abs(i(settleSamples,:)-ref(settleSamples,:)),[],'all');
recovery_ms = NaN;
exit_ms = NaN;
if stage == 3
    assert(any(c(t >= 0.04 & t < 0.08,7)), 'DQ circle saturation not excited.');
    assert(~any(sat(t >= 0.09)) && max(abs(i(t >= 0.095 & t < 0.1,:)+0.8),[],'all') < 0.01);
    window = find(t >= 0.08 & t < 0.10);
    lastSat = find(sat(window),1,'last');
    if isempty(lastSat)
        exit_ms = 0;
    else
        exit_ms = (t(window(lastSat)+1)-0.08)*1e3;
    end
    lastOutside = find(max(abs(i(window,:)+0.8),[],2) > 0.01,1,'last');
    if isempty(lastOutside)
        recovery_ms = 0;
    else
        recovery_ms = (t(window(lastOutside)+1)-0.08)*1e3;
    end
    assert(recovery_ms < 15);
else
    assert(~any(sat) && steadyError < 0.002);
end
assert(max(abs(i(end,:))) < 0.002);
peakError = max(abs(i-ref),[],'all');
peakIdDuringIq = max(abs(i(t >= 0.02 & t < 0.10,1)));
score = table(label,omega,policy,steadyError,peakError,peakIdDuringIq, ...
    nnz(c(:,6)),nnz(c(:,7)),exit_ms,recovery_ms,'VariableNames', ...
    {'case_name','omega_e_rad_s','policy','steady_error_A','peak_tracking_error_A', ...
     'peak_id_during_iq_A','axis_limit_samples','circle_limit_samples','exit_ms','recovery_ms'});
trace = array2table([t ref i bus omega*t c v], 'VariableNames', ...
    {'time_s','id_ref_A','iq_ref_A','id_A','iq_A','bus_V','theta_e_rad', ...
     'ud_cmd_V','uq_cmd_V','duty_a','duty_b','duty_c','axis_limit','circle_limit', ...
     'svpwm_scale','id_integral_V','iq_integral_V','ud_held_V','uq_held_V'});
end

function plotCases(traces,names,stage,results)
fig = figure('Visible','off','Position',[100 100 1000 760]);
cleanup = onCleanup(@() close(fig));
tiledlayout(4,1);
fields = ["id_A","iq_A","uq_cmd_V","ud_cmd_V"];
if stage == 3
    fields(3:4) = ["circle_limit","iq_integral_V"];
end
for row = 1:numel(fields)
    nexttile; hold on; grid on;
    if row <= 2
        ref = ["id_ref_A","iq_ref_A"];
        stairs(1e3*traces{1}.time_s,traces{1}.(ref(row)),'k--','DisplayName','reference');
    end
    for k = 1:numel(traces)
        plot(1e3*traces{k}.time_s,traces{k}.(fields(row)),'DisplayName',replace(names(k),'_',' '));
    end
    ylabel(fields(row),'Interpreter','none');
    if row == 1
        legend('Location','best');
    end
end
xlabel('Time (ms)');
exportgraphics(fig,fullfile(results,'comparison.png'),'Resolution',150);
end

function sweepFrequency(model,ws,results,ts,r,l,flux)
freq = [20 50 100 200 300 400 500 700 1000]';
n = ceil(8./(freq*ts));
edges = [0;cumsum(n)];
t = (0:edges(end)-1)'*ts;
ref = zeros(numel(t),2);
for k = 1:numel(freq)
    idx = edges(k)+(1:n(k));
    ref(idx,2) = 0.05*sin(2*pi*freq(k)*(t(idx)-t(idx(1))));
end
assignin(ws,'Stop',t(end));
response = table();
for omega = [0 100]
    configureCase(ws,t,ref,24*ones(size(t)),0,omega,ts,r,l,flux);
    out = sim(model);
    feedback = out.current.Data;
    assert(max(abs(out.current.Time-t)) < 1e-12 && ...
        ~any(out.controller.Data(:,6:7),'all'));
    gain = zeros(size(freq));
    phase = gain;
    for k = 1:numel(freq)
        idx = edges(k)+(floor(n(k)/2)+1:n(k));
        phaseRad = 2*pi*freq(k)*t(idx);
        basis = [sin(phaseRad) cos(phaseRad) ones(size(phaseRad))];
        coef = basis \ [ref(idx,2) feedback(idx,2)];
        h = (coef(1,2)+1i*coef(2,2))/(coef(1,1)+1i*coef(2,1));
        gain(k) = 20*log10(abs(h));
        phase(k) = rad2deg(angle(h));
    end
    response = [response; table(repmat(omega,size(freq)),freq,gain,phase, ...
        'VariableNames',{'omega_e_rad_s','frequency_hz','gain_db','phase_deg'})]; %#ok<AGROW>
    sample = table(t,ref(:,2),feedback(:,2),'VariableNames',{'time_s','iq_ref_A','iq_A'});
    writetable(sample,fullfile(results,sprintf('sweep_%d_rad_s.csv',omega)));
end
writetable(response,fullfile(results,'frequency_response.csv'));
fig = figure('Visible','off');
cleanup = onCleanup(@() close(fig));
tiledlayout(2,1);
for k = 1:2
    nexttile; hold on; grid on; set(gca,'XScale','log');
    signal = response.gain_db;
    if k == 2
        signal = response.phase_deg;
    end
    semilogx(freq,signal(1:numel(freq)),'o-',freq,signal(numel(freq)+1:end),'s-');
    legend('Locked','100 electrical rad/s','Location','best');
    if k == 1
        ylabel('Magnitude (dB)'); yline(-3,'--');
    else
        ylabel('Phase (deg)'); xlabel('Frequency (Hz)');
    end
end
exportgraphics(fig,fullfile(results,'frequency_response.png'),'Resolution',150);
end
