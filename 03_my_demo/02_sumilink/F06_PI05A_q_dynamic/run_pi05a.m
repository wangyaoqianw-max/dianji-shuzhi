function run_pi05a()
% Derive from F01: retain the firmware-C controller, duty map and delay.
folder = fileparts(mfilename('fullpath'));
addpath(folder);
f01 = fullfile(folder,'..','F01_locked_rotor_current_loop');
firmware = fullfile(folder,'..','..','03_firmware','G431_FOC');
foc = fullfile(firmware,'04_implementation','impl_middleware','impl_foc');
control = fullfile(foc,'foc_control');
algorithm = fullfile(foc,'foc_algorithm');
board = fullfile(firmware,'03_platform','platform_common');
mex('-silent','-outdir',folder,['-I' fullfile(matlabroot,'simulink','include')], ...
    ['-I' control],['-I' algorithm],['-I' board],fullfile(folder,'pi05a_controller.c'), ...
    fullfile(control,'foc_control.c'),fullfile(algorithm,'foc_algorithm.c'));

model = 'F06_PI05A_Free_Q';
f01Name = 'F01_Locked_Rotor_Current_Loop';
load_system(fullfile(f01,[f01Name '.slx']));
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
set_param(model,'Solver','FixedStepDiscrete','FixedStep','0.0001','StopTime','0.060', ...
    'ReturnWorkspaceOutputs','on');
for name = ["C current control","Duty to dq voltage","Apply on next tick"]
    add_block(f01Name+"/"+name,model+"/"+name);
end
close_system(f01Name,0);
set_param(model+"/C current control",'FunctionName','pi05a_controller', ...
    'Parameters','0.0725,110.584,0.0725,138.230,24');
add_block('simulink/Sources/Step',model+"/Turn on",'Time','0.005','Before','0','After','1','SampleTime','0.0001');
add_block('simulink/Sources/Step',model+"/Turn off",'Time','stopTime','Before','0','After','1','SampleTime','0.0001');
add_block('simulink/Math Operations/Sum',model+"/Enable",'Inputs','+-');
add_block('simulink/Math Operations/Gain',model+"/Iq target",'Gain','[0;amplitude]');
add_block('simulink/Discrete/Unit Delay',model+"/Mechanical and electrical state",'InitialCondition','zeros(4,1)', ...
    'SampleTime','0.0001');
add_block('simulink/Signal Attributes/Rate Transition',model+"/Encoder 1 kHz", ...
    'OutPortSampleTime','0.001','Integrity','off','Deterministic','off');
add_block('simulink/Signal Attributes/Rate Transition',model+"/Angle held at control rate", ...
    'OutPortSampleTime','0.0001','Integrity','off','Deterministic','off');
add_block('simulink/Sources/Constant',model+"/Plant assumptions",'Value','plantParameters');
add_block('simulink/User-Defined Functions/MATLAB Function',model+"/FOC coordinates");
add_block('simulink/User-Defined Functions/MATLAB Function',model+"/Free PMSM");
rt = sfroot;
c = rt.find('-isa','Stateflow.EMChart','Path',model+"/FOC coordinates");
c.Script = strjoin(["function [dq,delta] = f(x,encoder)"; ...
    "theta = round(encoder(4)*16384/(2*pi))*2*pi/16384;"; ...
    "delta = 14*(x(4)-theta);"; ...
    "dq = [cos(delta)*x(1)-sin(delta)*x(2);sin(delta)*x(1)+cos(delta)*x(2)];";"end"],newline);
p = rt.find('-isa','Stateflow.EMChart','Path',model+"/Free PMSM");
p.Script = strjoin(["function next = f(x,u,delta,enable,p)"; ...
    "Ts=1e-4; R=0.22; L=115.385e-6; Kt=p(1); J=p(2); Tc=p(3); Tsf=p(4); B=p(5);"; ...
    "wm=x(3); Te=Kt*x(2)*enable;"; ...
    "if abs(wm)<1e-8 && abs(Te)<=Tsf, wn=0;"; ...
    "else"; ...
    "    direction=sign(wm); if direction==0, direction=sign(Te); end"; ...
    "    wn=wm+Ts*(Te-Tc*direction-B*wm)/J;"; ...
    "    if wn*wm<0 && abs(Te)<=Tsf, wn=0; end"; ...
    "end"; ...
    "if enable>0"; ...
    "    ud=cos(delta)*u(1)+sin(delta)*u(2); uq=-sin(delta)*u(1)+cos(delta)*u(2);"; ...
    "    we=14*wm; psi=Kt/(1.5*14);"; ...
    "    e=[ud+we*L*x(2);uq-we*(L*x(1)+psi)];"; ...
    "    a=exp(-R*Ts/L); curr=a*x(1:2)+(1-a)*e/R;"; ...
    "else"; ...
    "    curr=zeros(2,1);"; ...
    "end"; ...
    "next=[curr;wn;x(4)+Ts*(wm+wn)/2];";"end"],newline);
wires = ["Turn on/1","Enable/1";"Turn off/1","Enable/2";"Enable/1","Iq target/1"; ...
    "Iq target/1","C current control/1";"FOC coordinates/1","C current control/2"; ...
    "C current control/1","Duty to dq voltage/1";"Duty to dq voltage/1","Apply on next tick/1"; ...
    "Mechanical and electrical state/1","Encoder 1 kHz/1";"Encoder 1 kHz/1","Angle held at control rate/1"; ...
    "Mechanical and electrical state/1","FOC coordinates/1";"Angle held at control rate/1","FOC coordinates/2"; ...
    "Mechanical and electrical state/1","Free PMSM/1";"Apply on next tick/1","Free PMSM/2"; ...
    "FOC coordinates/2","Free PMSM/3";"Enable/1","Free PMSM/4";"Plant assumptions/1","Free PMSM/5"; ...
    "Free PMSM/1","Mechanical and electrical state/1"];
for k=1:size(wires,1)
    add_line(model,wires(k,1),wires(k,2),'autorouting','on');
end
names = ["state","target","angle_error","dq_command"];
ports = ["Mechanical and electrical state/1","Iq target/1","FOC coordinates/2","Apply on next tick/1"];
for k=1:numel(names)
    add_block('simulink/Sinks/To Workspace',model+"/"+names(k),'VariableName',names(k),'SaveFormat','Timeseries');
    add_line(model,ports(k),names(k)+"/1",'autorouting','on');
end
Simulink.BlockDiagram.arrangeSystem(model);

% Scenario inputs are sensitivity assumptions. No motor-side Kt or J has been identified.
levels = [0.025 6;0.050 8;0.080 8;0.120 10];
kt = 0.075;
slope = [25 100 250]; % output acceleration / Iq for a frictionless constant current
scenarios = ["stiction","moderate","free_light"];
mu = [0.025 0.008 0]; % assumed breakaway current equivalent
kinetic = [0.0125 0.004 0];
metrics = {};
trace = {};
fig=figure('Visible','off');
tiledlayout(3,1);
ax1=nexttile; hold(ax1,'on'); grid(ax1,'on');
ax2=nexttile; hold(ax2,'on'); grid(ax2,'on');
ax3=nexttile; hold(ax3,'on'); grid(ax3,'on');
for level=1:size(levels,1)
    for j=1:numel(slope)
        for direction=[-1 1]
            J=kt/(8*slope(j));
            in = Simulink.SimulationInput(model);
            in = in.setVariable('amplitude',direction*levels(level,1));
            in = in.setVariable('stopTime',0.005+levels(level,2)/1000);
            in = in.setVariable('plantParameters',[kt J kt*kinetic(j) kt*mu(j) 1e-5]);
            out=sim(in);
            t=out.state.Time;
            x=as_rows(out.state);
            omega=x(:,3)/8;
            travel=x(:,4)*16384/(2*pi);
            angle=as_rows(out.angle_error)*180/pi;
            command=as_rows(out.dq_command);
            target=as_rows(out.target);
            assert(numel(t)==601 && all(isfinite(x),'all'));
            active=t>=0.005 & t<=0.005+levels(level,2)/1000+1e-10;
            metrics(end+1,:) = {level,char(scenarios(j)),direction,levels(level,1),levels(level,2),J, ...
                max(abs(x(:,2))),max(abs(omega(active))),max(abs(travel(active))),max(abs(travel)), ...
                max(abs(angle(active))),max(abs(x(:,1))),max(abs(command(:,2)))};
            trace{end+1}=array2table([repmat([level j direction],numel(t),1),(t-.005)*1000, ...
                target(:,2),x(:,1:2),omega,travel,angle,command], ...
                'VariableNames',{'Level','ScenarioIndex','Direction','Time_ms','IqRef_A','Id_A','Iq_A', ...
                'OutputSpeed_rad_s','MotorTravel_count','AngleHoldError_deg','Ud_V','Uq_V'});
            if j==3 && direction==1
                textLabel=sprintf('L%d %.0f mA / %g ms',level,1000*levels(level,1),levels(level,2));
                plot(ax1,(t-.005)*1000,x(:,2)*1000,'DisplayName',textLabel);
                plot(ax2,(t-.005)*1000,omega);
                plot(ax3,(t-.005)*1000,travel);
            end
        end
    end
end
writetable(cell2table(metrics,'VariableNames',{'Level','Scenario','Direction','Iq_A','Hold_ms', ...
    'AssumedJ_kgm2','PeakIq_A','PeakActiveOutputSpeed_rad_s','PeakActiveTravel_count', ...
    'Peak60msTravel_count','PeakActiveAngleHoldError_deg','PeakId_A','PeakUq_V'}), ...
    fullfile(folder,'sim_metrics.csv'));
writetable(vertcat(trace{:}),fullfile(folder,'sim_trace.csv'));
ylabel(ax1,'Iq (mA)'); legend(ax1,'Location','best');
ylabel(ax2,'Output speed (rad/s)'); ylabel(ax3,'Motor travel (count)'); xlabel(ax3,'Time after pulse start (ms)');
linkaxes([ax1,ax2,ax3],'x'); xlim(ax1,[-1 30]);
exportgraphics(fig,fullfile(folder,'sim_q_pulses.png'),'Resolution',160);
close(fig);
ws=get_param(model,'ModelWorkspace');
assignin(ws,'amplitude',0.025); assignin(ws,'stopTime',0.011);
assignin(ws,'plantParameters',[kt kt/(8*slope(3)) 0 0 1e-5]);
save_system(model,fullfile(folder,[model '.slx']));
end

function rows = as_rows(series)
n=numel(series.Time);
if series.IsTimeFirst
    rows=reshape(series.Data,n,[]);
else
    rows=reshape(series.Data,[],n).';
end
end
