function run_e04_simulink()
folder = fileparts(mfilename('fullpath'));
inputs = readtable(fullfile(folder,'inputs.csv'));
firmware = readtable(fullfile(folder,'firmware.csv'));
assert(isequal(inputs.case_id,firmware.case_id),'Case IDs differ.');
values = double(single(table2array(inputs(:,2:end))));
sample_index = (0:height(inputs)-1)';
model = 'E04_FOC_Comparison';
if bdIsLoaded(model)
    close_system(model,0);
end
new_system(model);
cleanup = onCleanup(@() close_system(model,0)); %#ok<NASGU>
set_param(model,'Solver','FixedStepDiscrete','FixedStep','1', ...
    'StopTime',string(sample_index(end)),'ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[model '/SharedInput'], ...
    'VariableName','e04_inputs','Interpolate','off','OutputAfterFinalValue','Holding final value', ...
    'SampleTime','1', ...
    'Position',[40 65 145 100]);
add_block('simulink/User-Defined Functions/MATLAB Function',[model '/FOCReference'], ...
    'Position',[210 55 340 110]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',[model '/FOCReference']);
chart.Script = fileread(fullfile(folder,'e04_reference.m'));
add_block('simulink/Sinks/To Workspace',[model '/RecordedOutputs'], ...
    'VariableName','e04_outputs','SaveFormat','Array','Position',[405 65 530 100]);
add_line(model,'SharedInput/1','FOCReference/1');
add_line(model,'FOCReference/1','RecordedOutputs/1');

model_workspace = get_param(model,'ModelWorkspace');
assignin(model_workspace,'e04_inputs',[sample_index values]);
save_system(model,fullfile(folder,[model '.slx']));
out = sim(model);
y = out.e04_outputs;
if ndims(y) == 3
    y = reshape(y,[],size(y,3))';
end
assert(isequal(size(y),[height(inputs),width(firmware)-1]),'Unexpected simulation output size.');
names = firmware.Properties.VariableNames(2:end);
errors = abs(y-table2array(firmware(:,2:end)));
assert(all(errors(:,end)==0),'SVPWM validity mismatch.');
assert(all(errors(:)<1e-5),'An output differs by at least 1e-5.');

comparison = inputs;
for k = 1:numel(names)
    comparison.([names{k} '_sim']) = y(:,k);
    comparison.([names{k} '_c']) = firmware.(names{k});
    comparison.([names{k} '_abs_error']) = errors(:,k);
end
writetable(comparison,fullfile(folder,'comparison.csv'));
max_error = table(string(names(:)),max(errors,[],1)', ...
    'VariableNames',{'output','max_absolute_error'});
writetable(max_error,fullfile(folder,'max_error.csv'));
disp(max_error);
fprintf('E04 PASS: %d cases, maximum absolute error %.9g\n',height(inputs),max(errors(:)));
end
