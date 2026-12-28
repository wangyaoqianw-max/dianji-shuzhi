function trace = run_p04_replay(executable, config, inputs, outputFolder)
arguments
    executable (1,1) string
    config table
    inputs table
    outputFolder (1,1) string
end

config = config(:, {'kp_id','ki_id','kp_iq','ki_iq','kp_speed','ki_speed', ...
    'kp_position','current_limit_A','speed_limit_rad_s'});
inputs = inputs(:, {'time_s','reset','enabled_loops','id_ref_A','iq_ref_A', ...
    'speed_ref_rad_s','position_ref_rad','ia_A','ib_A','ic_A','electrical_rad', ...
    'speed_rad_s','position_rad','bus_V'});
assert(height(config) == 1 && ~isempty(inputs), 'Expected one config row and at least one input row.');
assert(all(isfinite(table2array(inputs)), 'all'), 'Input samples must be finite.');
assert(all(ismember(inputs.reset, [0 1])), 'Reset must be 0 or 1.');
assert(all(inputs.enabled_loops >= 0 & inputs.enabled_loops <= 255 & ...
    inputs.enabled_loops == fix(inputs.enabled_loops)), 'Loop mask must be an unsigned byte.');
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
configFile = fullfile(outputFolder, "config.csv");
inputsFile = fullfile(outputFolder, "inputs.csv");
traceFile = fullfile(outputFolder, "trace.csv");
writetable(config, configFile);
writetable(inputs, inputsFile);
[status, message] = system(sprintf('"%s" "%s" "%s" "%s"', ...
    executable, configFile, inputsFile, traceFile));
assert(status == 0, 'P04 C replay failed:\n%s', message);
trace = readtable(traceFile);
assert(height(trace) == height(inputs) && ...
    max(abs(trace.time_s - inputs.time_s)) <= 1e-9 && ...
    isequal(trace.enabled_loops, inputs.enabled_loops) && ...
    isequal(trace.reset, inputs.reset), 'P04 replay rows do not match the input schedule.');
end
