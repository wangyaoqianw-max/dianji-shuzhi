function run_f03()
folder = fileparts(mfilename('fullpath'));
addpath(fullfile(folder,'..','F02_small_current_tracking'));
run_current_validation(3);
end
