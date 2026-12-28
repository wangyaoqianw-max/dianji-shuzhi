function run_f04()
folder = fileparts(mfilename('fullpath'));
addpath(fullfile(folder,'..','F02_small_current_tracking'));
run_current_validation(4);
end
