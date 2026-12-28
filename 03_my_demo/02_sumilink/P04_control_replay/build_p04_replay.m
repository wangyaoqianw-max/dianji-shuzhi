function executable = build_p04_replay(outputFolder, compiler)
arguments
    outputFolder (1,1) string
    compiler (1,1) string = "gcc"
end

folder = string(fileparts(mfilename('fullpath')));
firmware = fullfile(folder, '..', '..', '03_firmware', 'G431_FOC');
foc = fullfile(firmware, '04_implementation', 'impl_middleware', 'impl_foc');
control = fullfile(foc, 'foc_control');
algorithm = fullfile(foc, 'foc_algorithm');
board = fullfile(firmware, '03_platform', 'platform_common');
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
outputFolder = string(fullfile(outputFolder));
executable = fullfile(outputFolder, "control_replay.exe");

quoted = @(value) '"' + string(value) + '"';
args = [quoted(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", ...
    "-I" + quoted(control), "-I" + quoted(algorithm), "-I" + quoted(board), ...
    quoted(fullfile(folder, "run_control_replay.c")), ...
    quoted(fullfile(control, "foc_control.c")), ...
    quoted(fullfile(algorithm, "foc_algorithm.c")), "-lm", "-o", quoted(executable)];
[status, message] = system(strjoin(args, " "));
assert(status == 0, 'P04 host build failed:\n%s', message);
end
