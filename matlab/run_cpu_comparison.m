function run_cpu_comparison()
% Run from any current directory after adding this matlab directory to path.
root=fileparts(fileparts(mfilename('fullpath')));
run_frozen_cpu_benchmark(fullfile(root,'results','fixtures.json'),fullfile(root,'rerun','cpu'));
end
