function setupPaths()
%SETUPPATHS  Put every project folder on the MATLAB path.
%  Every run_*.m script calls this first, so you can run them from the
%  project root without adding folders by hand.

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'config'));
addpath(fullfile(root, 'src', 'dynamics'));
addpath(fullfile(root, 'src', 'airbrakes'));
addpath(fullfile(root, 'src', 'sim'));
addpath(fullfile(root, 'src', 'io'));
addpath(fullfile(root, 'src', 'analysis'));
addpath(fullfile(root, 'tools'));
end
