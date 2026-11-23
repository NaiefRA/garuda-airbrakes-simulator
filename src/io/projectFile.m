function p = projectFile(varargin)
%PROJECTFILE  Absolute path to a file inside the project folder.
%  projectFile('data', 'apogee_table_4d.mat') works no matter which folder
%  MATLAB is currently in.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));  % src/io -> root
p = fullfile(root, varargin{:});
end
