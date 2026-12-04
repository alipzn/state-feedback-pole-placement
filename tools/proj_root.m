function root = proj_root()
% Absolute path of the project root folder.
root = fileparts(fileparts(mfilename('fullpath')));
end
