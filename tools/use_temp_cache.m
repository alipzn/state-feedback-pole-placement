function use_temp_cache()
% Keep Simulink cache files (.slxc, slprj) out of the project folder.
cacheDir = fullfile(tempdir, 'ModernControl_Project1_cache');
Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir, 'createDir', true);
end
