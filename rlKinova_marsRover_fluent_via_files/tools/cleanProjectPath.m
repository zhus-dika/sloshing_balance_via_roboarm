% cleanProjectPath.m - take caches and run folders off the path of rlKinovaBallBalance.prj.
%   The project path lists subfolders of slprj, and also logs, savedSims and trained_agents. All of them
%   are created locally, so MATLAB reports them as missing in a fresh clone or once slprj is deleted.
%   Entries of files that no longer exist are dropped too. Nothing is deleted from disk.
%   Open rlKinovaBallBalance.prj, then:  run('tools/cleanProjectPath.m')
%   Written 22.12.2026; not run in MATLAB here.

proj  = currentProject;
root  = char(proj.RootFolder);
local = {'slprj', 'logs', 'savedSims', 'trained_agents'};

entries = proj.ProjectPath;                     % PathFolder objects or strings, depending on the release
nPath = 0;
for k = 1:numel(entries)
    if isstring(entries), folder = char(entries(k)); else, folder = char(entries(k).File); end
    rel = strrep(folder, [root filesep], '');
    if any(strcmp(strtok(rel, filesep), local))
        try
            removePath(proj, folder);
            nPath = nPath + 1;
            fprintf('off the path: %s\n', rel);
        catch ME
            fprintf('left on the path: %s (%s)\n', rel, ME.message);
        end
    end
end

files = proj.Files;
nFile = 0;
for k = 1:numel(files)
    file = char(files(k).Path);
    if ~isfile(file) && ~isfolder(file)
        try
            removeFile(proj, file);
            nFile = nFile + 1;
            fprintf('missing file dropped: %s\n', strrep(file, [root filesep], ''));
        catch ME
            fprintf('not dropped: %s (%s)\n', file, ME.message);
        end
    end
end
fprintf('Path entries removed: %d, missing files dropped: %d. The changes are in resources/project.\n', nPath, nFile);
