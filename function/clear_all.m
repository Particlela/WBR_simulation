% 清除工作区变量
clc;
clearvars;

% 当前工程目录（脚本所在目录）
workspace_dir = fileparts(mfilename('fullpath'));
if isempty(workspace_dir)
	workspace_dir = pwd;
end
project_dir = fileparts(workspace_dir);

% 需要删除的文件类型
patterns = {'*.mat', '*.hpp'};
target_dirs = {fullfile(project_dir, 'data'), fullfile(project_dir, 'output')};
deleted_count = 0;


for d = 1:numel(target_dirs)
	if ~exist(target_dirs{d}, 'dir')
		continue;
	end
	for k = 1:numel(patterns)
		files = dir(fullfile(target_dirs{d}, patterns{k}));
		for i = 1:numel(files)
			file_path = fullfile(files(i).folder, files(i).name);
			delete(file_path);
			deleted_count = deleted_count + 1;
			fprintf('已删除: %s\n', file_path);
		end
	end
end

fprintf('清理完成。共删除 %d 个 data/output 下的 .mat/.hpp 文件。\n', deleted_count);
clear;