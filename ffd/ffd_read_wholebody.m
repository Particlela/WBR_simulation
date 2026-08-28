function C = ffd_read_wholebody(hpp_file)
%FFD_READ_WHOLEBODY 从 wholebody.hpp 读回 poly33 系数
%   返回 C.K  (4x10x10)  kMatureLqrPoly_whole
%        C.Ud (4x10)     kU_dPoly_whole
%        C.cost_x, C.cost_y 表头注释里的代价权重(便于确认表与 param.m 是否同步)
if ~isfile(hpp_file)
    error('ffd_read_wholebody:missing', '找不到 %s', hpp_file);
end
txt = fileread(hpp_file);

C = struct();
C.file = hpp_file;
C.cost_x = local_cost(txt, 'cost X:');
C.cost_u = local_cost(txt, 'cost u:');

K_flat  = local_block(txt, 'kMatureLqrPoly_whole', 4*10*10);
Ud_flat = local_block(txt, 'kU_dPoly_whole', 4*10);

% 头文件按 [i][j][coeff] 行主序书写
C.K  = permute(reshape(K_flat, [10 10 4]), [3 2 1]);
C.Ud = reshape(Ud_flat, [10 4])';
end

function v = local_cost(txt, tag)
i = strfind(txt, tag);
if isempty(i)
    v = [];
    return;
end
rest = txt(i(1):min(i(1)+300, numel(txt)));
lb = strfind(rest, '[');
rb = strfind(rest, ']');
if isempty(lb) || isempty(rb)
    v = [];
    return;
end
v = sscanf(rest(lb(1)+1:rb(1)-1), '%f')';
end

function vals = local_block(txt, name, expect_n)
i = strfind(txt, name);
if isempty(i)
    error('ffd_read_wholebody:noSymbol', '%s 中找不到 %s', name);
end
% 从声明处的第一个 '{' 起，配对到对应的 '}'
start = i(1) + strfind(txt(i(1):end), '{') - 1;
start = start(1);
depth = 0;
stop = start;
for k = start:numel(txt)
    if txt(k) == '{'
        depth = depth + 1;
    elseif txt(k) == '}'
        depth = depth - 1;
        if depth == 0
            stop = k;
            break;
        end
    end
end
body = txt(start:stop);
body(body == '{' | body == '}') = ' ';
body = strrep(body, ',', ' ');
vals = sscanf(body, '%f');
if numel(vals) ~= expect_n
    error('ffd_read_wholebody:count', ...
        '%s 解析出 %d 个数，预期 %d', name, numel(vals), expect_n);
end
end
