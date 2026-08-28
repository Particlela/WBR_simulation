function ffd_plot(results, out_dir, p)
%FFD_PLOT 画基线工况的时域曲线，每种增益来源一张图
%   每个工况一行子图：速度/摆角/前馈与闸门

srcs = fieldnames(results);
for si = 1:numel(srcs)
    src = srcs{si};
    outs = results.(src);
    n = numel(outs);

    f = figure('Visible', 'off', 'Position', [100 100 1400 260*n]);
    for i = 1:n
        o = outs{i};
        L = o.log;

        % 速度
        subplot(n, 3, (i-1)*3 + 1);
        plot(L.t, L.dpos_ref, 'k--', 'LineWidth', 1); hold on;
        plot(L.t, L.dpos, 'b', 'LineWidth', 1.2);
        plot(L.t, L.requested_vel, 'Color', [.6 .6 .6]);
        grid on; ylabel('m/s');
        title(sprintf('%s: 速度 (dist=%s)', o.name, local_n(o.m.brake_dist)));
        if i == 1, legend({'dpos\_ref','dpos','requested'}, 'Location', 'best'); end

        % 摆角
        subplot(n, 3, (i-1)*3 + 2);
        plot(L.t, rad2deg(L.theta_ref), 'k--', 'LineWidth', 1); hold on;
        plot(L.t, rad2deg(L.theta_fdb), 'r', 'LineWidth', 1.2);
        plot(L.t, rad2deg(L.theta_b), 'Color', [0 .6 0]);
        plot(L.t, rad2deg(L.theta_max), 'Color', [.8 .5 0], 'LineStyle', ':');
        plot(L.t, -rad2deg(L.theta_max), 'Color', [.8 .5 0], 'LineStyle', ':');
        grid on; ylabel('deg');
        title(sprintf('摆角 pk=%.1f° zc=%s', o.m.theta_pk, local_n(o.m.zero_cross)));
        if i == 1, legend({'theta\_ref','theta\_fdb','theta\_b','±theta\_max'}, 'Location', 'best'); end

        % 前馈内部量
        subplot(n, 3, (i-1)*3 + 3);
        yyaxis left;
        plot(L.t, rad2deg(L.theta_ffd), 'LineWidth', 1.2); hold on;
        plot(L.t, L.acc_cmd, 'Color', [.5 .5 .5]);
        ylabel('deg / (m/s^2)');
        yyaxis right;
        plot(L.t, L.demand_scale, 'LineWidth', 1);
        plot(L.t, L.pos_authority, '--', 'LineWidth', 1);
        ylabel('0~1'); ylim([-0.05 1.15]);
        grid on;
        title('theta\_ffd / acc\_cmd / 闸门 / pos\_authority');
        if i == n, xlabel('t (s)'); end
    end
    sgtitle(sprintf('腿摆角前馈基线 — KSource = %s   (h=%.2f, th\\_max=%.1f°, tau=%.3f, calib=%.4f)', ...
        src, outs{1}.height, rad2deg(ffd_fw(p).theta_max(outs{1}.height)), ...
        p.kThetaFfdTau, p.kThetaFfdCalibScale), 'Interpreter', 'tex');

    png = fullfile(out_dir, sprintf('ffd_baseline_%s.png', src));
    exportgraphics_compat(f, png);
    close(f);
    fprintf('图已写出: %s\n', png);
end
end

function s = local_n(x)
if isnan(x)
    s = '-';
else
    s = sprintf('%.3g', x);
end
end

function exportgraphics_compat(f, png)
try
    exportgraphics(f, png, 'Resolution', 130);
catch
    print(f, png, '-dpng', '-r130');
end
end
