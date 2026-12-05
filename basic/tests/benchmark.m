function benchmark
%BENCHMARK 评测自实现 FFT 与卷积的复杂度与耗时，导出 results/ 数据与图。
%   仓库根目录运行：addpath('basic/tests'); benchmark
%   不使用内置 fft/ifft/conv；直接 DFT 与直接卷积作为 O(N^2)/O(Lx*M) 基线。
%   正确性已由各测试脚本覆盖，本脚本只关心耗时与复杂度量级。

    % 通过文件位置定位 basic/，运行结束恢复用户原有搜索路径。
    module_directory = fileparts(fileparts(mfilename('fullpath')));
    original_path = path;
    restore_path = onCleanup(@() path(original_path));
    addpath(fullfile(module_directory, 'src'), fullfile(module_directory, 'tests'));

    results_directory = fullfile(module_directory, 'results');
    if ~exist(results_directory, 'dir')
        mkdir(results_directory);
    end
    % 固定随机流，保证每次运行使用同一组输入，结果可复现。
    stream = RandStream('mt19937ar', 'Seed', 20261205);

    % ---- 一、FFT 复杂度：直接 DFT 与自实现 FFT ----
    % FFT 推到 2^17，让 O(N log N) 的斜率充分显现；直接 DFT 是 O(N^2)，
    % 到 1024 点即可显示交叉点，再大耗时过长。
    fft_points = 2 .^ (4:17).';   % 16 .. 131072
    dft_points = 2 .^ (2:10).';   % 4 .. 1024
    fft_rows = numel(fft_points);
    dft_rows = numel(dft_points);
    fft_time = zeros(fft_rows, 1);
    dft_time = zeros(dft_rows, 1);

    % plan 按最大点数初始化一次，各点数共用，不计入变换耗时（实际被复用）。
    big_plan = fft_plan(fft_points(end));
    for k = 1:fft_rows
        n = fft_points(k);
        x = randn(stream, n, 1) + 1i * randn(stream, n, 1);
        fft_time(k) = timeit(@() fft_iterative(x, big_plan));
    end
    for k = 1:dft_rows
        n = dft_points(k);
        x = randn(stream, n, 1) + 1i * randn(stream, n, 1);
        dft_time(k) = timeit(@() dft_reference(x));
    end

    % log(t) 对 log(N) 拟合斜率，验证复杂度量级：DFT≈2、FFT≈1。
    fft_fit = polyfit(log(fft_points), log(fft_time), 1);
    dft_fit = polyfit(log(dft_points), log(dft_time), 1);
    % FFT 在小点数受调用开销主导，再单独拟合大点数尾部，得到渐进斜率。
    tail = fft_points >= 1024;
    fft_tail_fit = polyfit(log(fft_points(tail)), log(fft_time(tail)), 1);
    % 交叉点：在 DFT 与 FFT 同时测量的点数里，找第一个 DFT 慢于 FFT 的点。
    % 不用全区间拟合外推，避免小点数调用开销把交叉点拉到过小。
    crossover = NaN;
    for n = intersect(fft_points, dft_points).'
        if dft_time(dft_points == n) >= fft_time(fft_points == n)
            crossover = n;
            break;
        end
    end

    % ---- 二、快速卷积（单次 FFT）vs 直接卷积 ----
    % 等长信号与核，总长 2s-1，取 N=2s 恰好容纳；长序列下频域相乘显著更快。
    fast_lengths = 2 .^ (4:10).';   % 16 .. 1024
    fast_rows = numel(fast_lengths);
    fast_time = zeros(fast_rows, 2);
    conv_plan = fft_plan(2 * fast_lengths(end));   % 最大 N=2048，各长度共用
    for k = 1:fast_rows
        s = fast_lengths(k);
        x = randn(stream, s, 1) + 1i * randn(stream, s, 1);
        h = randn(stream, s, 1) + 1i * randn(stream, s, 1);
        n = 2 * s;                  % 满足 length(x)+length(h)-1 <= n
        fast_time(k, :) = [ ...
            timeit(@() conv_linear(x, h)), ...
            timeit(@() conv_fft(x, h, conv_plan, n))];
    end

    % ---- 三、长输入 + 短核：OLA/OLS 的扩展能力 ----
    % 固定核长 33、分块 N=64（与 CMA 一致），观察两种分块法随输入长度线性增长；
    % 短核下软件里直接卷积本身很快，此图重点是 OLA/OLS 用固定尺寸 FFT 处理任意长输入。
    ola_lengths = 2 .^ (9:15).';   % 512 .. 32768
    ola_kernel = randn(stream, 33, 1) + 1i * randn(stream, 33, 1);
    plan64 = fft_plan(64);
    ola_rows = numel(ola_lengths);
    ola_time = zeros(ola_rows, 3);
    for k = 1:ola_rows
        x = randn(stream, ola_lengths(k), 1) + 1i * randn(stream, ola_lengths(k), 1);
        ola_time(k, :) = [ ...
            timeit(@() conv_linear(x, ola_kernel)), ...
            timeit(@() conv_ola(x, ola_kernel, plan64, 64)), ...
            timeit(@() conv_ols(x, ola_kernel, plan64, 64))];
    end
    linear_fit = polyfit(log(ola_lengths), log(ola_time(:, 1)), 1);
    ola_fit = polyfit(log(ola_lengths), log(ola_time(:, 2)), 1);
    ols_fit = polyfit(log(ola_lengths), log(ola_time(:, 3)), 1);

    % ---- 四、导出结果 ----
    benchmark_points = unique([fft_points; dft_points]);
    dft_seconds = nan(numel(benchmark_points), 1);
    fft_seconds = nan(numel(benchmark_points), 1);
    [~, dft_rows_in_table] = ismember(dft_points, benchmark_points);
    [~, fft_rows_in_table] = ismember(fft_points, benchmark_points);
    dft_seconds(dft_rows_in_table) = dft_time;
    fft_seconds(fft_rows_in_table) = fft_time;
    fft_table = table(benchmark_points, dft_seconds, fft_seconds, ...
        'VariableNames', {'point_count', 'dft_seconds', 'fft_seconds'});
    writetable(fft_table, fullfile(results_directory, 'benchmark_fft.csv'));

    fast_table = array2table([fast_lengths, fast_lengths, fast_time], ...
        'VariableNames', {'signal_length', 'kernel_length', 'linear_seconds', 'fft_seconds'});
    writetable(fast_table, fullfile(results_directory, 'benchmark_conv_fft.csv'));

    ola_table = array2table([ola_lengths, ola_time], ...
        'VariableNames', {'input_length', 'linear_seconds', 'ola_seconds', 'ols_seconds'});
    writetable(ola_table, fullfile(results_directory, 'benchmark_ola_ols.csv'));

    % ---- 五、绘图 ----
    figure('Name', 'basic benchmark', 'Color', 'w', 'Position', [60 60 1320 420]);
    subplot(1, 3, 1);
    loglog(fft_points, fft_time, 'o-', 'LineWidth', 1.5, 'DisplayName', 'FFT');
    hold on;
    loglog(dft_points, dft_time, 's-', 'LineWidth', 1.5, 'DisplayName', 'direct DFT');
    xlabel('N'); ylabel('seconds'); title('FFT vs direct DFT');
    legend('Location', 'northwest'); grid on;

    subplot(1, 3, 2);
    loglog(fast_lengths, fast_time(:, 1), 'o-', 'LineWidth', 1.5, 'DisplayName', 'direct conv');
    hold on;
    loglog(fast_lengths, fast_time(:, 2), 's-', 'LineWidth', 1.5, 'DisplayName', 'FFT conv');
    xlabel('sequence length'); ylabel('seconds'); title('Fast convolution');
    legend('Location', 'northwest'); grid on;

    subplot(1, 3, 3);
    loglog(ola_lengths, ola_time(:, 1), 'o-', 'LineWidth', 1.5, 'DisplayName', 'direct conv');
    hold on;
    loglog(ola_lengths, ola_time(:, 2), 's-', 'LineWidth', 1.5, 'DisplayName', 'overlap-add');
    loglog(ola_lengths, ola_time(:, 3), '^-', 'LineWidth', 1.5, 'DisplayName', 'overlap-save');
    xlabel('input length'); ylabel('seconds'); title('OLA / OLS (M=33, N=64)');
    legend('Location', 'northwest'); grid on;
    saveas(gcf, fullfile(results_directory, 'benchmark.png'));

    % ---- 六、打印摘要 ----
    fprintf('FFT : log(t)=%.3f*logN%+.3f (全区间) / %.3f*logN%+.3f (N>=1024 渐进斜率≈1)\n', ...
        fft_fit(1), fft_fit(2), fft_tail_fit(1), fft_tail_fit(2));
    fprintf('DFT : log(t)=%.3f*logN%+.3f (期望斜率≈2)\n', dft_fit(1), dft_fit(2));
    if isnan(crossover)
        fprintf('Crossover: 测量范围内 DFT 始终快于 FFT\n');
    else
        fprintf('Crossover N ≈ %.0f\n', crossover);
    end
    fprintf('快速卷积 Lx=M=%d: direct=%.3e  fft=%.3e  (fft 快 %.0f 倍)\n', ...
        fast_lengths(end), fast_time(end, 1), fast_time(end, 2), ...
        fast_time(end, 1) / fast_time(end, 2));
    fprintf('OLA/OLS (M=33,N=64) 斜率: linear=%.2f  ola=%.2f  ols=%.2f\n', ...
        linear_fit(1), ola_fit(1), ols_fit(1));
    fprintf('结果写入 %s\n', results_directory);
end
