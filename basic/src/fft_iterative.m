function spectrum = fft_iterative(signal, plan)
%FFT_ITERATIVE 按 2、4、8、... 点分组逐层计算的基 2 FFT。
%   输入约定与 fft_recursive 一致，输出为自然顺序的列向量。
%   与递归版共用倒位序、旋转因子表，不做归一化。
%   每层把连续分组拼成矩阵后一次完成整层蝶形，显式对应硬件的并行分块，
%   并去掉逐组调用 fft_butterfly 的函数调用与切片拷贝开销。

    % 统一为列向量，并在所有蝶形层开始前完成一次输入重排。
    signal = signal(:);
    % 依据实际输入长度选择排列和层数，允许复用更大点数的初始化配置。
    point_count = numel(signal);
    stage_count = log2(point_count);
    spectrum = signal(plan.input_orders{stage_count});

    % 从小组到大组逐层计算；每层全部完成后，才能进入下一层。
    for stage = 1:stage_count
        block_length = plan.stage_points(stage);
        half_length = block_length / 2;
        % 同一层所有分组共用同一份预计算系数。
        weights = plan.stage_weights{stage};

        % 各组在内存中连续存放，reshape 成 block_length × 分组数 的矩阵，
        % 每列即一个分组；列与列互不重叠，可用一次矩阵运算同时完成整层。
        blocks = reshape(spectrum, block_length, point_count / block_length);
        left = blocks(1:half_length, :);
        right = blocks(half_length + 1:end, :);
        % 右路乘旋转因子后，上/下两路共用同一个乘积；隐式广播到每一列。
        product = weights .* right;
        blocks = [left + product; left - product];
        % 展回列向量，保持各分组频点的自然顺序不变。
        spectrum = blocks(:);
    end
end
