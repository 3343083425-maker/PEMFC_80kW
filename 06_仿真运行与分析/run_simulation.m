function run_simulation()
% ============================================================
% PEMFC 80kW 仿真运行脚本
% 自动: 初始化 -> 构建模型 -> 运行仿真 -> 绘图
% ============================================================
% 使用说明
%   1) 本函数内部通过 init.m 加载参数到工作区
%   2) 通过 build_final.m 构建 PEMFC_80kW.slx
%   3) 调用 sim 运行仿真，并提取 To Workspace 数据绘图
%
% 依赖
%   - 02_参数初始化/init.m
%   - 03_建模与修复脚本/build_final.m
%   - 04_子系统代码_最终版/*_fcn_code.m
%
% 输出
%   - 在工作区生成 tout_log, V_st_log, s_log 等变量
%   - 打开一个结果图窗口，包含 6 个子图
% ============================================================

fprintf('========== PEMFC 80kW 仿真流程 ==========\n');

%% 0. 计算工程根目录与各文件夹路径
scriptDir = fileparts(mfilename('fullpath'));
projRoot  = fileparts(scriptDir);
initPath  = fullfile(projRoot, '02_参数初始化', 'init.m');
buildPath = fullfile(projRoot, '03_建模与修复脚本', 'build_final.m');
codeDir   = fullfile(projRoot, '04_子系统代码_最终版');
modelPath = fullfile(projRoot, '01_主模型', 'PEMFC_80kW.slx');

%% 1. 初始化参数（加载 init.m 到本函数工作区）
fprintf('[1/4] 加载初始化参数...\n');
run(initPath);

%% 2. 构建模型（build_final.m 需要在 base 工作区检测 F 变量，因此预先赋值到 base）
fprintf('[2/4] 构建 Simulink 模型...\n');
assignin('base', 'F', F);
assignin('base', 'R_gas', R_gas);
assignin('base', 'A_fc', A_fc);
assignin('base', 'n_cell', n_cell);
assignin('base', 'delta_mem', delta_mem);
assignin('base', 'k_atC', k_atC);
assignin('base', 'k_O2', k_O2);
assignin('base', 'I_lookup', I_lookup);
assignin('base', 'OER_lookup', OER_lookup);
assignin('base', 'p_ca_kPa_lookup', p_ca_kPa_lookup);
assignin('base', 'p_an_kPa_lookup', p_an_kPa_lookup);
assignin('base', 'T_set_K_lookup', T_set_K_lookup);
assignin('base', 'valve_a_lookup', valve_a_lookup);
run(buildPath);

%% 3. 运行仿真
fprintf('[3/4] 运行仿真 (可能需要 1~3 分钟)...\n');
tic;
simOut = sim('PEMFC_80kW', 'SimulationMode', 'normal');
elapsed = toc;
fprintf('  仿真完成, 耗时 %.1f 秒。\n', elapsed);

%% 4. 提取结果并绘图
fprintf('[4/4] 提取结果并绘图...\n');

t = simOut.tout;

try
    logsout = simOut.logsout;
    V_st = logsout.get('V_st').Values.Data;
catch
    V_st = [];
    fprintf('  提示: 请使用 Signal Logging 或 To Workspace 模块导出数据。\n');
end

plot_results(simOut, t, V_st);

fprintf('========== 仿真流程结束 ==========\n');
end


function plot_results(simOut, t, V_st)
    % ============================================================
    % 绘图函数：把仿真输出结果集中画在 3×2 窗口里，并保存图片
    %
    % 输入
    %   simOut : sim() 的输出对象
    %   t      : 仿真时间向量 [s]
    %   V_st   : 电堆电压时间序列 [V]（若无法取得则为空）
    %
    % 子图分布
    %   (1,1) 电堆总电压 V_st
    %   (1,2) 单电池电压 U_cell (= V_st / n_cell)
    %   (2,1) 负载电流
    %   (2,2) 阴极湿度（真实 + 估计）
    %   (3,1) 阳极湿度（真实 + 估计）
    %   (3,2) 稳态极化曲线
    % ============================================================

    n_cell_val  = evalin('base', 'n_cell');
    k_atC_val   = evalin('base', 'k_atC');
    k_O2_val    = evalin('base', 'k_O2');
    delta_mem_val = evalin('base', 'delta_mem');

    figure('Name', 'PEMFC 80kW Simulation Results', 'NumberTitle', 'off', ...
           'Position', [100, 100, 1200, 800]);

    %% 子图1: 电堆电压
    subplot(3, 2, 1);
    if ~isempty(V_st)
        plot(t, V_st, 'b-', 'LineWidth', 1.5);
    end
    xlabel('时间 [s]'); ylabel('电堆电压 [V]');
    title('电堆总电压 V_{st}'); grid on;

    %% 子图2: 单电池电压
    subplot(3, 2, 2);
    if ~isempty(V_st)
        plot(t, V_st / n_cell_val, 'r-', 'LineWidth', 1.5);
    end
    xlabel('时间 [s]'); ylabel('单电池电压 [V]');
    title('单电池电压 U_{cell}'); grid on;

    %% 子图3: 电流
    subplot(3, 2, 3);
    try
        logsout = simOut.logsout;
        I_data = logsout.get('I').Values.Data;
        plot(t, I_data, 'g-', 'LineWidth', 1.5);
    catch
    end
    xlabel('时间 [s]'); ylabel('电流 [A]');
    title('负载电流'); grid on;

    %% 子图4: 阴极湿度（真实 + 观测器估计值）
    subplot(3, 2, 4);
    try
        phi_ca = logsout.get('phi_ca').Values.Data;
        plot(t, phi_ca, 'b-', 'LineWidth', 1.5); hold on;
        try
            phi_hat_ca = logsout.get('phi_hat_ca').Values.Data;
            plot(t, phi_hat_ca, 'r--', 'LineWidth', 1.5);
            legend('真实 \phi_{ca}', '估计 \phi_{ca}', 'Location', 'best');
        catch
        end
    catch
    end
    xlabel('时间 [s]'); ylabel('相对湿度');
    title('阴极湿度 \phi_{ca}'); grid on;

    %% 子图5: 阳极湿度（真实 + 观测器估计值）
    subplot(3, 2, 5);
    try
        phi_an = logsout.get('phi_an').Values.Data;
        plot(t, phi_an, 'b-', 'LineWidth', 1.5); hold on;
        try
            phi_hat_an = logsout.get('phi_hat_an').Values.Data;
            plot(t, phi_hat_an, 'r--', 'LineWidth', 1.5);
            legend('真实 \phi_{an}', '估计 \phi_{an}', 'Location', 'best');
        catch
        end
    catch
    end
    xlabel('时间 [s]'); ylabel('相对湿度');
    title('阳极湿度 \phi_{an}'); grid on;

    %% 子图6: 极化曲线（对内嵌电压模型做稳态扫描）
    subplot(3, 2, 6);
    F_val       = 96485;
    R_gas_val   = 8.314;
    A_fc_val    = 300e-4;
    E0_val      = 1.229;
    dE0_dT_val  = -0.85e-3;
    H_O2_val    = 5.5e4;
    D_O2_eff_val = 1.0e-6;
    delta_gdl_val = 0.5e-3;
    sigma_ref_val = 0.1;
    E_act_sigma_val = 1500;
    A_sat_val   = 7.0281;
    B_sat_val   = 1668.21;
    C_sat_val   = 228.0;

    I_range = linspace(60, 300, 100)';
    V_polarization = zeros(size(I_range));
    for idx = 1:length(I_range)
        I_test = I_range(idx);
        i_d = I_test / A_fc_val;
        Tm  = 348;
        phim = 0.5;
        lam = 0.043 + 17.81 * phim - 39.85 * phim^2 + 36.0 * phim^3;
        if phim <= 0, lam = 0.043; end
        if phim > 1, lam = 14.0 + (phim - 1) * 8.0; end
        sf = max(0, sigma_ref_val * (lam - 0.8) - 0.03);
        se = exp(E_act_sigma_val / R_gas_val * (1/303.15 - 1/Tm));
        sigma_m = max(sf * se, 0.01);
        En = E0_val + dE0_dT_val * (Tm - 298.15) + (R_gas_val * Tm / (2 * F_val)) * log(180e3 / 101325);
        psat_val = 10^(A_sat_val - B_sat_val / (Tm + C_sat_val));
        pO2ch = 0.21 * (180e3 - phim * psat_val);
        pO2cl = pO2ch - (R_gas_val * Tm * i_d * delta_gdl_val) / (4 * F_val * D_O2_eff_val);
        pO2cl = max(pO2cl, 100);
        Vact  = (R_gas_val * Tm / (2 * F_val)) * asinh(i_d / (2 * k_atC_val));
        Vohm  = i_d * delta_mem_val / sigma_m;
        Vconc = k_O2_val * (i_d / 10000);
        U_cell = En - Vact - Vohm - Vconc;
        V_polarization(idx) = U_cell;
    end
    plot(I_range, V_polarization, 'k-', 'LineWidth', 2);
    xlabel('电流 [A]'); ylabel('单电池电压 [V]');
    title('稳态极化曲线'); grid on;

    sgtitle('80kW PEMFC 仿真结果');
    
    saveas(gcf, fullfile(fileparts(fileparts(mfilename('fullpath'))), '07_仿真结果', 'simulation_results.png'));
    fprintf('  图像已保存到 07_仿真结果/simulation_results.png\n');
end
