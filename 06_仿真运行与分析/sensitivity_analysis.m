function sensitivity_analysis()
% ============================================================
% PEMFC 模型参数敏感性分析
% 分析关键参数 (膜厚度、k_atC、k_O2、温度、湿度)
% 对极化曲线和湿度-电压关系的影响
% ============================================================
% 使用说明
%   - 本函数通过离线扫参数 + 内嵌电压计算来绘制不同参数下的极化曲线差异
%   - 即可独立运行，也可在 run_simulation 后调用
%
% 输出文件
%   - 07_仿真结果/sensitivity_analysis.png
%   - 07_仿真结果/humidity_sensitivity.png
% ============================================================

fprintf('========== 参数敏感性分析 ==========\n');

%% 0. 计算工程根目录与各文件夹路径
scriptDir = fileparts(mfilename('fullpath'));
projRoot  = fileparts(scriptDir);
initPath  = fullfile(projRoot, '02_参数初始化', 'init.m');
imgDir    = fullfile(projRoot, '07_仿真结果');

if ~exist('F', 'var')
    run(initPath);
end

% 扫描电流范围（用于画极化曲线）
I_test = linspace(60, 300, 50)';

%% --- 1. 不同膜厚度对电压的影响 ---
% 说明：
%   膜厚 δ_mem 直接影响欧姆过电位 Vohm = i_d * δ_mem / σ_m
%   膜越薄 → 质子传导路径越短 → 欧姆损失越小 → 电压越高
fprintf('[1/5] 分析膜厚度影响...\n');
delta_variants = [4e-6, 8e-6, 12e-6, 16e-6];
figure('Name', 'Sensitivity: Membrane Thickness', 'Position', [50, 50, 900, 600]);
subplot(2,2,1);
leg = {};
for dm = delta_variants
    V = zeros(size(I_test));
    for idx = 1:length(I_test)
        V(idx) = calc_voltage(I_test(idx), 348, 348, 180e3, 185e3, 0.5, 0.5, ...
            dm, k_atC, k_O2);
    end
    plot(I_test, V, 'LineWidth', 1.5); hold on;
    leg{end+1} = sprintf('\\delta_m = %.0f \\mum', dm*1e6);
end
xlabel('电流 [A]'); ylabel('单电池电压 [V]');
title('膜厚度对极化曲线的影响'); legend(leg); grid on;

%% --- 2. 不同活化拟合参数 k_atC ---
% 说明：
%   k_atC 是活化极化组合参数，包含交换电流密度和传递系数信息
%   k_atC 越大 → 活化过电位越小 → 中低电流区电压越高
fprintf('[2/5] 分析活化参数影响...\n');
subplot(2,2,2);
k_atC_variants = [10, 24.25, 40];
leg = {};
for k = k_atC_variants
    V = zeros(size(I_test));
    for idx = 1:length(I_test)
        V(idx) = calc_voltage(I_test(idx), 348, 348, 180e3, 185e3, 0.5, 0.5, ...
            delta_mem, k, k_O2);
    end
    plot(I_test, V, 'LineWidth', 1.5); hold on;
    leg{end+1} = sprintf('k_{atC} = %.1f', k);
end
xlabel('电流 [A]'); ylabel('单电池电压 [V]');
title('活化极化参数影响'); legend(leg); grid on;

%% --- 3. 不同浓差参数 k_O2 ---
% 说明：
%   k_O2 是浓差极化经验参数，反映氧气传质限制
%   k_O2 越大 → 浓差过电位越大 → 大电流区电压急剧下降
fprintf('[3/5] 分析浓差参数影响...\n');
subplot(2,2,3);
k_O2_variants = [0.2, 0.4, 0.8, 1.5];
leg = {};
for k = k_O2_variants
    V = zeros(size(I_test));
    for idx = 1:length(I_test)
        V(idx) = calc_voltage(I_test(idx), 348, 348, 180e3, 185e3, 0.5, 0.5, ...
            delta_mem, k_atC, k);
    end
    plot(I_test, V, 'LineWidth', 1.5); hold on;
    leg{end+1} = sprintf('k_{O_2} = %.2f', k);
end
xlabel('电流 [A]'); ylabel('单电池电压 [V]');
title('浓差极化参数影响'); legend(leg); grid on;

%% --- 4. 温度对极化曲线的影响 ---
% 说明：
%   温度同时影响：Nernst 可逆电位 (E0+dE0/dT*dT)、
%   活化项 (RT/2F)、膜电导率 σ(T)（Arrhenius 活化）、
%   以及饱和蒸汽压 psat(T)，是多因素耦合的非线性影响
fprintf('[4/5] 分析温度影响...\n');
subplot(2,2,4);
T_variants = [323, 338, 348, 358];
leg = {};
for T = T_variants
    V = zeros(size(I_test));
    for idx = 1:length(I_test)
        V(idx) = calc_voltage(I_test(idx), T, T, 180e3, 185e3, 0.5, 0.5, ...
            delta_mem, k_atC, k_O2);
    end
    plot(I_test, V, 'LineWidth', 1.5); hold on;
    leg{end+1} = sprintf('T = %.0f K', T);
end
xlabel('电流 [A]'); ylabel('单电池电压 [V]');
title('温度对极化曲线的影响'); legend(leg); grid on;

saveas(gcf, fullfile(imgDir, 'sensitivity_analysis.png'));
fprintf('  已保存: sensitivity_analysis.png\n');

%% --- 5. 湿度敏感性分析 ---
% 说明：
%   湿度 φ 通过 Springer 模型影响膜含水量 λ_m
%   λ_m 又决定膜电导率 σ_m，进而影响欧姆过电位
%   因此湿度变化 → Vohm 变化 → 电压变化
fprintf('[5/5] 分析湿度影响...\n');
figure('Name', 'Sensitivity: Humidity & Voltage', 'Position', [100, 100, 900, 400]);

phi_range = linspace(0.1, 1.2, 50)';
I_levels = [100, 200, 300];

% --- 子图1: 不同电流水平下，湿度对电压的影响 ---
subplot(1,2,1);
leg = {};
for I_lvl = I_levels
    V = zeros(size(phi_range));
    for idx = 1:length(phi_range)
        phi = phi_range(idx);
        [V(idx), ~, ~] = calc_voltage_with_states(...
            I_lvl, 348, 348, 180e3, 185e3, phi, phi, ...
            delta_mem, k_atC, k_O2);
    end
    plot(phi_range, V, 'LineWidth', 1.5); hold on;
    leg{end+1} = sprintf('I = %d A', I_lvl);
end
xlabel('相对湿度 \phi'); ylabel('单电池电压 [V]');
title('湿度对电压的影响'); legend(leg); grid on;

% --- 子图2: 湿度 → 膜含水量 λ_m & 膜电导率 σ_m 的映射关系 ---
subplot(1,2,2);
lam_range = zeros(size(phi_range));
sig_range = zeros(size(phi_range));
for idx = 1:length(phi_range)
    phi = phi_range(idx);
    [~, lam_range(idx), sig_range(idx)] = calc_voltage_with_states(...
        200, 348, 348, 180e3, 185e3, phi, phi, ...
        delta_mem, k_atC, k_O2);
end
yyaxis left;
plot(phi_range, lam_range, 'b-', 'LineWidth', 1.5);
ylabel('\lambda_m (膜含水量)');
yyaxis right;
plot(phi_range, sig_range, 'r-', 'LineWidth', 1.5);
ylabel('\sigma_m (膜电导率) [S/m]');
xlabel('相对湿度 \phi');
title('湿度->膜含水量 & 电导率 (I=200A)'); grid on;
legend('\lambda_m', '\sigma_m', 'Location', 'northwest');

saveas(gcf, fullfile(imgDir, 'humidity_sensitivity.png'));
fprintf('  已保存: humidity_sensitivity.png\n');
fprintf('========== 敏感性分析完成 ==========\n');
end


function U_cell = calc_voltage(I, T_ca, T_an, p_ca, p_an, phi_ca, phi_an, ...
    delta_mem, k_atC, k_O2)
% ============================================================
% 内嵌单电池电压计算（与 Simulink 中 voltage_fcn_code.m 等价）
%
% 输入
%   I       : 电流 [A]
%   T_ca    : 阴极温度 [K]
%   T_an    : 阳极温度 [K]
%   p_ca    : 阴极压力 [Pa]
%   p_an    : 阳极压力 [Pa]
%   phi_ca  : 阴极相对湿度 [-]
%   phi_an  : 阳极相对湿度 [-]
%   delta_mem : 膜厚 [m]（用于敏感性扫描）
%   k_atC   : 活化极化参数
%   k_O2    : 浓差极化参数
%
% 输出
%   U_cell  : 单电池电压 [V]
% ============================================================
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

i_d = I / A_fc_val;
Tm  = (T_ca + T_an) / 2;
phim = (phi_ca + phi_an) / 2;
lam = 0.043 + 17.81 * phim - 39.85 * phim^2 + 36.0 * phim^3;
if phim <= 0, lam = 0.043; end
if phim > 1, lam = 14.0 + (phim - 1) * 8.0; end
sf = max(0, sigma_ref_val * (lam - 0.8) - 0.03);
se = exp(E_act_sigma_val / R_gas_val * (1/303.15 - 1/Tm));
sigma_m = max(sf * se, 0.01);
En = E0_val + dE0_dT_val * (Tm - 298.15) + (R_gas_val * Tm / (2 * F_val)) * log(p_ca / 101325);
psat_val = 10^(A_sat_val - B_sat_val / (T_ca + C_sat_val));
pO2ch = 0.21 * (p_ca - phi_ca * psat_val);
pO2cl = pO2ch - (R_gas_val * T_ca * i_d * delta_gdl_val) / (4 * F_val * D_O2_eff_val);
pO2cl = max(pO2cl, 100);
Vact  = (R_gas_val * Tm / (2 * F_val)) * asinh(i_d / (2 * k_atC));
Vohm  = i_d * delta_mem / sigma_m;
Vconc = k_O2 * (i_d / 10000);
U_cell = En - Vact - Vohm - Vconc;
end


function [U_cell, lambda_m, sigma_m] = calc_voltage_with_states(I, T_ca, T_an, p_ca, p_an, phi_ca, phi_an, ...
    delta_mem, k_atC, k_O2)
% ============================================================
% 内嵌单电池电压 + 膜状态计算（返回 λ_m 和 σ_m 用于湿度敏感性子图）
%
% 输入同 calc_voltage
%
% 输出
%   U_cell   : 单电池电压 [V]
%   lambda_m : 膜含水量 [-]
%   sigma_m  : 膜电导率 [S/m]
% ============================================================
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

i_d = I / A_fc_val;
Tm  = (T_ca + T_an) / 2;
phim = (phi_ca + phi_an) / 2;
lam = 0.043 + 17.81 * phim - 39.85 * phim^2 + 36.0 * phim^3;
if phim <= 0, lam = 0.043; end
if phim > 1, lam = 14.0 + (phim - 1) * 8.0; end
lambda_m = lam;
sf = max(0, sigma_ref_val * (lam - 0.8) - 0.03);
se = exp(E_act_sigma_val / R_gas_val * (1/303.15 - 1/Tm));
sigma_m = max(sf * se, 0.01);
En = E0_val + dE0_dT_val * (Tm - 298.15) + (R_gas_val * Tm / (2 * F_val)) * log(p_ca / 101325);
psat_val = 10^(A_sat_val - B_sat_val / (T_ca + C_sat_val));
pO2ch = 0.21 * (p_ca - phi_ca * psat_val);
pO2cl = pO2ch - (R_gas_val * T_ca * i_d * delta_gdl_val) / (4 * F_val * D_O2_eff_val);
pO2cl = max(pO2cl, 100);
Vact  = (R_gas_val * Tm / (2 * F_val)) * asinh(i_d / (2 * k_atC));
Vohm  = i_d * delta_mem / sigma_m;
Vconc = k_O2 * (i_d / 10000);
U_cell = En - Vact - Vohm - Vconc;
end
