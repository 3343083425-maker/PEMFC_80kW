function [V_st, U_cell, lambda_m, sigma_m, p_O2_cl] = voltage_fcn(u)
% ============================================================
% PEMFC 极化曲线与电压计算 (MATLAB Function 内嵌代码)
% 基于 Nernst 方程, 计算可逆电位、活化过电位、欧姆过电位、浓差过电位
% 最终输出电堆总电压、单电池电压、膜含水量、膜电导率、催化层氧分压
% ============================================================
% 输入: u(1)=I[A], u(2)=T_ca[K], u(3)=T_an[K], u(4)=p_ca[Pa], u(5)=p_an[Pa], u(6)=φ_ca, u(7)=φ_an
% 输出: V_st 电堆总电压[V], U_cell 单电池电压[V], lambda_m 膜含水量[-], sigma_m 膜电导率[S/m], p_O2_cl 催化层氧分压[Pa]

%% 1. 物理常数
F           = 96485;    % 法拉第常数 [C/mol]
R_gas       = 8.314;    % 理想气体常数 [J/(mol·K)]

%% 2. 电堆几何与材料参数
A_fc        = 300e-4;   % 单电池有效面积 [m^2] (300 cm^2 → 0.03 m^2)
delta_mem   = 8e-6;     % 质子交换膜厚度 [m] (8 μm)
n_cell      = 370;      % 电堆单电池片数

%% 3. 极化曲线拟合参数 (基于 300A 标定实验数据)
k_atC       = 24.2514;  % 活化极化拟合参数 (含交换电流密度、传递系数等)
k_O2        = 0.4006;   % 浓差极化拟合参数 (含扩散限制效应)

%% 4. 氧气传质参数 (GDL/催化层传质)
H_O2        = 5.5e4;    % 亨利常数 (O2 在水/离聚物中的溶解度) [Pa·m^3/mol]
D_O2_eff    = 1.0e-6;   % O2 有效扩散系数 [m^2/s]
delta_gdl   = 0.5e-3;   % GDL (气体扩散层) 厚度 [m] (≈500 μm)

%% 5. 热力学与 Nernst 可逆电位参数
E0          = 1.229;    % 标准可逆电位 [V] (T=25°C, p=1 atm, 液态水产物)
dE0_dT      = -0.85e-3; % 可逆电位温度系数 [V/K] (熵变贡献)

%% 6. Antoine 饱和蒸汽压方程系数 (用于计算氧气分压)
A_sat       = 7.0281;   % Antoine 系数 A
B_sat       = 1668.21;  % Antoine 系数 B
C_sat       = 228.0;    % Antoine 系数 C

%% 7. 膜电导率模型参数 (Springer 经验公式)
% σ_m(λ,T) = [σ_ref*(λ - 0.8) - 0.03] * exp(E_act_sigma/R*(1/303 - 1/T))
sigma_ref   = 0.1;      % 参考电导率系数 [S/m]
E_act_sigma = 1500;     % 质子传导活化能 [J/mol]

%% 8. 解包输入信号
I       = u(1);         % 负载电流 [A]
T_ca    = u(2);         % 阴极温度 [K]
T_an    = u(3);         % 阳极温度 [K]
p_ca    = u(4);         % 阴极总压力 [Pa]
p_an    = u(5);         % 阳极总压力 [Pa] (本电压模型中未直接使用, 预留扩展)
phi_ca  = u(6);         % 阴极相对湿度 [-] (0~1)
phi_an  = u(7);         % 阳极相对湿度 [-] (0~1)

%% 9. 中间变量计算
i_d     = I / A_fc;                         % 电流密度 [A/m^2]
Tm      = (T_ca + T_an) / 2;                % 膜平均温度 [K] (取阴/阳极平均值)
phim    = (phi_ca + phi_an) / 2;            % 膜平均相对湿度 [-] (取阴/阳极平均值)

%% 10. 膜含水量 λ_m 计算 (Springer 模型)
% λ(φ) = 0.043 + 17.81*φ - 39.85*φ^2 + 36.0*φ^3
lam = 0.043 + 17.81 * phim - 39.85 * phim^2 + 36.0 * phim^3;
if phim <= 0
    lam = 0.043;        % φ ≤ 0 时, 膜含水量取干态最小值
end
if phim > 1
    lam = 14.0 + (phim - 1) * 8.0;  % φ > 1 时 (液态水存在), λ 线性外推至 ~22
end
lambda_m = lam;         % 输出膜含水量

%% 11. 膜质子电导率 σ_m 计算 [S/m]
% Springer 膜电导率公式 (Arrhenius 温度依赖 + 含水量依赖)
sf      = max(0, sigma_ref * (lam - 0.8) - 0.03);  % 含水量依赖项 (λ 小于 ~1.1 时为负, 截断为 0)
se      = exp(E_act_sigma / R_gas * (1/303.15 - 1/Tm));  % 温度修正 (Arrhenius 因子, 参考温度 303K)
sigma_m = max(sf * se, 0.01);          % 膜电导率, 设置最小下限 0.01 S/m (防止除零/数值问题)

%% 12. Nernst 可逆电位 E_N [V]
% E_N = E0 + dE0/dT*(T - T0) + (RT)/(2F)*ln(p_ca/p_ref)
% 注: 此处采用简化的 Nernst 方程, 以阴极压力为参考
En = E0 + dE0_dT * (Tm - 298.15) + (R_gas * Tm / (2 * F)) * log(p_ca / 101325);  % 可逆电位 [V]

%% 13. 催化层氧气分压 p_O2_cl [Pa] (考虑 GDL 传质损失)
psat   = 10^(A_sat - B_sat / (T_ca + C_sat));  % 阴极温度下饱和蒸汽压 [Pa]
pO2ch  = 0.21 * (p_ca - phi_ca * psat);        % 流道中氧气分压 [Pa] (干燥空气O2占21%)
% 菲克扩散: O2 穿过 GDL 的分压降 Δp = (RT*i_d*δ_gdl)/(4F*D_eff)
pO2cl  = pO2ch - (R_gas * T_ca * i_d * delta_gdl) / (4 * F * D_O2_eff);  % 催化层氧分压 [Pa]
p_O2_cl = max(pO2cl, 100);   % 输出催化层氧分压, 设置最小下限 100 Pa (避免负值或过低)

%% 14. 活化过电位 V_act [V]
% Tafel 类公式 (反双曲正弦形式, 兼顾小电流线性区和大电流 Tafel 区)
% V_act = (RT/2F) * asinh(i_d / (2*k_atC))
Vact = (R_gas * Tm / (2 * F)) * asinh(i_d / (2 * k_atC));  % 活化过电位 [V]

%% 15. 欧姆过电位 V_ohm [V]
% 欧姆定律: V_ohm = i_d * R_mem = i_d * (δ_mem / σ_m)
Vohm = i_d * delta_mem / sigma_m;  % 欧姆过电位 [V] (膜内质子传导电阻)

%% 16. 浓差过电位 V_conc [V]
% 简化经验公式: V_conc = k_O2 * (i_d / 10000)
% k_O2 为从实验极化曲线标定得到的经验常数
Vconc = k_O2 * (i_d / 10000);      % 浓差过电位 [V]

%% 17. 单电池电压 & 电堆总电压
U_cell = En - Vact - Vohm - Vconc;  % 单电池实际输出电压 [V]
V_st   = n_cell * U_cell;           % 电堆总电压 [V] (370 片串联)
