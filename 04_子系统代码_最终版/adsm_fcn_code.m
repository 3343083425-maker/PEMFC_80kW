function [dphi_hat_ca, dphi_hat_an, V_st_hat, s_sliding] = adsm_fcn(u, phi_hat_ca, phi_hat_an)
% ============================================================
% ADSM（自适应滑模）观测器（MATLAB Function 内嵌代码）
% ------------------------------------------------------------
% 目标
%   在 PEMFC 系统中，阴/阳极相对湿度通常难以直接测量。本观测器利用“可测电堆电压”
%   与“模型预测电压”的残差，构造滑模校正项，实现对湿度状态的在线估计。
%
% 观测器结构（概念）
%   估计状态的动态 = 标称动力学（nominal model） + 校正项（sliding correction）
%   - 标称动力学：与系统物理模型形式一致（湿度水量守恒）
%   - 校正项：由电压残差驱动，使估计电压逼近实测电压，从而间接逼近真实湿度
%
% 输入向量 u（由 Simulink Mux 打包）
%   u(1) = I         : 电流 [A]
%   u(2) = T_ca      : 阴极温度 [K]
%   u(3) = T_an      : 阳极温度 [K]
%   u(4) = p_ca      : 阴极总压力 [Pa]
%   u(5) = p_an      : 阳极总压力 [Pa]
%   u(6) = V_st_meas : 实测电堆电压 [V]
%
% 输入状态（由外部 Integrator 提供）
%   phi_hat_ca : 阴极相对湿度估计值 [-]
%   phi_hat_an : 阳极相对湿度估计值 [-]
%
% 输出
%   dphi_hat_ca : d(phi_hat_ca)/dt [1/s]
%   dphi_hat_an : d(phi_hat_an)/dt [1/s]
%   V_st_hat    : 预测电堆电压 [V]
%   s_sliding   : 滑模面（电压残差）[V]，用于观察收敛情况
%
% 数值稳定性处理
%   - 分母使用 max(..., eps) 防止除零
%   - 干气分压采用下限保护，避免负分压导致 NaN/Inf
%   - 饱和函数 sat(s/lambda_obs) 替代 sign(s)，削弱抖振
% ============================================================

%% 1. 物理常数
F       = 96485;          % 法拉第常数 [C/mol]
R_gas   = 8.314;          % 理想气体常数 [J/(mol·K)]

%% 2. 电堆几何与材料参数
A_fc        = 300e-4;      % 单电池有效面积 [m^2]
V_ca        = 0.005;       % 阴极流道体积 [m^3]
V_an        = 0.005;       % 阳极流道体积 [m^3]
delta_mem   = 8e-6;        % 膜厚 [m]
n_cell      = 370;         % 电堆单电池数

%% 3. 极化曲线拟合参数（来自标定）
k_atC   = 24.2514;         % 活化极化拟合参数
k_O2    = 0.4006;          % 浓差极化拟合参数

%% 4. 氧气传质参数（用于估算氧分压）
D_O2_eff    = 1.0e-6;      % 有效扩散系数 [m^2/s]
delta_gdl   = 0.5e-3;      % GDL 厚度 [m]

%% 5. Nernst 可逆电位参数
E0      = 1.229;           % 标准可逆电位 [V]
dE0_dT  = -0.85e-3;        % 温度系数 [V/K]

%% 6. 饱和蒸汽压 Antoine 系数
A_sat   = 7.0281;
B_sat   = 1668.21;
C_sat   = 228.0;

%% 7. 水管理相关经验参数
phi_en      = 0.5;         % 环境相对湿度（用于入口携水估算）[-]
nd_alpha    = 0.2;         % 电渗拖曳系数模型参数
nd_beta     = 0.05;
beta_star   = -0.19;       % 反扩散分配系数（负值表示阴极->阳极方向占优）
pg_star     = 0.54;        % 吹扫比例系数
hc_star     = 4.0;         % 阴极出口携水比例系数

%% 8. 膜电导率参数
sigma_ref   = 0.1;         % 参考系数 [S/m]
E_act_sigma = 1500;        % 活化能 [J/mol]

%% 9. 观测器增益（可调）
alpha_obs   = 10;          % 阴极滑模校正增益
K_obs       = 5;           % 阳极线性校正增益
lambda_obs  = 2;           % 边界层宽度（越大越平滑，但收敛更慢）

%% 10. 解包输入信号
I           = u(1);        % 电流 [A]
T_ca        = u(2);        % 阴极温度 [K]
T_an        = u(3);        % 阳极温度 [K]
p_ca        = u(4);        % 阴极压力 [Pa]
p_an        = u(5);        % 阳极压力 [Pa]
V_st_meas   = u(6);        % 实测电堆电压 [V]

%% 11. 中间量：电流密度、膜平均温度、膜平均湿度（估计值）
i_d     = I / A_fc;                        % 电流密度 [A/m^2]
Tm      = (T_ca + T_an) / 2;               % 膜平均温度 [K]
phim    = (phi_hat_ca + phi_hat_an) / 2;   % 膜平均湿度估计 [-]

%% 12. 由估计湿度计算膜含水量与电导率（用于欧姆过电位）
lam = 0.043 + 17.81 * phim - 39.85 * phim^2 + 36.0 * phim^3;
if phim <= 0, lam = 0.043; end
if phim > 1, lam = 14.0 + (phim - 1) * 8.0; end
sf          = max(0, sigma_ref * (lam - 0.8) - 0.03);
se          = exp(E_act_sigma / R_gas * (1/303.15 - 1/Tm));
sigma_hat   = max(sf * se, 0.01);          % 设置下限，避免 sigma 很小导致欧姆项发散

%% 13. 电压预测：由当前估计湿度计算 V_st_hat
En      = E0 + dE0_dT * (Tm - 298.15) + (R_gas * Tm / (2 * F)) * log(p_ca / 101325);
psat    = 10^(A_sat - B_sat / (T_ca + C_sat));
pO2ch   = 0.21 * (p_ca - phi_hat_ca * psat);
pO2cl   = pO2ch - (R_gas * T_ca * i_d * delta_gdl) / (4 * F * D_O2_eff);
pO2cl   = max(pO2cl, 100);

Vact    = (R_gas * Tm / (2 * F)) * asinh(i_d / (2 * k_atC));
Vohm    = i_d * delta_mem / sigma_hat;
Vconc   = k_O2 * (i_d / 10000);
U_hat   = En - Vact - Vohm - Vconc;
V_st_hat = n_cell * U_hat;

%% 14. 滑模面与校正项
% 滑模面定义为电压残差：s > 0 表示模型电压偏低，s < 0 表示模型电压偏高
s           = V_st_meas - V_st_hat;
s_sliding   = s;

% 连续饱和函数 sat(s/lambda_obs)，边界层内线性，边界层外饱和为 ±1
sarg = s / lambda_obs;
if sarg > 1
    sv = 1;
elseif sarg < -1
    sv = -1;
else
    sv = sarg;
end

% 校正项：
%   - 阴极使用滑模型校正（幅值受限），主要提供“方向性强”的驱动
%   - 阳极使用线性残差反馈校正，提供更平滑的补偿
corr_ca = alpha_obs * sv;
corr_an = K_obs * s;

%% 15. 标称阴极湿度动力学（与 Cathode 子系统形式一致，但使用估计状态）
psat_ca = 10^(A_sat - B_sat / (T_ca + C_sat));
rhosat_ca = psat_ca / (R_gas * T_ca);

lam_ca = 0.043 + 17.81 * phi_hat_ca - 39.85 * phi_hat_ca^2 + 36.0 * phi_hat_ca^3;
if phi_hat_ca <= 0, lam_ca = 0.043; end
if phi_hat_ca > 1, lam_ca = 14.0 + (phi_hat_ca - 1) * 8.0; end

nd_ca      = nd_alpha * lam_ca + nd_beta * (i_d / 10000);
nH2O_gen   = I / (2 * F);
nEO_ca     = nd_ca * I / F;
nO2c       = I / (4 * F);
nAir       = (nO2c * 1.5) / 0.21;
ndry_ca    = nAir * 0.79 + (nAir * 0.21 - nO2c);
den_ca     = max(p_ca - phi_hat_ca * psat_ca, 1e-6);
nH2Oout_ca = hc_star * (phi_hat_ca * psat_ca / den_ca) * ndry_ca;
nNet_ca    = nH2O_gen + nEO_ca - nH2Oout_ca;
dnom_ca    = nNet_ca / max(rhosat_ca * V_ca, 1e-10);

%% 16. 标称阳极湿度动力学（与 Anode 子系统形式一致，但使用估计状态）
psat_an     = 10^(A_sat - B_sat / (T_an + C_sat));
rhosat_an   = psat_an / (R_gas * T_an);

lam_an = 0.043 + 17.81 * phi_hat_an - 39.85 * phi_hat_an^2 + 36.0 * phi_hat_an^3;
if phi_hat_an <= 0, lam_an = 0.043; end
if phi_hat_an > 1, lam_an = 14.0 + (phi_hat_an - 1) * 8.0; end

nd_an      = nd_alpha * lam_an + nd_beta * (i_d / 10000);
nH2c       = I / (2 * F);

% 入口携水（以环境条件近似入口气体湿度）
pin        = phi_en * 10^(A_sat - B_sat / (298.15 + C_sat));
nH2in      = 1.5 * nH2c;
nH2Oin_an  = (pin / max(p_an - pin, 1)) * nH2in;

% 电渗拖曳与反扩散
nEO_an     = nd_an * I / F;
nBack      = beta_star * nd_an * I / F;

% 吹扫/排氢：观测器输入中没有阀开度，因此这里采用固定名义开度 0.05（工程化处理）
valve_nom  = 0.05;
nPurge     = pg_star * valve_nom * nH2c;
den_an     = max(p_an - phi_hat_an * psat_an, 1e-6);
nH2Op      = (phi_hat_an * psat_an / den_an) * nPurge;

% 过饱和时引入冷凝/排水项（与 Anode 子系统保持一致的形式）
nLiq  = 0;
nCond = 0;
if phi_hat_an > 1
    nLiq  = (phi_hat_an - 1) * psat_an * V_an / (R_gas * T_an) * valve_nom * 0.01;
    nCond = 10 * (phi_hat_an - 1) * rhosat_an * V_an;
end

nNet_an    = nH2Oin_an - nEO_an + nBack - nH2Op - nLiq - nCond;
dnom_an    = nNet_an / max(rhosat_an * V_an, 1e-10);

%% 17. 最终观测器输出（标称动态 + 校正项）
dphi_hat_ca = dnom_ca + corr_ca;
dphi_hat_an = dnom_an + corr_an;
