function dphi_ca = cathode_dyn_fcn(u, phi_ca)
% ============================================================
% 阴极湿度动态方程（MATLAB Function 内嵌代码）
% ------------------------------------------------------------
% 目标
%   描述阴极侧气相水蒸气的质量守恒（工程简化模型），输出相对湿度的变化率 d(phi_ca)/dt。
%
% 状态量（由外部 Integrator 保持）
%   phi_ca : 阴极相对湿度 [-]
%
% 输入向量 u（由 Simulink Mux 打包）
%   u(1) = I    : 电流 [A]
%   u(2) = T_ca : 阴极温度 [K]
%   u(3) = p_ca : 阴极总压力 [Pa]
%   u(4) = OER  : 氧气过量比 [-]
%
% 输出
%   dphi_ca : 阴极相对湿度变化率 [1/s]
%
% 基本关系（核心 ODE）
%   dphi_ca/dt = nNet / (rho_sat * V_ca)
%   - nNet    : 阴极控制体中“水蒸气净摩尔变化率” [mol/s]
%   - rho_sat : 当前温度下的饱和水蒸气浓度近似 p_sat/(R*T) [mol/m^3]
%   - V_ca    : 阴极控制体体积 [m^3]
%
% 数值稳定性处理
%   1) 所有分母采用 max(..., eps) 防止除零
%   2) 干气分压 p_ca - phi_ca*p_sat 采用下限保护，避免出现负值导致 NaN
%   3) phi_ca>1（过饱和）时，对膜含水量 lambda 进行线性外推（工程化处理）
% ============================================================

%% 1. 物理常数与几何参数 (硬编码以适应 MATLAB Function 限制)
F       = 96485;        % 法拉第常数 [C/mol]
R_gas   = 8.314;        % 理想气体常数 [J/(mol·K)]
A_fc    = 300e-4;       % 单电池有效面积 [m^2] (300 cm^2 转换)
V_ca    = 0.005;        % 阴极流道体积 [m^3]

%% 2. Antoine 饱和蒸汽压方程系数
% p_sat(T) = 10^(A - B/(T + C))  [Pa]
A_sat   = 7.0281;       % Antoine 系数 A
B_sat   = 1668.21;      % Antoine 系数 B
C_sat   = 228.0;        % Antoine 系数 C

%% 3. 环境与经验参数
phi_en  = 0.5;          % 环境相对湿度 [-] (50%)
hc_star = 4.0;          % 名义流出比例系数 [-]

%% 4. 电渗拖曳系数模型参数
% n_d(λ, i_d) = nd_alpha * λ + nd_beta * (i_d / 10000)
nd_alpha = 0.2;         % 电渗拖曳线性系数 (与膜含水量 λ 相关)
nd_beta  = 0.05;        % 电渗拖曳电流密度斜率

%% 5. 解包输入信号
I   = u(1);             % 负载电流 [A]
T_ca = u(2);            % 阴极温度 [K]
p_ca = u(3);            % 阴极总压力 [Pa]
OER = u(4);             % 过氧比 (实际供氧量 / 反应消耗氧量)

%% 6. 计算电流密度与饱和蒸汽参数
i_d    = I / A_fc;                              % 电流密度 [A/m^2]
p_sat  = 10^(A_sat - B_sat / (T_ca + C_sat));   % 当前温度下的饱和蒸汽压 [Pa]
rho_sat = p_sat / (R_gas * T_ca);               % 饱和蒸汽“摩尔浓度”近似 [mol/m^3]

%% 7. 膜含水量 λ 计算 (Springer 模型: λ = f(φ) 三次多项式拟合)
% λ(φ) = 0.043 + 17.81*φ - 39.85*φ^2 + 36.0*φ^3
lam = 0.043 + 17.81 * phi_ca - 39.85 * phi_ca^2 + 36.0 * phi_ca^3;
if phi_ca <= 0
    lam = 0.043;        % φ ≤ 0 时, λ 取最小值 (干态)
end
if phi_ca > 1
    lam = 14.0 + (phi_ca - 1) * 8.0;  % φ > 1 时 (过饱和/液态水), λ 线性外推
end

%% 8. 电渗拖曳与反应生成水通量 [mol/s]
nd      = nd_alpha * lam + nd_beta * (i_d / 10000);  % 电渗拖曳系数 (每个质子携带的水分子数)
nH2O_gen = I / (2 * F);                % 阴极反应生成水速率 (O2 + 4H+ + 4e- → 2H2O)
nEO      = nd * I / F;                 % 电渗拖曳从阳极侧带到阴极侧的水通量 (每质子带 nd 个水)

%% 9. 气体供给与进出口通量计算 [mol/s]
nO2c   = I / (4 * F);              % 氧气反应消耗量 (1 mol O2 对应 4 mol e-)
nO2in  = OER * nO2c;               % 入口氧气供给量 (过氧比 × 消耗量)
nAir   = nO2in / 0.21;             % 入口干空气总量 (O2 占空气体积分数 21%)
pin    = phi_en * 10^(A_sat - B_sat / (298.15 + C_sat));  % 入口空气(环境)水蒸气分压 [Pa]
nH2Oin = (pin / max(p_ca - pin, 1)) * nAir;   % 入口带入水蒸气量 (用分压比近似)
nN2in  = nAir * 0.79;              % 入口氮气量 (占空气 79%)
nO2out = nO2in - nO2c;             % 出口未消耗氧气量
ndry   = nO2out + nN2in;           % 出口干气体总量 (O2 + N2)

%% 10. 出口水蒸气带出通量 [mol/s]
% 基于亨利/分压原理：出口水蒸汽量 = hc_star * (φ*p_sat / (p-φ*p_sat)) * ndry
den     = max(p_ca - phi_ca * p_sat, 1e-6);   % 干气体分压 (避免除零)
nH2Oout = hc_star * (phi_ca * p_sat / den) * ndry;  % 出口水蒸气通量

%% 11. 净水通量与湿度变化率
nNet   = nH2O_gen + nEO + nH2Oin - nH2Oout;   % 净水量变化 [mol/s]
% 湿度变化率 = 净水通量 / (饱和蒸汽密度 * 流道体积)
dphi_ca = nNet / max(rho_sat * V_ca, 1e-10);   % dφ_ca/dt [1/s]
