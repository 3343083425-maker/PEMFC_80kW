function dphi_an = anode_dyn_fcn(u, phi_an)
% ============================================================
% 阳极湿度动态方程（MATLAB Function 内嵌代码）
% ------------------------------------------------------------
% 目标
%   描述阳极侧气相水蒸气的质量守恒（工程简化模型），输出相对湿度的变化率 d(phi_an)/dt。
%
% 状态量（由外部 Integrator 保持）
%   phi_an : 阳极相对湿度 [-]
%
% 输入向量 u（由 Simulink Mux 打包）
%   u(1) = I       : 电流 [A]
%   u(2) = T_an    : 阳极温度 [K]
%   u(3) = p_an    : 阳极总压力 [Pa]
%   u(4) = valve_a : 排氢阀开度 [-]（通常 0~0.1）
%
% 输出
%   dphi_an : 阳极相对湿度变化率 [1/s]
%
% 基本关系（核心 ODE）
%   dphi_an/dt = nNet / (rho_sat * V_an)
%
% 水量收支的主要组成
%   - nH2Oin : 入口气体带入水蒸气
%   - nEO    : 电渗拖曳带走的水（阳极 -> 阴极）
%   - nBack  : 反扩散回补的水（阴极 -> 阳极，方向由 beta_star 决定）
%   - nH2Op  : 吹扫/排氢带走的水蒸气
%   - nLiq/nCond : 过饱和时的液态水排出与凝结（工程化附加项）
%
% 数值稳定性处理
%   - 所有分母采用 max(..., eps) 防止除零
%   - 干气分压 p_an - phi_an*p_sat 采用下限保护，避免负值导致 NaN/Inf
% ============================================================

%% 1. 物理常数与几何参数 (硬编码以适应 MATLAB Function 限制)
F       = 96485;        % 法拉第常数 [C/mol]
R_gas   = 8.314;        % 理想气体常数 [J/(mol·K)]
A_fc    = 300e-4;       % 单电池有效面积 [m^2] (300 cm^2 转换)
V_an    = 0.005;        % 阳极流道体积 [m^3]

%% 2. Antoine 饱和蒸汽压方程系数
% p_sat(T) = 10^(A - B/(T + C))  [Pa]
A_sat   = 7.0281;       % Antoine 系数 A
B_sat   = 1668.21;      % Antoine 系数 B
C_sat   = 228.0;        % Antoine 系数 C

%% 3. 环境与经验参数
phi_en      = 0.5;      % 环境相对湿度 [-] (50%)
beta_star   = -0.19;    % 名义水分分配比例系数 (反扩散方向为负: 阴极→阳极)
pg_star     = 0.54;     % 名义吹扫比例 [-]

%% 4. 电渗拖曳系数模型参数
% n_d(λ, i_d) = nd_alpha * λ + nd_beta * (i_d / 10000)
nd_alpha = 0.2;         % 电渗拖曳线性系数 (与膜含水量 λ 相关)
nd_beta  = 0.05;        % 电渗拖曳电流密度斜率

%% 5. 解包输入信号
I       = u(1);         % 负载电流 [A]
T_an    = u(2);         % 阳极温度 [K]
p_an    = u(3);         % 阳极总压力 [Pa]
valve_a = u(4);         % 排氢阀开度 [-] (无量纲, 0~0.1)

%% 6. 计算电流密度与饱和蒸汽参数
i_d     = I / A_fc;                             % 电流密度 [A/m^2]
p_sat   = 10^(A_sat - B_sat / (T_an + C_sat));  % 当前温度下的饱和蒸汽压 [Pa]
rho_sat = p_sat / (R_gas * T_an);               % 饱和蒸汽“摩尔浓度”近似 [mol/m^3]

%% 7. 膜含水量 λ 计算 (Springer 模型: λ = f(φ) 三次多项式拟合)
% λ(φ) = 0.043 + 17.81*φ - 39.85*φ^2 + 36.0*φ^3
lam = 0.043 + 17.81 * phi_an - 39.85 * phi_an^2 + 36.0 * phi_an^3;
if phi_an <= 0
    lam = 0.043;        % φ ≤ 0 时, λ 取最小值 (干态)
end
if phi_an > 1
    lam = 14.0 + (phi_an - 1) * 8.0;  % φ > 1 时 (过饱和/液态水), λ 线性外推
end

%% 8. 电渗拖曳系数
nd = nd_alpha * lam + nd_beta * (i_d / 10000);  % 电渗拖曳系数 (每个质子携带的水分子数)

%% 9. 氢气供给与反应消耗 [mol/s]
nH2c   = I / (2 * F);        % 氢气反应消耗量 (H2 → 2H+ + 2e-, 1 mol H2 对应 2 mol e-)
nH2in  = 1.5 * nH2c;        % 入口氢气供给量 (1.5 倍过量供氢, 保证阳极不缺氢)

%% 10. 入口水蒸气带入通量 [mol/s]
pin    = phi_en * 10^(A_sat - B_sat / (298.15 + C_sat));  % 入口氢气(环境)水蒸气分压 [Pa]
nH2Oin = (pin / max(p_an - pin, 1)) * nH2in;  % 入口带入水蒸气量 (基于分压比)

%% 11. 电渗拖曳 & 反扩散水通量 [mol/s]
nEO    = nd * I / F;                 % 电渗拖曳带走水量（阳极 -> 阴极）
nBack  = beta_star * nd * I / F;     % 反扩散回补水量（阴极 -> 阳极；beta_star<0 表示方向与电渗相反）

%% 12. 排氢阀吹扫水损失 [mol/s]
% 周期性排氢过程中随氢气排出的水蒸气
nPurge = pg_star * valve_a * nH2c;          % 吹扫“等效气体量”比例项（工程化简化）
den    = max(p_an - phi_an * p_sat, 1e-6);  % 干气体分压 (避免除零)
nH2Op  = (phi_an * p_sat / den) * nPurge;   % 吹扫排出的水蒸气量

%% 13. 液态水凝结与排水 (仅在过饱和 φ_an > 1 时触发)
nLiq  = 0;              % 液态水排出量 [mol/s] (默认无液态水)
nCond = 0;              % 水蒸气凝结量 [mol/s] (默认无凝结)
if phi_an > 1
    % 过饱和时, 多余水蒸气凝结为液态水并排出
    nLiq  = (phi_an - 1) * p_sat * V_an / (R_gas * T_an) * valve_a * 0.01;  % 液态水排出
    nCond = 10 * (phi_an - 1) * rho_sat * V_an;  % 凝结速率 (与过饱和度成正比)
end

%% 14. 净水通量与湿度变化率
% 净水量 = 入水 - 电渗损失 + 反扩散补充 - 吹扫损失 - 液态排水 - 凝结
nNet   = nH2Oin - nEO + nBack - nH2Op - nLiq - nCond;  % 净水量变化 [mol/s]
dphi_an = nNet / max(rho_sat * V_an, 1e-10);            % dφ_an/dt [1/s]
