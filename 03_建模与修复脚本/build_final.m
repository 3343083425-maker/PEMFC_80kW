% ============================================================
% PEMFC_80kW 最终构建脚本（一步生成 .slx）
% ------------------------------------------------------------
% 功能说明
%   1) 自动创建名为 PEMFC_80kW 的 Simulink 模型，并搭建 5 个子系统：
%      - IC      : 输入工况（由电流查表得到 OER/压力/温度设定/阀开度等）
%      - Cathode : 阴极相对湿度动态（状态：phi_ca）
%      - Anode   : 阳极相对湿度动态（状态：phi_an）
%      - Voltage : 膜含水量/膜电导率/电压计算（输出：V_st 等）
%      - ADSM    : 自适应滑模观测器（估计 phi_hat_ca/phi_hat_an 并输出滑模面）
%   2) 使用 Goto/From 进行全局信号路由，减少“蜘蛛网”连线
%   3) 采用 ode15s 处理湿度动态等刚性微分方程
%
% 运行方式
%   先运行: 02_参数初始化\init.m
%   再运行: 本脚本 build_final.m
%
% 注意事项
%   - 本脚本会覆盖同名模型 PEMFC_80kW（若存在会删除/重建）
%   - MATLAB Function 的代码通过 Stateflow API 注入（fileread 外部 .m）
% ============================================================

if ~evalin('base','exist(''F'',''var'')'), error('请先运行 init.m'); end
m='PEMFC_80kW';

scriptDir = fileparts(mfilename('fullpath'));
projRoot   = fileparts(scriptDir);
codeDir    = fullfile(projRoot, '04_子系统代码_最终版');

try if bdIsLoaded(m), close_system(m,0); end; catch; end
try if exist([m '.slx'],'file'), delete([m '.slx']); end; catch; end
new_system(m); open_system(m);

% 求解器设置（湿度动态为一阶微分方程，且存在指数/饱和等非线性，通常偏刚性）
set_param(m,'Solver','ode15s','SolverType','Variable-step','RelTol','1e-4','AbsTol','1e-6','MaxStep','0.1','StopTime','600','StartTime','0');

%% S1: Input_Conditions（输入工况子系统）
% 输入: 电流 I [A]
% 输出（通过 Goto 全局标签发出）:
%   I, OER, p_ca, p_an, T_ca, T_an, valve_a
% 实现方法:
%   - 用 1-D Lookup Table，以 I_lookup 为横轴查表得到 OER/压力/温度设定/阀开度
%   - 压力单位从 kPa 转换为 Pa（乘 1000）
%   - 温度设定 Tset 通过“1 阶热惯性”变成实际阴极/阳极温度（用积分器实现）
s=[m '/IC'];
add_block('simulink/Ports & Subsystems/Subsystem',s); Simulink.SubSystem.deleteContents(s);

% IC/in：
%   子系统输入端口，输入电流 I [A]
add_block('simulink/Sources/In1',[s '/in']); set_param([s '/in'],'Position',[40,80,70,100]);

% 下面 5 个查表块都以电流 I 作为自变量（Breakpoints=I_lookup）
%   OER : 氧气过量比 [-]
%   pca : 阴极压力设定 [kPa]
%   pan : 阳极压力设定 [kPa]
%   Tset: 温度设定 [K]
%   va  : 排氢阀开度（用于阳极动态）[-]
nm={'OER','pca','pan','Tset','va'};
tb={'OER_lookup','p_ca_kPa_lookup','p_an_kPa_lookup','T_set_K_lookup','valve_a_lookup'};
for k=1:5
  b=[s '/' nm{k}]; add_block('simulink/Lookup Tables/1-D Lookup Table',b);
  set_param(b,'Position',[120,35+k*50,190,65+k*50],'Table',tb{k},'BreakpointsForDimension1','I_lookup');
  add_line(s,'in/1',[nm{k} '/1']);
end

% 压力单位换算：kPa -> Pa
%   - Gc 输出 p_ca [Pa]
%   - Ga 输出 p_an [Pa]
add_block('simulink/Math Operations/Gain',[s '/Gc']); set_param([s '/Gc'],'Gain','1000','Position',[250,85,290,115]); add_line(s,'pca/1','Gc/1');
add_block('simulink/Math Operations/Gain',[s '/Ga']); set_param([s '/Ga'],'Gain','1000','Position',[250,135,290,165]); add_line(s,'pan/1','Ga/1');

% 温度热惯性：
%   dT/dt = (Tset - T) / tau
% 实现结构：
%   Sum( +Tset -T ) -> Gain(1/tau) -> Integrator(IC=T0) -> 反馈到 Sum 的负端
% 说明：
%   这里不用 Transfer Fcn 的原因是 Transfer Fcn 的初值处理容易引入 0K 初始输出，
%   会导致能斯特电压等项瞬态异常；用 Integrator 显式设置初值更稳定。
%
% Sc/Gtc/Itc：
%   阴极温度一阶惯性通道，输出 T_ca [K]
add_block('simulink/Math Operations/Sum',[s '/Sc']); set_param([s '/Sc'],'Inputs','|+-','Position',[340,70,365,100]); add_line(s,'Tset/1','Sc/1');
add_block('simulink/Math Operations/Gain',[s '/Gtc']); set_param([s '/Gtc'],'Gain','1/80','Position',[390,70,420,100]); add_line(s,'Sc/1','Gtc/1');
add_block('simulink/Continuous/Integrator',[s '/Itc']); set_param([s '/Itc'],'InitialCondition','348','Position',[450,70,490,110]); add_line(s,'Gtc/1','Itc/1'); add_line(s,'Itc/1','Sc/2','autorouting','smart');

% Sa/Gta/Ita：
%   阳极温度一阶惯性通道，输出 T_an [K]
add_block('simulink/Math Operations/Sum',[s '/Sa']); set_param([s '/Sa'],'Inputs','|+-','Position',[340,120,365,150]); add_line(s,'Tset/1','Sa/1');
add_block('simulink/Math Operations/Gain',[s '/Gta']); set_param([s '/Gta'],'Gain','1/80','Position',[390,120,420,150]); add_line(s,'Sa/1','Gta/1');
add_block('simulink/Continuous/Integrator',[s '/Ita']); set_param([s '/Ita'],'InitialCondition','348','Position',[450,120,490,160]); add_line(s,'Gta/1','Ita/1'); add_line(s,'Ita/1','Sa/2','autorouting','smart');
% 通过 GotoTag 将信号广播给其他子系统
% 说明：
%   这里采用 TagVisibility=global，其他子系统使用 From 同名标签即可取信号，无需跨层连线。
%   各标签的单位/含义如下：
%     I       : 电流 [A]
%     OER     : 氧气过量比 [-]
%     p_ca    : 阴极压力 [Pa]
%     p_an    : 阳极压力 [Pa]
%     T_ca    : 阴极温度 [K]
%     T_an    : 阳极温度 [K]
%     valve_a : 排氢阀开度 [-]
gt={'I','OER','p_ca','p_an','T_ca','T_an','valve_a'};
gs={'in/1','OER/1','Gc/1','Ga/1','Itc/1','Ita/1','va/1'};
for k=1:7
  b=[s '/G_' gt{k}]; add_block('simulink/Signal Routing/Goto',b); set_param(b,'GotoTag',gt{k},'TagVisibility','global','Position',[470,70+k*50,520,90+k*50]);
  add_line(s,gs{k},['G_' gt{k} '/1']);
end
set_param(s,'Position',[50,50,250,620]);

%% S2: Cathode_Dynamics（阴极湿度动态）
% 状态: phi_ca（阴极相对湿度，典型范围 0~1，允许>1 表示过饱和趋势）
% 输入: I, T_ca, p_ca, OER（均来自 IC 子系统的 GotoTag）
% 实现方式:
%   - Mux 将 4 个输入打包为向量 u
%   - MATLAB Function 计算 dphi_ca = f(u, phi_ca)
%   - Integrator 对 dphi_ca 积分得到 phi_ca（初值 0.5）
% 关键细节:
%   - MATLAB Function 的端口数量会随脚本内容变化，因此必须先“注入代码”，再连线
s2=[m '/Cathode'];
add_block('simulink/Ports & Subsystems/Subsystem',s2); Simulink.SubSystem.deleteContents(s2);
ct={'I','T_ca','p_ca','OER'};

% Cathode 子系统使用 From 读取 IC 广播的标签（避免跨层连线）
for k=1:4, b=[s2 '/F_' ct{k}]; add_block('simulink/Signal Routing/From',b); set_param(b,'GotoTag',ct{k},'Position',[40,20+k*50,100,40+k*50]); end

% Mux：将 4 路标量合并为向量 u，作为 MATLAB Function 的第 1 个输入
add_block('simulink/Signal Routing/Mux',[s2 '/Mux']); set_param([s2 '/Mux'],'Inputs','4','Position',[140,40,155,230]);
for k=1:4, add_line(s2,['F_' ct{k} '/1'],['Mux/' num2str(k)]); end

% MATLAB Function f：
%   输入端口约定：
%     f/1 = u（4x1 向量）
%     f/2 = phi_ca（由积分器输出反馈）
%   输出端口约定：
%     f/1 = dphi_ca
add_block('simulink/User-Defined Functions/MATLAB Function',[s2 '/f']); set_param([s2 '/f'],'Position',[210,60,370,210]);
add_line(s2,'Mux/1','f/1');

% Integrator：
%   对 dphi_ca 积分得到 phi_ca，初值设置为 0.5（即 50% 相对湿度作为默认启动点）
add_block('simulink/Continuous/Integrator',[s2 '/Int']); set_param([s2 '/Int'],'InitialCondition','0.5','Position',[440,180,485,220]);

% 注入代码（将外部 .m 文件内容写入该 MATLAB Function 的脚本区）
rt=sfroot; ma=rt.find('-isa','Stateflow.Machine','Name',m);
chs=ma.find('-isa','Stateflow.EMChart');
for i=1:length(chs)
  if contains(chs(i).Path,'Cathode'), chs(i).Script=fileread(fullfile(codeDir,'cathode_dyn_fcn_code.m')); break; end
end

% 连线 (代码已注入，端口确定)
add_line(s2,'f/1','Int/1');
add_line(s2,'Int/1','f/2','autorouting','smart');

% Goto(phi_ca)：将阴极湿度广播给 Voltage 子系统/顶层显示等
add_block('simulink/Signal Routing/Goto',[s2 '/Gp']); set_param([s2 '/Gp'],'GotoTag','phi_ca','TagVisibility','global','Position',[550,180,600,205]);
add_line(s2,'Int/1','Gp/1');

% Out1：仅用于子系统内部可视化/调试（顶层主要通过 From(phi_ca) 取值）
add_block('simulink/Sinks/Out1',[s2 '/out']); set_param([s2 '/out'],'Position',[630,180,660,200]);
add_line(s2,'Int/1','out/1');
set_param(s2,'Position',[300,50,550,320]);
fprintf('Cathode OK\n');

%% S3: Anode_Dynamics（阳极湿度动态）
% 状态: phi_an（阳极相对湿度）
% 输入: I, T_an, p_an, valve_a
% 说明:
%   阳极包含排氢/吹扫（purge）对水蒸气带出的影响；当 phi_an>1 时引入简单冷凝/液态水项
s3=[m '/Anode'];
add_block('simulink/Ports & Subsystems/Subsystem',s3); Simulink.SubSystem.deleteContents(s3);
at={'I','T_an','p_an','valve_a'};

% Anode 子系统从全局标签读取输入
for k=1:4, b=[s3 '/F_' at{k}]; add_block('simulink/Signal Routing/From',b); set_param(b,'GotoTag',at{k},'Position',[40,20+k*50,100,40+k*50]); end

% Mux：合并为 u（4x1），约定顺序与 anode_dyn_fcn_code.m 一致
add_block('simulink/Signal Routing/Mux',[s3 '/Mux']); set_param([s3 '/Mux'],'Inputs','4','Position',[140,40,155,230]);
for k=1:4, add_line(s3,['F_' at{k} '/1'],['Mux/' num2str(k)]); end

% MATLAB Function f：
%   f/1 输入 u，f/2 输入 phi_an（由积分器输出反馈），f/1 输出 dphi_an
add_block('simulink/User-Defined Functions/MATLAB Function',[s3 '/f']); set_param([s3 '/f'],'Position',[210,60,370,210]);
add_line(s3,'Mux/1','f/1');

% Integrator：对 dphi_an 积分得到 phi_an，初值 0.5
add_block('simulink/Continuous/Integrator',[s3 '/Int']); set_param([s3 '/Int'],'InitialCondition','0.5','Position',[440,180,485,220]);

chs=ma.find('-isa','Stateflow.EMChart');
for i=1:length(chs)
  if contains(chs(i).Path,'Anode'), chs(i).Script=fileread(fullfile(codeDir,'anode_dyn_fcn_code.m')); break; end
end

add_line(s3,'f/1','Int/1');
add_line(s3,'Int/1','f/2','autorouting','smart');

% Goto(phi_an)：广播阳极湿度
add_block('simulink/Signal Routing/Goto',[s3 '/Gp']); set_param([s3 '/Gp'],'GotoTag','phi_an','TagVisibility','global','Position',[550,180,600,205]);
add_line(s3,'Int/1','Gp/1');

% Out1：用于查看/调试
add_block('simulink/Sinks/Out1',[s3 '/out']); set_param([s3 '/out'],'Position',[630,180,660,200]);
add_line(s3,'Int/1','out/1');
set_param(s3,'Position',[300,360,550,630]);
fprintf('Anode OK\n');

%% S4: Membrane_Voltage（膜含水量/电导率/电压模型）
% 输入: I, T_ca, T_an, p_ca, p_an, phi_ca, phi_an
% 输出:
%   f/1: V_st    电堆电压 [V]（同时用 GotoTag=V_st 广播）
%   f/2: U_cell  单电池电压 [V]
%   f/3: lambda_m 膜含水量（无量纲）
%   f/4: sigma_m  膜电导率 [S/m]（本模型中未向外使用，因此接 Terminator）
%   f/5: p_O2_cl  催化层氧分压估计 [Pa]（本模型中未向外使用，因此接 Terminator）
% 说明:
%   该子系统采用硬编码常数（与 init.m 一致）以避免 MATLAB Function 推断维度失败
s4=[m '/Voltage'];
add_block('simulink/Ports & Subsystems/Subsystem',s4); Simulink.SubSystem.deleteContents(s4);
vt={'I','T_ca','T_an','p_ca','p_an','phi_ca','phi_an'};

% Voltage 子系统输入全部通过 From 标签读取：
%   - I/T_ca/T_an/p_ca/p_an 来自 IC 子系统
%   - phi_ca/phi_an 来自阴/阳极动态子系统
for k=1:7, b=[s4 '/F_' vt{k}]; add_block('simulink/Signal Routing/From',b); set_param(b,'GotoTag',vt{k},'Position',[40,20+k*36,100,40+k*36]); end

% Mux：将 7 路输入合并为向量 u（顺序必须与 voltage_fcn_code.m 一致）
add_block('simulink/Signal Routing/Mux',[s4 '/Mux']); set_param([s4 '/Mux'],'Inputs','7','Position',[140,40,155,296]);
for k=1:7, add_line(s4,['F_' vt{k} '/1'],['Mux/' num2str(k)]); end

% MATLAB Function f：
%   输出端口约定：
%     f/1 = V_st（电堆电压，用于观测器与顶层显示）
%     f/2 = U_cell（单电池电压）
%     f/3 = lambda_m（膜含水量）
%     f/4 = sigma_m（膜电导率，当前模型未向外使用）
%     f/5 = p_O2_cl（催化层氧分压估计，当前模型未向外使用）
add_block('simulink/User-Defined Functions/MATLAB Function',[s4 '/f']); set_param([s4 '/f'],'Position',[200,60,400,310]);
add_line(s4,'Mux/1','f/1');

chs=ma.find('-isa','Stateflow.EMChart');
for i=1:length(chs)
  if contains(chs(i).Path,'Voltage'), chs(i).Script=fileread(fullfile(codeDir,'voltage_fcn_code.m')); break; end
end

add_block('simulink/Signal Routing/Goto',[s4 '/GV']); set_param([s4 '/GV'],'GotoTag','V_st','TagVisibility','global','Position',[500,60,550,85]);
add_line(s4,'f/1','GV/1');

% Out1/Out2：给子系统右侧留出可直接查看的端口（顶层也会从 Goto/From 取 V_st）
add_block('simulink/Sinks/Out1',[s4 '/o1']); set_param([s4 '/o1'],'Position',[620,60,650,80]); add_line(s4,'f/1','o1/1');
add_block('simulink/Sinks/Out1',[s4 '/o2']); set_param([s4 '/o2'],'Position',[620,100,650,120]); add_line(s4,'f/2','o2/1');

% Goto(lam_m)：广播膜含水量，便于后续扩展（例如热管理/加湿控制等）
add_block('simulink/Signal Routing/Goto',[s4 '/GL']); set_param([s4 '/GL'],'GotoTag','lam_m','TagVisibility','global','Position',[500,140,550,165]);
add_line(s4,'f/3','GL/1');

% Terminator：
%   这些输出当前不参与反馈回路，为避免未连接端口报警，使用终止块吸收信号
add_block('simulink/Sinks/Terminator',[s4 '/T4']); set_param([s4 '/T4'],'Position',[500,180,520,200]); add_line(s4,'f/4','T4/1');
add_block('simulink/Sinks/Terminator',[s4 '/T5']); set_param([s4 '/T5'],'Position',[500,220,520,240]); add_line(s4,'f/5','T5/1');
set_param(s4,'Position',[650,50,900,400]);
fprintf('Voltage OK\n');

%% S5: ADSM_Observer（自适应滑模观测器）
% 目标:
%   - 利用测得的电堆电压 V_st_meas 与模型预测电压 V_st_hat 的偏差，估计湿度状态
% 输入:
%   I, T_ca, T_an, p_ca, p_an, V_st（来自 Voltage 子系统的 GotoTag）
% 输出:
%   - phi_hat_ca / phi_hat_an（通过积分器输出并用 GotoTag 广播）
%   - s_sliding（滑模面信号，用于观测器收敛状态评估）
% 实现说明:
%   MATLAB Function 输出的是 d(phi_hat)/dt 与 V_st_hat、s_sliding
%   积分器 Ica/Ian 将 d(phi_hat)/dt 积分成 phi_hat（初值 0.5）
s5=[m '/ADSM'];
add_block('simulink/Ports & Subsystems/Subsystem',s5); Simulink.SubSystem.deleteContents(s5);
ot={'I','T_ca','T_an','p_ca','p_an','V_st'};

% ADSM 子系统输入：
%   这里的 V_st 来自 Voltage 子系统的 Goto(V_st)，相当于“可测信号”
%   在真实系统中 V_st_meas 是传感器测得的电堆电压，在仿真中直接取模型输出
for k=1:6, b=[s5 '/F_' ot{k}]; add_block('simulink/Signal Routing/From',b); set_param(b,'GotoTag',ot{k},'Position',[40,20+k*42,100,40+k*42]); end

% Mux：合并为观测器输入向量 u（顺序必须与 adsm_fcn_code.m 一致）
add_block('simulink/Signal Routing/Mux',[s5 '/Mux']); set_param([s5 '/Mux'],'Inputs','6','Position',[140,40,155,300]);
for k=1:6, add_line(s5,['F_' ot{k} '/1'],['Mux/' num2str(k)]); end

% MATLAB Function f（ADSM）：
%   端口约定（由 adsm_fcn_code.m 定义）：
%     输入:
%       f/1 = u
%       f/2 = phi_hat_ca（积分器 Ica 输出反馈）
%       f/3 = phi_hat_an（积分器 Ian 输出反馈）
%     输出:
%       f/1 = dphi_hat_ca
%       f/2 = dphi_hat_an
%       f/3 = V_st_hat
%       f/4 = s_sliding
add_block('simulink/User-Defined Functions/MATLAB Function',[s5 '/f']); set_param([s5 '/f'],'Position',[200,60,420,310]);
add_line(s5,'Mux/1','f/1');

% Ica/Ian：对观测器输出的 dphi_hat/dt 积分得到 phi_hat（初值 0.5）
add_block('simulink/Continuous/Integrator',[s5 '/Ica']); set_param([s5 '/Ica'],'InitialCondition','0.5','Position',[480,100,525,140]);
add_block('simulink/Continuous/Integrator',[s5 '/Ian']); set_param([s5 '/Ian'],'InitialCondition','0.5','Position',[480,160,525,200]);

chs=ma.find('-isa','Stateflow.EMChart');
for i=1:length(chs)
  if contains(chs(i).Path,'ADSM'), chs(i).Script=fileread(fullfile(codeDir,'adsm_fcn_code.m')); break; end
end

add_line(s5,'f/1','Ica/1');
add_line(s5,'f/2','Ian/1');
add_line(s5,'Ica/1','f/2','autorouting','smart');
add_line(s5,'Ian/1','f/3','autorouting','smart');

% 观测器估计值与滑模面输出：
%   - phi_hat_ca/phi_hat_an 作为“估计湿度”，与真实 phi_ca/phi_an 对照，评估收敛
%   - s_sliding 作为残差指标，绝对值越小通常代表观测器更接近真实状态
add_block('simulink/Signal Routing/Goto',[s5 '/Gca']); set_param([s5 '/Gca'],'GotoTag','phi_hat_ca','TagVisibility','global','Position',[600,100,650,125]);
add_line(s5,'Ica/1','Gca/1');
add_block('simulink/Signal Routing/Goto',[s5 '/Gan']); set_param([s5 '/Gan'],'GotoTag','phi_hat_an','TagVisibility','global','Position',[600,160,650,185]);
add_line(s5,'Ian/1','Gan/1');
add_block('simulink/Signal Routing/Goto',[s5 '/Gs']); set_param([s5 '/Gs'],'GotoTag','s_sliding','TagVisibility','global','Position',[600,280,650,305]);
add_line(s5,'f/4','Gs/1');
for k=1:4
  add_block('simulink/Sinks/Out1',[s5 '/o' num2str(k)]); set_param([s5 '/o' num2str(k)],'Position',[680,80+k*60,710,100+k*60]);
end
add_line(s5,'Ica/1','o1/1'); add_line(s5,'Ian/1','o2/1');
add_line(s5,'f/3','o3/1'); add_line(s5,'f/4','o4/1');
set_param(s5,'Position',[650,440,900,820]);
fprintf('ADSM OK\n');

%% Top（顶层测试激励与显示/记录）
% 顶层做一件事：提供电流阶跃，观察电堆电压与湿度/观测器结果
% - Step: 300s 时从 150A 跳变到 270A（用于动态响应测试）
% - ScopeV: 观察 V_st
% - ScopeH: 同时观察 phi_ca/phi_an 以及估计值 phi_hat_ca/phi_hat_an
% - ScopeS: 观察滑模面 s_sliding
% - To Workspace: 输出到工作区变量，便于后处理绘图
add_block('simulink/Sources/Step',[m '/Step']); set_param([m '/Step'],'Time','300','Before','150','After','270','Position',[50,350,100,380]);
add_line(m,'Step/1','IC/1');

% 三个示波器：
%   ScopeV：只看电堆电压
%   ScopeH：对比真实湿度与观测器估计湿度（4 路输入）
%   ScopeS：查看滑模面残差 s_sliding
add_block('simulink/Sinks/Scope',[m '/ScopeV']); set_param([m '/ScopeV'],'Position',[1020,50,1100,110]);
add_block('simulink/Sinks/Scope',[m '/ScopeH']); set_param([m '/ScopeH'],'Position',[1020,130,1100,260]); set_param([m '/ScopeH'],'NumInputPorts','4');
add_block('simulink/Sinks/Scope',[m '/ScopeS']); set_param([m '/ScopeS'],'Position',[1020,290,1100,350]);

% To Workspace：
%   将关键曲线输出到 MATLAB 工作区变量，便于后处理（画图、保存、参数辨识等）
add_block('simulink/Sinks/To Workspace',[m '/TwV']); set_param([m '/TwV'],'VariableName','V_st_log','Position',[1080,50,1130,70]);
add_block('simulink/Sinks/To Workspace',[m '/TwS']); set_param([m '/TwS'],'VariableName','s_log','Position',[1080,290,1130,310]);
add_block('simulink/Sinks/To Workspace',[m '/TwT']); set_param([m '/TwT'],'VariableName','tout_log','Position',[1080,330,1130,350]);

ht={'phi_ca','phi_an','phi_hat_ca','phi_hat_an'};
for k=1:4
  add_block('simulink/Signal Routing/From',[m '/F_' ht{k}]); set_param([m '/F_' ht{k}],'GotoTag',ht{k},'Position',[960,130+(k-1)*30,1000,150+(k-1)*30]);
  add_line(m,['F_' ht{k} '/1'],['ScopeH/' num2str(k)]);
end

% From(V_st)：
%   电堆电压既送入示波器 ScopeV，也输出到 TwV（工作区变量 V_st_log）
add_block('simulink/Signal Routing/From',[m '/F_V']); set_param([m '/F_V'],'GotoTag','V_st','Position',[960,60,1000,85]);
add_line(m,'F_V/1','ScopeV/1'); add_line(m,'F_V/1','TwV/1');

% From(s_sliding)：
%   滑模面残差送入示波器 ScopeS，也输出到 TwS（工作区变量 s_log）
add_block('simulink/Signal Routing/From',[m '/F_s']); set_param([m '/F_s'],'GotoTag','s_sliding','Position',[960,300,1000,320]);
add_line(m,'F_s/1','ScopeS/1'); add_line(m,'F_s/1','TwS/1');
set_param([m '/TwT'],'Position',[1080,330,1130,350]);

% Clock：
%   直接把仿真时间输出到 TwT（工作区变量 tout_log），方便与其他日志做对齐
add_block('simulink/Sources/Clock',[m '/Clock']); set_param([m '/Clock'],'Position',[950,330,980,350]);
add_line(m,'Clock/1','TwT/1');

fprintf('Top OK\n');

% ============================================================
% 自动排版与布线（让连线尽量笔直、减少交叠）
% ------------------------------------------------------------
% 说明：
%   Simulink 的“自动整理图形/自动布线”在不同版本的表现略有差异。
%   这里采用官方提供的自动排版接口，对顶层与各子系统分别执行一次，
%   通常能明显减少折线与交叠，让信号走线更直观。
% ============================================================
try
  Simulink.BlockDiagram.arrangeSystem(m);
  ss=find_system(m,'SearchDepth',1,'BlockType','SubSystem');
  for k=1:numel(ss)
    Simulink.BlockDiagram.arrangeSystem(ss{k});
  end
catch
end

save_system(m);
fprintf('=== BUILD COMPLETE ===\n');
