function mdl = build_acc_simulink(Ts)
%BUILD_ACC_SIMULINK  영상 슬라이드 33 의 Simulink 모델을 코드로 생성
%  선행차 a_p -> [플랜트] -> e=[dd;dv;af],  u 는 z^-1 로 되먹임
%  -> Mux -> xk(4x1) -> [MPC : MATLAB Function(fcn)] -> u = a_fdes
if nargin < 1, Ts = 0.1; end
mdl = 'acc_mpc_model';

if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'],'file'), delete([mdl '.slx']); end
new_system(mdl);

add = @(src,name,pos,varargin) add_block(src,[mdl '/' name],'Position',pos,varargin{:});

% ---- 선행차 가속도 프로파일 (Clock -> MATLAB Function) ----
add('simulink/Sources/Clock','Clock',[30 190 60 220]);
add('simulink/User-Defined Functions/MATLAB Function','LeadAccel',[100 180 190 230]);

% ---- 플랜트 : 이산 상태공간 [dd; dv; af; vf] ----
add('simulink/Signal Routing/Mux','MuxPlantIn',[560 96 565 174],'Inputs','2');
add('simulink/Discrete/Discrete State-Space','Plant',[600 95 700 175], ...
    'A','Ap','B','Bp_all','C','eye(4)','D','zeros(4,2)','SampleTime','Ts');
add('simulink/Signal Routing/Demux','DemuxPlant',[730 95 735 175],'Outputs','4');

% ---- xk = [dd; dv; af; u(k-1)] ----
add('simulink/Signal Routing/Mux','MuxXk',[300 100 305 200],'Inputs','4');
add('simulink/Discrete/Unit Delay','UnitDelay',[230 250 270 290],'SampleTime','Ts');

% ---- MPC 제어기 ----
add('simulink/User-Defined Functions/MATLAB Function','MPC',[360 110 470 200]);

% ---- 기록 ----
outs = {'u','du','exitflag','dd','dv','af','vf','ap'};
for k = 1:numel(outs)
    add('simulink/Sinks/To Workspace',['tw_' outs{k}], ...
        [820 60+40*k 890 90+40*k],'VariableName',outs{k}, ...
        'SaveFormat','Structure With Time','SampleTime','-1');
end

% ---- MATLAB Function 블록 코드 주입 ----
sf = sfroot;
chLead = sf.find('-isa','Stateflow.EMChart','Path',[mdl '/LeadAccel']);
chLead.Script = sprintf([ ...
    'function ap = fcn(t)\n' ...
    '%%#codegen\n' ...
    'ap = 0;\n' ...
    'if t >= 10 && t < 15\n    ap =  1.0;\n' ...
    'elseif t >= 25 && t < 31\n    ap = -0.5;\n' ...
    'elseif t >= 45 && t < 50\n    ap =  0.5;\n' ...
    'end\n']);

chMPC = sf.find('-isa','Stateflow.EMChart','Path',[mdl '/MPC']);
chMPC.Script = sprintf([ ...
    'function [y, y1, y2] = fcn(xk, v)\n' ...
    '%%#codegen\n' ...
    'coder.extrinsic(''acc_qp_simulink'');\n' ...
    'du = 0; ef = 0;\n' ...
    '[du, ef] = acc_qp_simulink(xk, v);\n' ...
    'y  = xk(4,1) + du*%g;\n' ...
    'y1 = du;\n' ...
    'y2 = ef;\n'], Ts);

% ---- 배선 ----
L = @(a,b) add_line(mdl, a, b, 'autorouting','on');
L('Clock/1','LeadAccel/1');
L('LeadAccel/1','MuxPlantIn/2');
L('MPC/1','MuxPlantIn/1');
L('MuxPlantIn/1','Plant/1');
L('Plant/1','DemuxPlant/1');
L('DemuxPlant/1','MuxXk/1');
L('DemuxPlant/2','MuxXk/2');
L('DemuxPlant/3','MuxXk/3');
L('UnitDelay/1','MuxXk/4');
L('MuxXk/1','MPC/1');
L('LeadAccel/1','MPC/2');
L('MPC/1','UnitDelay/1');
L('MPC/1','tw_u/1');
L('MPC/2','tw_du/1');
L('MPC/3','tw_exitflag/1');
L('DemuxPlant/1','tw_dd/1');
L('DemuxPlant/2','tw_dv/1');
L('DemuxPlant/3','tw_af/1');
L('DemuxPlant/4','tw_vf/1');
L('LeadAccel/1','tw_ap/1');

set_param(mdl,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
              'FixedStep','Ts','StopTime','60');
save_system(mdl);
fprintf('[build_acc_simulink] %s.slx created\n', mdl);
end
