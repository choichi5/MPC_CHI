%% RUN_ACC_SIMULINK  Simulink 모델 생성 + 실행 + 순수 MATLAB 결과와 교차검증
clear; clc; close all; clear acc_qp_simulink;
set(groot,'defaultAxesFontName','Malgun Gothic','defaultTextFontName','Malgun Gothic');

Ts = 0.1;
S_SIMULINK = acc_setup('umin',-1.5,'umax',0.6,'useSoft',true,'rhoEps',1e3);
S = S_SIMULINK;

% ---- 플랜트 이산화 (Simulink 블록 파라미터로 사용) ----
Ac4 = [0 1 -S.P.tauh 0; 0 0 -1 0; 0 0 -1/S.P.TL 0; 0 0 1 0];
Bc4 = [0;0;S.P.KL/S.P.TL;0];  Gc4 = [0;1;0;0];
sysd   = c2d(ss(Ac4,[Bc4 Gc4],eye(4),0), Ts, 'zoh');
Ap     = sysd.A;
Bp_all = sysd.B;
x0     = [5; 0; 0; 20];        % [dd; dv; af; vf]

mdl = build_acc_simulink(Ts);
set_param([mdl '/Plant'],'InitialCondition','x0');

t0 = tic;  out = sim(mdl);  tsim = toc(t0);
fprintf('[sim] %s done in %.1f s\n', mdl, tsim);

tS  = out.u.time;
uS  = out.u.signals.values(:);   ddS = out.dd.signals.values(:);
dvS = out.dv.signals.values(:);  afS = out.af.signals.values(:);
vfS = out.vf.signals.values(:);  efS = out.exitflag.signals.values(:);
dS  = ddS + S.P.d0 + S.P.tauh*vfS;

% ---- 동일 조건 순수 MATLAB 루프와 비교 ----
scen = acc_scenario('main', Ts);
R    = acc_simulate(S, scen);
n = min(numel(tS), numel(R.t));

fprintf('\n===== Simulink vs pure-MATLAB =====\n');
fprintf('  max |dd diff| = %.3e m\n',     max(abs(ddS(1:n)-R.dd(1:n))));
fprintf('  max |af diff| = %.3e m/s^2\n', max(abs(afS(1:n)-R.af(1:n))));
fprintf('  max |u  diff| = %.3e m/s^2\n', max(abs(uS(1:n) -R.u(1:n))));
fprintf('  QP fail (Simulink) = %d / %d\n', sum(efS~=1), numel(efS));

f4 = figure('Position',[60 60 1100 620],'Color','w');
tl = tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
title(tl,'Simulink 모델 실행 결과 (빨간 점선 = 순수 MATLAB 루프)','FontWeight','bold');

nexttile; hold on; grid on;
plot(tS,dS,'b','LineWidth',1.6); plot(R.t,R.d,'r--','LineWidth',1.1);
yline(S.P.ds0,'k-.'); ylabel('차간거리 d [m]'); title('① 차간거리');
legend('Simulink','MATLAB','Location','best');

nexttile; hold on; grid on;
plot(tS,vfS,'b','LineWidth',1.6); plot(tS,vfS+dvS,'r','LineWidth',1.2);
ylabel('속도 [m/s]'); title('② 속도'); legend('v_f','v_p','Location','best');

nexttile; hold on; grid on;
plot(tS,afS,'b','LineWidth',1.6); plot(tS,uS,'m--','LineWidth',1.2);
yline(S.P.umax,'k:'); yline(S.P.umin,'k:');
ylabel('가속도 [m/s^2]'); xlabel('시간 [s]'); title('③ a_f 와 명령 u');
legend('a_f','u','Location','best');

nexttile; hold on; grid on;
plot(tS,ddS,'b','LineWidth',1.6); plot(R.t,R.dd,'r--','LineWidth',1.1);
ylabel('\Deltad [m]'); xlabel('시간 [s]'); title('④ 차간거리 오차');
exportgraphics(f4,'docs/img/fig4_simulink.png','Resolution',140);
fprintf('\n[saved] docs/img/fig4_simulink.png\n');
