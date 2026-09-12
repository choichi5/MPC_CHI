%% ACC_EXPERIMENTS  MPC의 핵심 성질을 드러내는 4가지 비교 실험
%
%  실험1  제약 ON/OFF        → 제약이 MPC의 존재 이유임을 보인다
%  실험2  F 지수 i vs p      → 틀린 예측행렬을 MPC가 '조용히 삼키는' 현상
%  실험3a umin 영상 vs 논문  → 영상 코드의 u 한계가 뒤바뀐 것인지 판정
%  실험3b hard vs soft       → 급제동에서 제약이 infeasible 이 되는 문제와 해법
%
%  실행 : matlab -batch "acc_experiments"

clear; clc; close all;
set(groot,'defaultAxesFontName','Malgun Gothic','defaultTextFontName','Malgun Gothic');

Ts      = 0.1;
scMain  = acc_scenario('main',   Ts);
scBrk1  = acc_scenario('brake2', Ts);   % -1.5 m/s^2, 4초
scBrk2  = acc_scenario('brake',  Ts);   % -3.0 m/s^2, 3초

row = @(n,a,b)     fprintf('  %-24s %12.3f %12.3f\n', n, a, b);
row3= @(n,a,b,c)   fprintf('  %-24s %10.2f %10.2f %10.2f\n', n, a, b, c);

%% ===== 실험 1 : 제약 ON vs OFF ==========================================
%  제약을 모두 끄면 본문의 해석해 U* = -H\f 와 동등해진다.
Ron  = acc_simulate(acc_setup(), scMain);
Roff = acc_simulate(acc_setup('useIneq',false,'useDuBounds',false), scMain);
Pm   = acc_params();

fprintf('===== 실험1. Constraints ON vs OFF (main) =====\n');
fprintf('  %-24s %12s %12s\n','','ON','OFF');
row('RMS dd [m]',        Ron.rms_dd,          Roff.rms_dd);
row('RMS dv [m/s]',      Ron.rms_dv,          Roff.rms_dv);
row('max |u| [m/s2]',    max(abs(Ron.u)),     max(abs(Roff.u)));
row('max |du| [m/s3]',   max(abs(Ron.du)),    max(abs(Roff.du)));
row('max |jerk| [m/s3]', Ron.max_jerk,        Roff.max_jerk);
fprintf('  한계 : u ∈ [%.1f %.1f], du ∈ [%.1f %.1f]\n', Pm.umin,Pm.umax,Pm.dumin,Pm.dumax);
fprintf('  OFF 위반 : u %d스텝, du %d스텝 / %d\n', ...
        sum(Roff.u > Pm.umax+1e-6 | Roff.u < Pm.umin-1e-6), ...
        sum(abs(Roff.du) > Pm.dumax+1e-6), numel(Roff.t));

%% ===== 실험 2 : F 지수 i(정상) vs p(영상 화면 그대로) ====================
Rbug = acc_simulate(acc_setup('fixFexp',false), scMain);
fprintf('\n===== 실험2. F exponent : i (fixed) vs p (as-on-slide) =====\n');
fprintf('  %-24s %12s %12s\n','','i (정상)','p (영상)');
row('RMS dd [m]',   Ron.rms_dd,   Rbug.rms_dd);
row('RMS dv [m/s]', Ron.rms_dv,   Rbug.rms_dv);
row('max |a_f|',    Ron.max_af,   Rbug.max_af);
row('max |jerk|',   Ron.max_jerk, Rbug.max_jerk);
fprintf('  → 발산하지 않는다. 예측이 틀려도 receding horizon 피드백이 가려준다.\n');
fprintf('    그래서 acc_verify 의 예측행렬 검증이 반드시 필요하다.\n');

%% ===== 실험 3a : umin/umax 는 뒤바뀐 것인가 =============================
Rvid = acc_simulate(acc_setup(),                            scBrk1);  % 영상 [-0.6, 1.5]
Rpap = acc_simulate(acc_setup('umin',-1.5,'umax',0.6),      scBrk1);  % 논문 [-1.5, 0.6]

fprintf('\n===== 실험3a. 중간 제동 (a_p=-1.5, 4s) =====\n');
fprintf('  %-24s %12s %12s\n','','영상[-0.6,1.5]','논문[-1.5,0.6]');
row('min a_f [m/s2]', min(Rvid.af), min(Rpap.af));
row('min dv  [m/s]',  min(Rvid.dv), min(Rpap.dv));
row('min dd  [m]',    min(Rvid.dd), min(Rpap.dd));
fprintf('  %-24s %12d %12d\n','QP 실패 스텝', Rvid.nfail, Rpap.nfail);
fprintf('  → 영상 값은 감속이 0.6에 막혀 dv 제약(-3)이 깨지고 QP가 실패한다.\n');

%% ===== 실험 3b : hard vs soft constraint (급제동) =======================
base  = {'umin',-1.5,'umax',0.6};
Rhard = acc_simulate(acc_setup(base{:}),                                 scBrk2);
Rsoft = acc_simulate(acc_setup(base{:},'useSoft',true,'rhoEps',1e3),     scBrk2);

fprintf('\n===== 실험3b. 급제동 (a_p=-3, 3s), 논문 u한계 =====\n');
fprintf('  %-24s %10s %10s %10s\n','','hard','soft','(한계)');
row3('QP 실패 스텝',   Rhard.nfail,  Rsoft.nfail,  0);
row3('min 차간거리 [m]',min(Rhard.d), min(Rsoft.d), Pm.ds0);
row3('min a_f [m/s2]', min(Rhard.af),min(Rsoft.af),-1.5);
row3('max slack eps',  0,            max(Rsoft.slack), NaN);
fprintf('  → hard 는 QP가 풀리지 않아 제동을 못 하고 추돌(거리 음수).\n');
fprintf('    soft 는 slack 으로 제약을 잠시 풀어 풀 브레이크를 끝까지 낸다.\n');

%% ===== 그림 1 : 실험 1 + 2 ==============================================
f2 = figure('Position',[60 60 1150 700],'Color','w');
tl = tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
title(tl,'실험 1·2 : 제약의 효과 / F 행렬 지수 버그의 영향','FontWeight','bold');

acc_axes('E1-① 제어입력 : 제약 OFF는 한계를 넘는다','u [m/s^2]');
plot(Roff.t,Roff.u,'r--','LineWidth',1.3); plot(Ron.t,Ron.u,'b','LineWidth',1.5);
yline(Pm.umax,'k:','LineWidth',1.2); yline(Pm.umin,'k:','LineWidth',1.2);
legend('제약 OFF','제약 ON','u 한계','Location','best');

acc_axes('E1-② \Deltau : 제약 OFF는 한계의 7배까지 튄다','\Deltau [m/s^3]');
plot(Roff.t,Roff.du,'r--','LineWidth',1.1); plot(Ron.t,Ron.du,'b','LineWidth',1.3);
yline(Pm.dumax,'k:'); yline(Pm.dumin,'k:');

acc_axes('E2-① 차간거리 오차','\Deltad [m]','시간 [s]');
plot(Ron.t,Ron.dd,'b','LineWidth',1.5); plot(Rbug.t,Rbug.dd,'r--','LineWidth',1.3);
legend('F 지수 = i (정상)','F 지수 = p (영상)','Location','best');

acc_axes('E2-② 가속도 응답','a_f [m/s^2]','시간 [s]');
plot(Ron.t,Ron.af,'b','LineWidth',1.5); plot(Rbug.t,Rbug.af,'r--','LineWidth',1.3);

exportgraphics(f2,'docs/img/fig2_experiments.png','Resolution',140);

%% ===== 그림 2 : 실험 3 ==================================================
f3 = figure('Position',[50 50 1180 720],'Color','w');
tl = tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
title(tl,'실험 3 : 제동 상황 — u 한계값과 constraint softening','FontWeight','bold');

acc_axes('E3a-① 감속 능력','a_f [m/s^2]');
plot(Rvid.t,Rvid.af,'r--','LineWidth',1.5); plot(Rpap.t,Rpap.af,'b','LineWidth',1.5);
plot(Rvid.t,Rvid.ap,'k:','LineWidth',1.2);
yline(-0.6,'r:'); yline(-1.5,'b:');
legend('영상 u_{min}=-0.6','논문 u_{min}=-1.5','선행차 a_p','Location','best');

acc_axes('E3a-② 상대속도 (제약 -3)','\Deltav [m/s]');
plot(Rvid.t,Rvid.dv,'r--','LineWidth',1.5); plot(Rpap.t,Rpap.dv,'b','LineWidth',1.5);
yline(-3,'k-.','LineWidth',1.2);

acc_axes('E3a-③ QP 성공 여부','exitflag');
plot(Rvid.t,Rvid.exitflag,'r--','LineWidth',1.5);
plot(Rpap.t,Rpap.exitflag,'b','LineWidth',1.5); ylim([-3.5 1.5]);

acc_axes('E3b-① 급제동 : 차간거리','차간거리 d [m]','시간 [s]');
plot(Rhard.t,Rhard.d,'r--','LineWidth',1.5); plot(Rsoft.t,Rsoft.d,'b','LineWidth',1.5);
yline(Pm.ds0,'k-.','LineWidth',1.3); yline(0,'k-','LineWidth',1);
legend('hard constraint','soft constraint','d_{s0}','Location','best');

acc_axes('E3b-② 제동 명령','a_f [m/s^2]','시간 [s]');
plot(Rhard.t,Rhard.af,'r--','LineWidth',1.5); plot(Rsoft.t,Rsoft.af,'b','LineWidth',1.5);
plot(Rhard.t,Rhard.ap,'k:','LineWidth',1.2);

acc_axes('E3b-③ slack 이 제약을 얼마나 완화했나','slack \epsilon','시간 [s]');
yyaxis left;  plot(Rsoft.t,Rsoft.slack,'b','LineWidth',1.5); ylabel('slack \epsilon');
yyaxis right; plot(Rhard.t,Rhard.exitflag,'r--','LineWidth',1.5); ylabel('hard exitflag');

exportgraphics(f3,'docs/img/fig3_braking.png','Resolution',140);
fprintf('\n[saved] docs/img/fig2_experiments.png, docs/img/fig3_braking.png\n');
