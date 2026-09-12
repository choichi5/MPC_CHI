%% ACC_RUN  메인 시나리오 폐루프 시뮬레이션 + 결과 그림
%
%  일상 주행(선행차 가감속) 상황에서 MO-ACC MPC 가 어떻게 동작하는지 본다.
%  확인 포인트
%    · 차간거리/속도가 선행차를 잘 따라가는가            (목표① 추종)
%    · u 와 Δu 가 한계값에 '정확히 붙는가'                (제약이 살아있는 증거)
%    · QP 1회 소요시간이 샘플링 주기보다 충분히 짧은가    (실시간성)
%
%  실행 : matlab -batch "acc_run"

clear; clc; close all;
set(groot,'defaultAxesFontName','Malgun Gothic','defaultTextFontName','Malgun Gothic');

S    = acc_setup();                  % 1~3단계 설계 (기본 옵션)
scen = acc_scenario('main', S.P.Ts);
R    = acc_simulate(S, scen);
P    = S.P;

%% ---- 수치 요약 ----------------------------------------------------------
fprintf('\n===== MAIN SCENARIO =====\n');
fprintf('  QP solve time  : %.2f ms/step  (Ts = %.0f ms)\n', R.tsolve_ms, P.Ts*1000);
fprintf('  QP failures    : %d / %d\n',        R.nfail, numel(R.t));
fprintf('  RMS dd         : %.3f m\n',         R.rms_dd);
fprintf('  RMS dv         : %.3f m/s\n',       R.rms_dv);
fprintf('  max |a_f|      : %.3f m/s^2  (limit %.1f)\n', R.max_af, P.ymax(3));
fprintf('  max |jerk|     : %.3f m/s^3\n',     R.max_jerk);
fprintf('  u  range       : [%.3f, %.3f]  (limit [%.1f, %.1f])\n', ...
        min(R.u),  max(R.u),  P.umin,  P.umax);
fprintf('  du range       : [%.3f, %.3f]  (limit [%.1f, %.1f])\n', ...
        min(R.du), max(R.du), P.dumin, P.dumax);
fprintf('  → u, du 가 한계에 정확히 붙으면 최적해가 제약 경계 위에 있다는 뜻이고,\n');
fprintf('    이는 dJ/dU=0 만으로는 절대 얻을 수 없는 해다.\n');

%% ---- 그림 --------------------------------------------------------------
fig = figure('Position',[60 60 1150 760],'Color','w');
tl  = tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
title(tl,'MO-ACC MPC 폐루프 응답 (main scenario)','FontWeight','bold');

acc_axes('① 차간거리','거리 [m]');
plot(R.t,R.d,'b','LineWidth',1.5);  plot(R.t,R.ddes,'k--','LineWidth',1);
yline(P.ds0,'r-.','LineWidth',1.2);
legend('실제 d','목표 d_{des}=d_0+t_h v_f','안전거리 d_{s0}','Location','best');

acc_axes('② 속도','속도 [m/s]');
plot(R.t,R.vp,'r','LineWidth',1.5); plot(R.t,R.vf,'b','LineWidth',1.5);
legend('선행차 v_p','내차 v_f','Location','best');

acc_axes('③ 차간거리 오차 (목표 0)','\Deltad [m]');
plot(R.t,R.dd,'b','LineWidth',1.5);
yline(P.ymax(1),'r--'); yline(P.ymin(1),'r--');

acc_axes('④ 상대속도 (목표 0)','\Deltav [m/s]');
plot(R.t,R.dv,'b','LineWidth',1.5);
yline(P.ymax(2),'r--'); yline(P.ymin(2),'r--');

acc_axes('⑤ 가속도 & 제어입력 (제약 활성화 확인)','가속도 [m/s^2]','시간 [s]');
plot(R.t,R.af,'b','LineWidth',1.5); plot(R.t,R.u,'m--','LineWidth',1.2);
plot(R.t,R.ap,'r:','LineWidth',1.2);
yline(P.umax,'k--'); yline(P.umin,'k--');
legend('실제 a_f','명령 u','선행차 a_p','u 한계','Location','best');

acc_axes('⑥ 최적화 변수 \Deltau (jerk 명령)','\Deltau [m/s^3]','시간 [s]');
plot(R.t,R.du,'b','LineWidth',1.2);
yline(P.dumax,'r--'); yline(P.dumin,'r--');

exportgraphics(fig,'docs/img/fig1_main.png','Resolution',140);
fprintf('\n[saved] docs/img/fig1_main.png\n');
