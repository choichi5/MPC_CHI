function R = acc_simulate(S, scen)
%ACC_SIMULATE  MO-ACC 폐루프 시뮬레이션 (Simulink 없이 순수 MATLAB).
%
%   R = ACC_SIMULATE(S, scen)
%     S    : acc_setup 결과
%     scen : acc_scenario 결과 (선행차 가속도 프로파일 + 초기조건)
%     R    : 시계열과 성능지표가 담긴 구조체
%
%   [플랜트와 제어기를 일부러 다르게 만든 이유]
%   제어기 내부 모델은 전진 오일러(영상 코드 그대로)지만, 여기 '진짜 차량'은
%   ZOH 정확 이산화(c2d)를 쓴다. 즉 약한 모델오차가 일부러 들어가 있다.
%   모델이 완벽하다는 비현실적 가정을 피하고, receding horizon 의 피드백이
%   그 오차를 흡수하는지 확인하기 위해서다.
%
%   See also ACC_SETUP, ACC_SOLVE, ACC_SCENARIO.

P  = S.P;
Ts = P.Ts;

%% ---- 플랜트(진짜 차량) : 상태 [dd; dv; af; vf] ---------------------------
%  제어기 모델(3상태)에 vf 를 하나 더 붙였다. 실제 차간거리
%  d = dd + d0 + tauh*vf 를 그려보려면 vf 가 필요하기 때문이다.
Ac4 = [0 1 -P.tauh 0;      % d(dd)/dt = dv - tauh*af
       0 0 -1      0;      % d(dv)/dt = -af + ap
       0 0 -1/P.TL 0;      % d(af)/dt = -af/TL + KL/TL*u
       0 0  1      0];     % d(vf)/dt = af
Bc4  = [0; 0; P.KL/P.TL; 0];
Gc4  = [0; 1; 0; 0];
sysd = c2d(ss(Ac4, [Bc4 Gc4], eye(4), 0), Ts, 'zoh');
Ap = sysd.A;  Bp = sysd.B(:,1);  Gp = sysd.B(:,2);

%% ---- 초기조건 -----------------------------------------------------------
N     = numel(scen.ap);
xc    = [scen.dd0; scen.vp0 - scen.vf0; 0; scen.vf0];
uprev = 0;                       % 확장 상태의 4번째 성분 = 직전 목표 가속도

nCol = 11;
log  = zeros(N, nCol);
nfail = 0;  tsolve = 0;

%% ---- 메인 루프 : 매 스텝 QP 를 다시 푼다 (Receding Horizon) --------------
for k = 1:N
    v  = scen.ap(k);             % 측정 외란 (레이더로 얻는다고 가정)
    xk = [xc(1:3); uprev];       % 확장 상태

    t0 = tic;
    [du, ef, slack] = acc_solve(S, xk, v);
    tsolve = tsolve + toc(t0);
    if ef ~= 1, nfail = nfail + 1; end

    u = uprev + du*Ts;           % Δu → u 환산 (최적화 변수가 변화율이므로)

    % 기록 : [dd dv af vf vp d u du ef d_des slack]
    d = xc(1) + P.d0 + P.tauh*xc(4);
    log(k,:) = [xc(1), xc(2), xc(3), xc(4), xc(4)+xc(2), d, ...
                u, du, ef, P.d0 + P.tauh*xc(4), slack];

    % 플랜트 한 스텝 진행. 계산한 입력열 중 '첫 번째'만 쓰고 나머지는 버린다.
    xc    = Ap*xc + Bp*u + Gp*v;
    uprev = u;
end

%% ---- 결과 정리 ----------------------------------------------------------
R.t  = (0:N-1)'*Ts;
R.ap = scen.ap(:);
names = {'dd','dv','af','vf','vp','d','u','du','exitflag','ddes','slack'};
for i = 1:nCol
    R.(names{i}) = log(:,i);
end
R.jerk = [0; diff(R.af)/Ts];     % 실제 jerk (승차감 지표)

% 성능지표
R.nfail     = nfail;                    % QP 실패 스텝 수 (0이어야 정상)
R.tsolve_ms = tsolve/N*1000;            % QP 1회 평균 소요시간 [ms]
R.rms_dd    = rms(R.dd);                % ① 추종 성능
R.rms_dv    = rms(R.dv);                % ① 추종 성능
R.fuelidx   = mean(R.af.^2);            % ② 연비 대리지표
R.max_jerk  = max(abs(R.jerk));         % ③ 승차감
R.max_af    = max(abs(R.af));
R.min_d     = min(R.d);                 % 안전
R.min_gap_margin = min(R.d - P.ds0);
end
