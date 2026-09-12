function [du, ef, slack] = acc_solve(S, xk, v)
%ACC_SOLVE  MPC 4단계 — 현재 상태에서 QP를 한 번 풀어 최적 입력증분을 구한다.
%
%   [du, ef, slack] = ACC_SOLVE(S, xk, v)
%
%   입력
%     S   : acc_setup 이 만든 설계 결과 (오프라인 행렬들)
%     xk  : 확장 상태 [dd; dv; af; u(k-1)]  (4x1)
%           ※ 4번째는 센서값이 아니라 '제어기가 직전에 낸 출력'이다.
%              Simulink 에서는 z^-1 블록으로 되먹여 만든다.
%     v   : 선행차 가속도 a_p (측정 외란, 스칼라)
%
%   출력
%     du    : 최적 입력증분열의 첫 원소 Δu(k)  ← 이것만 쓴다(Receding Horizon)
%     ef    : quadprog exitflag (1이면 정상 수렴, -2면 해가 존재하지 않음)
%     slack : 제약 완화량 ε (useSoft=false 면 항상 0)
%
%   실제 입력으로 환산하려면 :  u(k) = xk(4) + du*Ts
%   최적화 변수가 가속도의 '변화율'이기 때문에 한 번 적분해 주는 것이다.
%
%   ── 이 함수가 프로젝트에서 QP를 푸는 유일한 지점이다. ──
%   순수 MATLAB 루프(acc_simulate)와 Simulink 블록(acc_qp_simulink)이 모두
%   여기를 호출하므로 두 경로의 결과가 어긋날 수 없다. 실제로 두 결과는
%   비트 단위로 일치한다(문서 §6.7).
%
%   See also ACC_SETUP, ACC_SIMULATE, ACC_QP_SIMULINK.

persistent opts
if isempty(opts)
    % active-set : 변수 10개 수준의 작은 QP에서 가장 빠르다.
    % x0 를 주면 warm start 가 되어 반복 횟수가 줄어든다.
    opts = optimoptions('quadprog','Algorithm','active-set','Display','off');
end

p = S.P.p;
V = v*ones(p,1);        % 미래 외란 가정 : "선행차 가속도가 현재값으로 유지된다"

% ---- 매 스텝 갱신되는 것은 딱 두 가지 : 비용의 f, 제약의 b ----------------
%      H 와 A(=Phi_in) 는 오프라인 고정이다. 그래서 실시간 부담이 작다.
f   = 2*(S.VV1'*xk + S.VV2'*V);
bin = [S.bin1; S.bin2] + S.FF_in*xk + S.Rho_in*V;

% ---- 옵션에 따라 제약을 켜고 끈다 (실험용 스위치) -------------------------
if S.P.useIneq,     A  = S.Phi_in; b  = bin;    else, A  = []; b  = [];  end
if S.P.useDuBounds, lb = S.lb;     ub = S.ub;   else, lb = []; ub = [];  end

% ---- QP 풀이 --------------------------------------------------------------
if S.P.useSoft
    % 최적화 변수를 [U; ε] 로 한 칸 늘린다.
    %   제약 : A*U - Vsoft*ε <= b,   ε >= 0
    %   비용 : + rhoEps*ε²  → 크게 주면 평소엔 ε=0 이 되어 제약을 그대로 지킨다.
    n = p + 1;
    [z,~,ef] = quadprog(blkdiag(S.H, 2*S.rhoEps), [f; 0], ...
                        [A, -S.Vsoft], b, [], [], ...
                        [lb; 0], [ub; Inf], zeros(n,1), opts);
else
    n = p;
    [z,~,ef] = quadprog(S.H, f, A, b, [], [], lb, ub, zeros(n,1), opts);
end

% ---- 해를 못 찾았을 때의 비상 처리 ---------------------------------------
%   Δu=0 은 "직전 입력을 그대로 유지"를 뜻한다. 정상 동작이 아니라 fallback
%   이므로 ef 를 반드시 감시해야 한다. 이 상황이 생기면 useSoft=true 로
%   애초에 막는 것이 옳다(문서 §6.6 급제동 실험).
if ef ~= 1 || isempty(z)
    z = zeros(n,1);
end

du    = z(1);
slack = 0;
if S.P.useSoft
    slack = z(end);
end
end
