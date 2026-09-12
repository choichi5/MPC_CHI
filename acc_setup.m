function S = acc_setup(varargin)
%ACC_SETUP  MPC 설계 1~3단계를 모두 수행해 '오프라인 설계 결과'를 만든다.
%
%   S = ACC_SETUP()                 기본 파라미터로 설계
%   S = ACC_SETUP('Name',Value,…)   acc_params 의 값을 덮어쓰며 설계
%   S = ACC_SETUP(P)                이미 만든 파라미터 구조체 P 로 설계
%
%   여기서 만드는 행렬은 전부 현재 상태 x_k 와 무관하다. 즉 딱 한 번만 계산해
%   두고, 실시간 루프(acc_solve)에서는 f 와 b 벡터만 갱신하면 된다.
%   이것이 MPC를 100ms 주기로 돌릴 수 있게 해주는 핵심 구조다.
%
%   [설계 3단계 요약]
%     1단계 예측 : Y = F*xk + Phi*U + Rho*V            (미래를 선형식으로)
%     2단계 비용 : J = 1/2 U'*H*U + f'*U               (좋음을 2차식으로)
%     3단계 제약 : Phi_in*U <= bin                     (안됨을 선형부등식으로)
%
%   반환값 S 의 주요 필드
%     .P                파라미터 구조체(acc_params)
%     .Ad_aug .Bd_aug .Gd_aug .Cd_aug   이산 확장 모델
%     .F .Phi .Rho      1단계 예측행렬            (40x4, 40x10, 40x10)
%     .H .VV1 .VV2      2단계 비용행렬            (10x10, 4x10, 10x10)
%     .Phi_in .FF_in .Rho_in .bin1 .bin2 .lb .ub   3단계 제약
%     .Vsoft .rhoEps    제약 완화(soft constraint)용
%
%   See also ACC_PARAMS, ACC_SOLVE, ACC_SIMULATE.

%% ===== 0단계 : 파라미터 =====================================================
if nargin == 1 && isstruct(varargin{1})
    P = varargin{1};
else
    P = acc_params(varargin{:});
end
S.P = P;
p = P.p;                      % 예측 구간 길이 (코드 전반에서 p 로 축약)

%% ===== 모델 : 연속시간 → 상태확장 → 이산화 ==================================
% 연속시간 모델.  상태 x = [dd; dv; af],  입력 u = a_fdes,  외란 v = a_p
%   d(dd)/dt = dv - tauh*af      (dd = d - d0 - tauh*vf 를 미분한 것)
%   d(dv)/dt = -af + ap          (dv = vp - vf)
%   d(af)/dt = -af/TL + KL/TL*u  (하위 제어기 1차 지연)
Ac = [0 1 -P.tauh;
      0 0 -1;
      0 0 -1/P.TL];
Bc = [0; 0; P.KL/P.TL];
Gc = [0; 1; 0];

% 상태 확장(state augmentation) : 입력 u 를 4번째 상태로 편입한다.
%   x_aug = [dd; dv; af; a_fdes]  이고 새 입력은 du = d(a_fdes)/dt 가 된다.
%   → 최적화 변수가 '입력의 변화율'이 되므로 (a) 적분동작이 생겨 정상상태
%     오차가 사라지고 (b) Wdu 로 jerk를 직접 벌점화할 수 있다.
Ac_aug = [Ac Bc; zeros(1,3) 0];
Bc_aug = [zeros(3,1); 1];
Gc_aug = [Gc; 0];
Cc_aug = eye(4);              % = [Cc zeros(3,1); zeros(1,3) 1],  Cc = eye(3)
                              %   출력 y_aug = x_aug 이므로 예측행렬의 행이 4*p.

% 전진 오일러 이산화 (영상 코드와 동일한 방식)
S.Ad_aug = eye(4) + Ac_aug*P.Ts;
S.Bd_aug = Bc_aug*P.Ts;       % = [0;0;0;Ts] → x4(k+1) = x4(k) + Ts*du
S.Gd_aug = Gc_aug*P.Ts;
S.Cd_aug = Cc_aug;

%% ===== 1단계 : State Prediction 행렬 ========================================
%   Y = F*xk + Phi*U + Rho*V
%     F*xk  : 자유 응답 — 아무 입력도 넣지 않으면 벌어질 미래
%     Phi*U : 강제 응답 — 내가 넣을 입력이 만드는 변화 (여기가 최적화 대상)
%     Rho*V : 외란 응답 — 선행차 가속도가 만드는 변화
S.F   = stackPowers(S.Cd_aug, S.Ad_aug, p, P.fixFexp);
S.Phi = blockToeplitz(S.Cd_aug, S.Ad_aug, S.Bd_aug, p);
S.Rho = blockToeplitz(S.Cd_aug, S.Ad_aug, S.Gd_aug, p);

%% ===== 2단계 : Cost Function ================================================
% 한 스텝분 가중치. y 3개는 Omega 로 섞은 뒤 Wy 로, 4번째 상태(u)는 Wu 로.
Var1 = blkdiag(P.Omega'*P.Wy*P.Omega, P.Wu);   % 4x4
tau  = kron(eye(p), Var1);                     % 40x40, 영상의 blkdiag(Var1 x10)

% J = U'*(Phi'*tau*Phi + Wdu*I)*U + 2*(xk'*F'*tau*Phi + V'*Rho'*tau*Phi)*U + const
%   → quadprog 표준형 1/2*U'*H*U + f'*U 에 맞추려고 전체에 2를 곱해 둔다.
S.H   = 2*(S.Phi'*tau*S.Phi + eye(p)*P.Wdu);
S.H   = (S.H + S.H')/2;        % 수치오차로 생긴 비대칭 제거(quadprog 경고 방지)
S.VV1 = S.F'  *tau*S.Phi;      % f 의 xk 계수 → 실시간: f = 2*(VV1'*xk + VV2'*V)
S.VV2 = S.Rho'*tau*S.Phi;      % f 의 외란 계수

%% ===== 3단계 : Constraints ==================================================
% (a) 최적화 변수 자체의 상하한 : du ∈ [dumin, dumax]
S.lb = P.dumin*ones(p,1);
S.ub = P.dumax*ones(p,1);

% (b) 출력 제약 → 입력 제약으로 변환
%     확장 상태 4개 중 제약을 걸 성분만 뽑는 선택 행렬을 만든다.
C1  = [0 0 0 1];                            % x4 = u        → u 제약 (논문 eq.16)
C2  = [eye(3) zeros(3,1)];                  % [dd;dv;af]    → y 제약 (논문 eq.17)
Cin = [C1; C2];                             % 한 블록 = [u; dd; dv; af]

F_in1   = stackPowers(Cin, S.Ad_aug, p, P.fixFexp);
Phi_in1 = blockToeplitz(Cin, S.Ad_aug, S.Bd_aug, p);
Rho_in1 = blockToeplitz(Cin, S.Ad_aug, S.Gd_aug, p);

% 상한/하한 벡터를 예측 구간만큼 쌓는다. 하한은 부호를 미리 뒤집어 저장한다
% (-Phi*U <= -ymin + F*xk + Rho*V  형태로 넘기기 위해서).
S.bin1 = repmat([ P.umax;  P.ymax], p, 1);   % 40x1
S.bin2 = repmat([-P.umin; -P.ymin], p, 1);   % 40x1

%  최종형태 :  Phi_in*U <= bin,   bin = [bin1;bin2] + FF_in*xk + Rho_in*V
%  A 행렬은 고정이고 b 벡터만 매 스텝 바뀐다는 점이 중요하다.
S.Phi_in = [ Phi_in1; -Phi_in1];             % 80x10
S.FF_in  = [-F_in1  ;  F_in1  ];             % 80x4
S.Rho_in = [-Rho_in1;  Rho_in1];             % 80x10

% (c) Constraint softening (논문 IV절)
%     급제동처럼 제약을 도저히 못 지키는 상황에서 QP가 해를 못 찾고 멈추는 것을
%     막는다. slack ε 을 도입해 "되도록 지키되 불가능하면 조금 어긴다"로 바꾼다.
%     u(액추에이터 물리한계)는 0 → hard,  y(성능·승차감)는 1 → soft.
S.Vsoft  = repmat([0;1;1;1], 2*p, 1);        % 80x1
S.rhoEps = P.rhoEps;
end

%% ======================= 로컬 함수 ==========================================
function M = stackPowers(Cm, Ad, p, fixExp)
%STACKPOWERS  F = [C*A; C*A^2; …; C*A^p] 를 세로로 쌓는다. (자유 응답 행렬)
%   fixExp=false 면 영상 화면 그대로 지수를 상수 p 로 고정한다(버그 재현용).
%   이 경우 모든 블록이 C*A^p 로 같아져 예측이 틀린다. 문서 §6.2 참고.
nr = size(Cm,1);
M  = zeros(nr*p, size(Ad,2));
for i = 1:p
    e = i;  if ~fixExp, e = p; end
    M((i-1)*nr+1 : i*nr, :) = Cm*Ad^e;
end
end

function M = blockToeplitz(Cm, Ad, Bd, p)
%BLOCKTOEPLITZ  (i,j) 블록이 Cm*Ad^(i-j)*Bd 인 하삼각 블록행렬. (강제 응답 행렬)
%   하삼각인 이유는 인과성(causality) — 미래의 입력이 과거의 출력을 바꿀 수 없다.
%   Bd 자리에 Gd 를 넣으면 외란 예측행렬 Rho 가 된다.
nr = size(Cm,1);
nc = size(Bd,2);
M  = zeros(nr*p, nc*p);
for i = 1:p
    for j = 1:i
        M((i-1)*nr+1 : i*nr, (j-1)*nc+1 : j*nc) = Cm*Ad^(i-j)*Bd;
    end
end
end
