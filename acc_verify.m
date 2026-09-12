%% ACC_VERIFY  설계가 '수학적으로 맞는지' 자동으로 검사한다.
%
%  MPC는 틀린 예측행렬을 조용히 삼킨다. 폐루프가 그럴듯하게 돌아가도 1단계가
%  맞다는 보장이 전혀 없다(문서 §6.5). 그래서 시뮬레이션 전에 이 검사를 돌린다.
%
%  검사 항목
%    ① 리팩토링 안전성 : 영상 전사본(acc_transcript_video)과 acc_setup 결과가 같은가
%    ② 1단계 정확성    : F*xk + Phi*U + Rho*V 가 모델을 직접 전개한 값과 같은가
%    ③ 2단계 정확성    : 제약 없는 QP 해가 해석해 -H\f 와 같은가 + H가 양정치인가
%
%  실행 : matlab -batch "acc_verify"

clear; clc;
tol = 1e-10;
verdict = ["FAIL","PASS"];
pass = @(ok) verdict(double(logical(ok))+1);   % 검사 결과를 문자열로

%% ===== ① 전사본 vs 리팩토링 버전 =======================================
%  acc_setup('fixFexp',false) 는 영상 화면과 '같은 조건'(지수 상수 p)이므로
%  두 결과는 완전히 일치해야 한다. 리팩토링이 원본을 바꾸지 않았다는 증거.
acc_transcript_video;                      % 전사본 실행 → 작업공간에 변수 생성
S0 = acc_setup('fixFexp', false);

fprintf('\n===== ① 전사본 vs acc_setup(fixFexp=false) =====\n');
names = {'F','Phi','Rho','H','VV1','VV2','Phi_in','FF_in','Rho_in'};
maxd  = 0;
for i = 1:numel(names)
    a = eval(names{i});  b = S0.(names{i});
    d = max(abs(a(:) - b(:)));  maxd = max(maxd, d);
    fprintf('  %-8s maxdiff = %.3e   size %s\n', names{i}, d, mat2str(size(a)));
end
d = max(abs([bin1;bin2] - [S0.bin1;S0.bin2]));  maxd = max(maxd, d);
fprintf('  %-8s maxdiff = %.3e\n', 'bin', d);
fprintf('  → %s\n', pass(maxd < tol));

%% ===== ② 예측행렬이 진짜 미래를 맞추는가 ===============================
%  임의의 상태/입력/외란에 대해, 예측식 한 방과 모델 10스텝 전개가 같아야 한다.
S   = acc_setup();                         % 정상 버전 (지수 = i)
rng(0);
xk0 = [2; -1; 0.3; 0.1];
U0  = 0.3*randn(S.P.p,1);
V0  = 0.5*ones(S.P.p,1);

Ysim = zeros(4*S.P.p,1);                   % 모델을 한 스텝씩 직접 굴린 결과
x = xk0;
for i = 1:S.P.p
    x = S.Ad_aug*x + S.Bd_aug*U0(i) + S.Gd_aug*V0(i);
    Ysim(4*(i-1)+1 : 4*i) = S.Cd_aug*x;
end

err_ok  = max(abs((S.F *xk0 + S.Phi *U0 + S.Rho *V0) - Ysim));
err_bug = max(abs((S0.F*xk0 + S0.Phi*U0 + S0.Rho*V0) - Ysim));

fprintf('\n===== ② 예측행렬 검증 (Y = F*xk + Phi*U + Rho*V) =====\n');
fprintf('  fixFexp=true  (지수 i) : maxdiff = %.3e   → %s\n', err_ok,  pass(err_ok < tol));
fprintf('  fixFexp=false (지수 p) : maxdiff = %.3e   ← 영상 화면 그대로일 때\n', err_bug);
fprintf('  → 지수를 상수 p 로 두면 예측이 실제로 틀린다는 수치적 증거.\n');

%% ===== ③ 제약 없는 QP == 해석해, H 는 양정치인가 =======================
f0   = 2*(S.VV1'*xk0 + S.VV2'*V0);
Uana = -S.H\f0;                            % dJ/dU = 0  →  H*U + f = 0
Uqp  = quadprog(S.H, f0, [],[],[],[],[],[], zeros(S.P.p,1), ...
                optimoptions('quadprog','Algorithm','active-set','Display','off'));
errQP  = max(abs(Uana - Uqp));
minEig = min(eig(S.H));

fprintf('\n===== ③ 2단계 검증 =====\n');
fprintf('  제약 없는 QP vs 해석해 : maxdiff = %.3e   → %s\n', errQP, pass(errQP < 1e-8));
fprintf('  H 최소고유값           : %.4e            → %s (>0 이면 볼록)\n', ...
        minEig, pass(minEig > 0));
fprintf('  → 볼록이므로 기울기=0 점이 유일한 전역 최소. 단, 제약이 붙으면\n');
fprintf('    최적점이 경계로 옮겨가므로 이 해석해는 더 이상 쓸 수 없다.\n\n');
