function [du, ef] = acc_qp_simulink(xk, v)
%ACC_QP_SIMULINK  Simulink MATLAB Function 블록이 extrinsic 으로 부르는 얇은 래퍼.
%
%  [왜 래퍼가 필요한가]
%  MATLAB Function 블록은 코드 생성 규칙을 따르기 때문에 quadprog/optimoptions 를
%  블록 안에 그대로 쓸 수 없다. 그래서 블록에서는 coder.extrinsic 으로 이 함수를
%  부르고, 실제 계산은 평범한 MATLAB 함수인 여기서(= acc_solve 에서) 한다.
%
%  [설계행렬은 왜 persistent 인가]
%  블록 입력으로 H, VV1, VV2, Phi_in … 을 전부 넘기면 배선이 지저분해진다.
%  어차피 오프라인 고정값이므로 처음 한 번만 만들어 캐싱한다.
%  설정을 바꾸려면 base 작업공간에 S_SIMULINK 를 두고 'clear acc_qp_simulink' 로
%  캐시를 비우면 된다(run_acc_simulink.m 이 그렇게 한다).
%
%  See also ACC_SOLVE, BUILD_ACC_SIMULINK, RUN_ACC_SIMULINK.

persistent S
if isempty(S)
    if evalin('base', 'exist(''S_SIMULINK'',''var'')')
        S = evalin('base', 'S_SIMULINK');
    else
        S = acc_setup('umin',-1.5,'umax',0.6,'useSoft',true,'rhoEps',1e3);
    end
end

[du, ef] = acc_solve(S, xk, v);
ef = double(ef);
end
