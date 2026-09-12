%% ACC_TRANSCRIPT_VIDEO  영상 "Code 분석" 화면을 그대로 옮긴 전사본 (학습·대조용)
%
%  이 파일은 리팩토링하지 않는다. 강의 화면과 1:1로 대조하기 위한 것이므로
%  변수명·루프 구조·심지어 버그까지 화면 그대로 둔다.
%  실제 시뮬레이션에는 acc_setup.m (정리 + 버그 수정 버전) 을 쓴다.
%
%  acc_verify.m 이 이 파일의 결과와 acc_setup('fixFexp',false) 의 결과가
%  완전히 같은지 매번 검사하므로, 리팩토링이 원본을 훼손하지 않았음이 보장된다.
%
%  화면 그대로 남겨둔 문제점 3가지 (문서 부록 C·E·F 참고)
%    1) F, F_in1 의 지수가 루프변수 i 가 아니라 상수 p  → 예측이 틀린다
%    2) Rho_in1 을 zeros(1*p,p) 로 잡음               → 동작은 하나 크기가 틀림
%    3) lb, ub 를 만들어놓고 quadprog 에 넘기지 않음   → Δu 제약이 빠진다

P = acc_params();
Ts    = P.Ts;     tauh = P.tauh;   TL = P.TL;     KL = P.KL;
Wy    = P.Wy;     Wu   = P.Wu;     Wdu = P.Wdu;   Omega = P.Omega;
ymin  = P.ymin;   ymax = P.ymax;   umin = P.umin; umax  = P.umax;
dumin = P.dumin;  dumax = P.dumax;

%% ===== 모델 + 상태확장 + 이산화 =====
Ac=[0 1 -tauh;0 0 -1;0 0 -1/TL];
Bc=[0;0;KL/TL];
Cc=[1 0 0;0 1 0;0 0 1];
Gc=[0;1;0];

Ac_aug=[Ac Bc;zeros(1,3) 0];
Bc_aug=[zeros(3,1);1];
Gc_aug=[Gc;0];
Cc_aug=[Cc zeros(3,1);zeros(1,3) 1];

Ad_aug=eye(4)+Ac_aug*Ts;
Bd_aug=Bc_aug*Ts;
Gd_aug=Gc_aug*Ts;
Cd_aug=Cc_aug;

%% ===== 1) State Prediction 행렬 계산 =====
p=10;%horizon length 설정

F=[];
for i=1:p
    F=[F;Cd_aug*Ad_aug^p];          % ← (1) 지수가 상수 p. 원래는 ^i 여야 한다.
end

Phi=zeros(4*p,p);
for i=1:p
    Phi_row=[];
    for j=i:-1:1
        Phi_row=[Phi_row Cd_aug*Ad_aug^(j-1)*Bd_aug];
    end
    [n,m]=size(Phi_row);
    for kk=1:n
        for kkk=1:m
            Phi(4*(i-1)+kk,kkk)=Phi_row(kk,kkk);
        end
    end
end

% 외란 예측행렬 Rho (화면에는 없지만 VV2 계산에 필요 — Bd_aug 대신 Gd_aug)
Rho=zeros(4*p,p);
for i=1:p
    Rho_row=[];
    for j=i:-1:1
        Rho_row=[Rho_row Cd_aug*Ad_aug^(j-1)*Gd_aug];
    end
    [n,m]=size(Rho_row);
    for kk=1:n
        for kkk=1:m
            Rho(4*(i-1)+kk,kkk)=Rho_row(kk,kkk);
        end
    end
end

%% ===== 2) Cost Function 구성 =====
%cost function 부분
Var1=[Omega'*Wy*Omega zeros(3,1);zeros(1,3) Wu];%weighting
H=2*(Phi'*blkdiag(Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1)*Phi+eye(10)*Wdu);

VV1=F'*blkdiag(Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1)*Phi; % quadprog의 f를 계산하기위함
VV2=Rho'*blkdiag(Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1)*Phi;

%% ===== 3) Constraints 설정 =====
lb=dumin*ones(p,1); % p by 1 크기의 행렬, delta_a에 대한 제한 값
ub=dumax*ones(p,1);

C1=[0 0 0 1];%eq16 umax만, row 1 % 4개의 x중 a 선택 행렬
C2=[1 0 0 0;0 1 0 0;0 0 1 0];%eq17 ymax만, row 3  %4개의 x중 y 선택 행렬

Cin=[C1;C2];

F_in1=[];
for i=1:p
    F_in1=[F_in1;Cin*Ad_aug^p];     % ← (1) 여기도 지수가 상수 p
end

[pp,qq]=size(Cin);

Phi_in1=zeros(pp*p,p);
for i=1:p
    Phi_in1_row=[];
    for j=i:-1:1
        Phi_in1_row=[Phi_in1_row Cin*Ad_aug^(j-1)*Bd_aug];
    end
    [n,m]=size(Phi_in1_row);
    for kk=1:n
        for kkk=1:m
            Phi_in1(pp*(i-1)+kk,kkk)=Phi_in1_row(kk,kkk);
        end
    end
end

Rho_in1=zeros(1*p,p);               % ← (2) zeros(pp*p,p) 가 맞다 (자동 확장됨)
for i=1:p
    Rho_in1_row=[];
    for j=i:-1:1
        Rho_in1_row=[Rho_in1_row Cin*Ad_aug^(j-1)*Gd_aug];
    end
    [n,m]=size(Rho_in1_row);
    for kk=1:n
        for kkk=1:m
            Rho_in1(pp*(i-1)+kk,kkk)=Rho_in1_row(kk,kkk);
        end
    end
end

yymax=[];
yymin=[];
for i=1:p
    yymax=[yymax;umax;ymax];
    yymin=[yymin;-umin;-ymin];
end

bin1=[yymax];
bin2=[yymin];

% A_in U <= b_in 꼴로 변경 (화면에서 잘린 부분 — 슬라이드 수식대로 복원)
Phi_in=[ Phi_in1;-Phi_in1];
FF_in =[-F_in1  ; F_in1  ];
Rho_in=[-Rho_in1; Rho_in1];

fprintf('[acc_transcript_video] done: H %dx%d, Phi_in %dx%d, bin %dx1\n', ...
        size(H), size(Phi_in), numel([bin1;bin2]));

%% ===== 4) QP Solver (Simulink MATLAB Function 블록 내용) =====
%  아래는 슬라이드 34 의 fcn 을 그대로 옮긴 것이다(로컬 함수라 여기서 실행되지는
%  않는다). 실제로 쓰는 버전은 acc_solve.m 이며, 거기서는 lb/ub 를 제대로 넘긴다.
function [y,y1,y2] = fcn_from_slide(xk,v, H, VV1, VV2, Phi_in, Rho_in, FF_in, bin1, bin2, Ts) %#ok<DEFNU>
f=zeros(10,1);
bin=zeros(80,1);

f=2*(VV1'*xk+VV2'*(v*ones(10,1)));%실시간계산
bin=[bin1;bin2]+FF_in*xk+Rho_in*(v*ones(10,1));%실시간계산

options = optimoptions('quadprog','Algorithm','Active-set');
%                                          ↓↓ ← (3) lb, ub 자리가 비어 있다
[x,fval,exitflag,output,lambda]=quadprog(H,f,Phi_in,bin,[],[],[],[],zeros(10,1),options);

y=xk(4,1)+x(1,1)*Ts;%시스템입력자체는 가속도가 입력이므로, delta u -> u환산 필요
y1=x(1,1); % (delta) u_k
y2=exitflag;
end
