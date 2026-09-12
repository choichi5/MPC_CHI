# Model Predictive Control (MPC) 개념 정리

> **대상**: 선형대수, 상태공간 모델, 이산시간 시스템, LQR 기초를 배운 로봇학부 졸업생 수준
> **출처**: [Model Predictive Control (MPC) 개념 복습 및 Matlab 코드 구현 (YouTube)](https://www.youtube.com/watch?v=BGt7I8_hoW8&t=2112s)
> **참고**: 행렬 표기 $F$, $\Phi$ 는 Liuping Wang, *Model Predictive Control System Design and Implementation Using MATLAB* (Springer, 2009) 의 표기와 같습니다.

---

## 목차

- [0. MPC란 무엇인가](#0-mpc란-무엇인가)
- [1. 용어 정리](#1-용어-정리)
- [2. MPC 설계 4단계](#2-mpc-설계-4단계)
  - [1단계: State Prediction 행렬 계산](#1단계-state-prediction-행렬-계산)
  - [2단계: Cost Function 결정](#2단계-cost-function-결정)
  - [★ 질문과 고민](#-질문과-고민-가장-중요한-파트)
  - [3단계: Constraint 설정](#3단계-constraint-설정)
  - [4단계: QP Solver로 최적해 계산](#4단계-qp-solver로-최적해-계산)
- [3. 전체 알고리즘 요약 + MATLAB 뼈대](#3-전체-알고리즘-요약--matlab-뼈대)
- [4. 다음 장: Model Predictive Multi-Objective Vehicular ACC](#4-다음-장-model-predictive-multi-objective-vehicular-adaptive-cruise-control)
- [5. 쉐도우 코딩 준비 체크리스트](#5-쉐도우-코딩-준비-체크리스트)
- [6. 직접 구현하고 돌려본 결과](#6장-직접-구현하고-돌려본-결과)
- [7. 결론 — 그래서 MPC란 무엇인가](#7장-결론--그래서-mpc란-무엇인가)
- 부록 A~F : 영상 코드 전사 + 해설
  - [A. 파라미터](#부록-a-영상-코드-파라미터-mo-acc--전사본) / [B. 모델·상태확장](#부록-b-영상-코드--연속시간-모델--상태-확장-state-augmentation-전사)
  - [C. 예측행렬 F, Φ](#부록-c-영상-코드--1-state-prediction-행렬-계산-f-φ-전사) / [D. Cost Function](#부록-d-영상-코드--2-cost-function-구성-전사)
  - [E. Constraints](#부록-e-영상-코드--3-constraints-설정-전사) / [F. QP Solver·Simulink](#부록-f-영상-코드--4-qp-solver--simulink-전사)

> **바로 돌려보기**: `matlab -batch "acc_run"` → 메인 시뮬레이션 + 그림.
> 전체 파일 목록과 실행 방법은 [6.1절](#61-만든-파일)에 있습니다.

---

## 0. MPC란 무엇인가

### 정의

**모델 예측 제어(Model Predictive Control, MPC)** 는

> 매 샘플링 시점 $k$ 마다 **시스템 모델**을 이용해 미래 $N_p$ 스텝 동안의 출력을 **예측**하고,
> **제약조건(constraint)** 을 만족하면서 **비용함수(cost function)** 를 최소화하는 **미래 입력열** $U = [u(k), u(k+1), \dots]$ 을 **최적화**로 구한 뒤,
> 그중 **첫 번째 입력 $u(k)$ 만** 실제 시스템에 인가하고, 다음 시점에서 이 과정을 반복하는 제어 기법

입니다. 마지막의 "첫 입력만 쓰고 창을 한 칸 밀어서 다시 푼다"는 전략을 **Receding Horizon (이동 구간) 전략**이라고 합니다.

### 직관: 운전하는 사람

운전자는 앞 도로를 수백 m 내다보고(**예측**), "차선을 벗어나면 안 되고, 과속하면 안 된다"(**제약**)는 조건 안에서 "빠르고 편하게 가고 싶다"(**비용함수**)를 만족하도록 핸들과 페달 조작 계획을 세웁니다(**최적화**). 그런데 계획을 끝까지 그대로 밀고 가지 않고, 지금 당장의 조작만 한 뒤 **다시 앞을 보고 계획을 수정**합니다(**Receding Horizon**). 이것이 곧 MPC입니다.

### MPC의 구성 요소

| 구성 요소 | 역할 | 이 문서에서 대응되는 단계 |
|---|---|---|
| 예측 모델 (Prediction Model) | $x(k+1) = Ax(k) + Bu(k)$ 로 미래 출력 예측 | 1단계 |
| 비용함수 (Cost Function) | "무엇이 좋은 제어인가"를 수식화 | 2단계 |
| 제약조건 (Constraints) | 입력/출력/상태의 물리적·안전 한계 | 3단계 |
| 최적화기 (Optimizer) | 제약 하에서 비용 최소화하는 $U$ 계산 | 4단계 |
| Receding Horizon | 첫 입력만 인가, 매 스텝 재계산 → 피드백 효과 | 전체 루프 |

```mermaid
flowchart LR
    R[참조 궤적 r] --> OPT
    subgraph MPC
        PRED[예측 모델<br/>Y = F x_k + Φ U] --> OPT[QP 최적화<br/>min J  s.t. 제약]
        OPT -->|U*| PICK[첫 입력 u_k만 선택]
    end
    PICK --> PLANT[실제 시스템 Plant]
    PLANT -->|측정 x_k 또는 추정| PRED
```

### PID / LQR 대비 MPC를 쓰는 이유

1. **제약조건을 명시적으로 다룬다** — 모터 토크 한계, 조인트 각도 한계, 차간 안전거리 등을 수식 안에서 직접 고려. (가장 큰 이유)
2. **MIMO 시스템에 자연스럽다** — 입력·출력이 여러 개여도 행렬 형태로 동일하게 설계.
3. **미래 정보를 활용한다 (Preview)** — 참조 궤적이나 외란을 미리 알면 미리 대응 (예: 커브 전에 미리 감속).
4. **다목적(multi-objective) 제어** — 추종 성능, 에너지, 승차감 등을 가중치로 한 비용함수에 넣어 절충.

**대가**: 매 스텝마다 최적화 문제를 풀어야 해서 **계산량이 크고**, **모델 정확도에 성능이 의존**합니다.

---

## 1. 용어 정리

| 기호 / 용어 | 의미 |
|---|---|
| $x(k)$, $x_k$ | 현재 시점 $k$ 의 상태 벡터 ($n \times 1$) |
| $u(k)$ | 시점 $k$ 의 제어 입력 ($m \times 1$) |
| $y(k)$ | 시점 $k$ 의 출력 ($p \times 1$) |
| $y(k+i \mid k)$ | **$k$ 스텝에서(현재 정보만으로) 예측한 $k+i$ 스텝의 출력(시스템 상태)**. 막대 뒤의 $k$ 는 "언제 예측했느냐", 앞의 $k+i$ 는 "언제를 예측했느냐" |
| $x(k+i \mid k)$ | 같은 의미로 예측된 상태 |
| **Constraint** | 입력·출력·상태가 넘으면 안 되는 **수식적인 제한**. 예) $u_{min} \le u \le u_{max}$ |
| **Prediction Horizon** $N_p$ | $k+1$ 부터 $k+N_p$ 번째까지 **몇 스텝 앞을 예측하는가** |
| **Control Horizon** $N_c$ | 최적화로 결정할 미래 입력 개수 ($N_c \le N_p$). 이 문서에서는 이해를 위해 주로 $N_c = N_p = N$ 으로 둠 |
| $Y$ | 예측 출력들을 쌓은 벡터 $[y(k+1\mid k)^T, \dots, y(k+N_p\mid k)^T]^T$ |
| $U$ | 결정해야 할 미래 입력을 쌓은 벡터 $[u(k)^T, \dots, u(k+N_c-1)^T]^T$ → **최적화 변수** |
| $R_s$ | 미래 참조값(목표)을 쌓은 벡터 |
| $Q$, $R$ | 출력 오차 가중치, 입력 가중치 (보통 대각 행렬, $Q \succeq 0$, $R \succ 0$) |
| **Receding Horizon** | 최적 입력열 중 첫 번째만 사용하고, 다음 스텝에 예측 창을 한 칸 밀어 다시 푸는 전략 |
| **QP (Quadratic Programming)** | 2차 비용 + 선형 제약 최적화 문제. MPC가 매 스텝 푸는 문제 |
| **Feasibility** | 제약을 모두 만족하는 해가 존재하는지 여부 |

> **Horizon의 트레이드오프**: $N_p$ 가 길수록 멀리 내다봐서 안정성·성능이 좋아지지만, 행렬 크기가 커져 계산량이 늘어납니다. 보통 시스템의 주요 응답(settling time)을 덮을 만큼 잡습니다.

---

## 2. MPC 설계 4단계

대상 시스템 (이산시간 선형 시불변):

$$
x(k+1) = A\,x(k) + B\,u(k), \qquad y(k) = C\,x(k)
$$

---

### 1단계: State Prediction 행렬 계산

**목표**: 미래 출력 $Y$ 를 "현재 상태 $x_k$" 와 "앞으로 넣을 입력 $U$" 의 식으로 표현하기.

#### 한 스텝씩 전개

$$
\begin{aligned}
x(k+1\mid k) &= A x_k + B u_k \\
x(k+2\mid k) &= A x(k+1\mid k) + B u_{k+1} = A^2 x_k + AB\,u_k + B\,u_{k+1} \\
x(k+3\mid k) &= A^3 x_k + A^2B\,u_k + AB\,u_{k+1} + B\,u_{k+2} \\
&\;\;\vdots \\
x(k+N\mid k) &= A^{N} x_k + \sum_{j=0}^{N-1} A^{N-1-j} B\, u_{k+j}
\end{aligned}
$$

출력은 $y = Cx$ 이므로

$$
y(k+i\mid k) = CA^{i} x_k + \sum_{j=0}^{i-1} CA^{i-1-j} B\, u_{k+j}
$$

#### 행렬식으로 정리

$$
\underbrace{\begin{bmatrix} y(k+1\mid k) \\ y(k+2\mid k) \\ y(k+3\mid k) \\ \vdots \\ y(k+N\mid k) \end{bmatrix}}_{Y}
=
\underbrace{\begin{bmatrix} CA \\ CA^2 \\ CA^3 \\ \vdots \\ CA^{N} \end{bmatrix}}_{F} x_k
+
\underbrace{\begin{bmatrix}
CB & 0 & 0 & \cdots & 0 \\
CAB & CB & 0 & \cdots & 0 \\
CA^2B & CAB & CB & \cdots & 0 \\
\vdots & \vdots & \vdots & \ddots & \vdots \\
CA^{N-1}B & CA^{N-2}B & CA^{N-3}B & \cdots & CB
\end{bmatrix}}_{\Phi}
\underbrace{\begin{bmatrix} u_k \\ u_{k+1} \\ u_{k+2} \\ \vdots \\ u_{k+N-1} \end{bmatrix}}_{U}
$$

$$
\boxed{\;Y = F\,x_k + \Phi\,U\;}
$$

#### 행렬 $F$ 의 의미 — 자유 응답 (Free Response)

- 크기: $(N p) \times n$
- $F x_k$ 는 **입력을 전혀 넣지 않았을 때($U=0$)** 현재 상태 $x_k$ 만으로 시스템이 흘러가는 미래 출력입니다.
- "지금 아무것도 안 하면 앞으로 어떻게 될까?" 를 나타내며, $x_k$ 가 매 스텝 바뀌므로 **$F x_k$ 는 매 스텝 새로 계산**됩니다. (행렬 $F$ 자체는 고정)

#### 행렬 $\Phi$ 의 의미 — 강제 응답 (Forced Response)

- 크기: $(N p) \times (N m)$
- $\Phi U$ 는 **미래 입력 $U$ 가 미래 출력에 미치는 영향**입니다.
- $(i, j)$ 블록 $= CA^{i-j}B$ : "$j$ 번째 입력이 $i$ 번째 예측 출력에 얼마나 영향을 주는가". 이 값들은 시스템의 **임펄스 응답(Markov parameter)** 입니다.
- **하삼각(lower triangular)** 구조인 이유 = **인과성(causality)**. 미래의 입력 $u_{k+2}$ 가 과거의 출력 $y(k+1)$ 에 영향을 줄 수 없으므로 대각선 위쪽은 모두 0.
- $\Phi$ 는 $A,B,C$ 와 $N$ 만으로 결정되므로 **오프라인에서 한 번만 계산**합니다.

> **정리**: 미래 출력 = (현재 상태가 만드는 자연스러운 흐름, $Fx_k$) + (내가 넣을 입력이 만드는 변화, $\Phi U$).
> MPC는 결국 "$Fx_k$ 로 흘러가는 미래를, $\Phi U$ 를 잘 골라서 원하는 방향으로 꺾는 문제"입니다.

> **참고 — $\Delta U$ 형식**: Wang 교재와 많은 실무 코드는 $u$ 대신 입력 증분 $\Delta u(k) = u(k) - u(k-1)$ 을 최적화 변수로 씁니다. 확장 상태 $x_a = [\Delta x;\, y]$ 를 만들어 $Y = F x_a + \Phi \Delta U$ 형태를 얻으며, 이렇게 하면 **적분 동작이 들어가 정상상태 오차(offset)가 제거**됩니다. 식의 모양은 완전히 같으므로 이 문서의 모든 논리가 그대로 적용됩니다. 영상의 코드가 어느 쪽인지 확인하세요.

---

### 2단계: Cost Function 결정

가중치 행렬을 예측 구간 전체로 확장해 둡니다.

$$
\bar{Q} = \mathrm{blkdiag}(Q, Q, \dots, Q), \qquad \bar{R} = \mathrm{blkdiag}(R, R, \dots, R)
$$

(MATLAB: `Qbar = kron(eye(N), Q); Rbar = kron(eye(N), R);`)

#### (1) Regulation 문제 — $y \to 0$ 으로 보내고 싶은 문제

평형점(원점)으로 수렴시키는 문제. 예) 도립진자를 똑바로 세우기, 외란 후 원위치 복귀.

$$
J = \sum_{i=1}^{N} y(k+i\mid k)^T Q\, y(k+i\mid k) + \sum_{i=0}^{N-1} u(k+i)^T R\, u(k+i)
\;=\; Y^T \bar{Q}\, Y + U^T \bar{R}\, U
$$

#### (2) Tracking 문제 — $y \to r$ 을 따라가게 하는 문제

참조 궤적 $R_s = [r(k+1)^T, \dots, r(k+N)^T]^T$ 를 추종. 예) 매니퓰레이터 궤적 추종, 차량 경로 추종.

$$
J = \underbrace{(R_s - Y)^T \bar{Q}\, (R_s - Y)}_{\text{Tracking term}} \;+\; \underbrace{U^T \bar{R}\, U}_{\text{Control performance (effort) term}}
$$

- **Tracking term**: 예측 출력과 목표의 오차 제곱합. $\bar Q$ 가 클수록 목표를 **악착같이** 따라감.
- **Control performance term**: 입력의 크기(에너지, 액추에이터 부담) 제곱합. $\bar R$ 이 클수록 입력을 **아껴서** 부드럽게 움직임.
- 두 항은 **서로 충돌**합니다. 빠르게 따라가려면 큰 입력이 필요하기 때문. $Q$ 와 $R$ 의 **비율**이 성능 vs 에너지의 절충점을 결정합니다. (Regulation은 $R_s = 0$ 인 Tracking의 특수한 경우)

> $\Delta U$ 형식에서는 두 번째 항이 $\Delta U^T \bar R \Delta U$ 가 되어 "입력의 **변화량**"을 벌점화 → 입력이 부드러워지고 떨림(chattering)이 줄어듭니다.

#### (3) 입력 $U$ 에 관한 Quadratic Form 으로 정리

$Y = Fx_k + \Phi U$ 를 대입합니다. 편의상 $E = R_s - F x_k$ 로 두면 ($E$ = 아무것도 안 했을 때 예상되는 미래 오차)

$$
R_s - Y = E - \Phi U
$$

$$
\begin{aligned}
J &= (E - \Phi U)^T \bar Q (E - \Phi U) + U^T \bar R U \\
  &= E^T\bar Q E \;-\; 2E^T \bar Q \Phi\, U \;+\; U^T(\Phi^T \bar Q \Phi + \bar R)\,U
\end{aligned}
$$

이것을 표준 QP 형태로 쓰면

$$
\boxed{\;J = \tfrac{1}{2} U^T H\, U + f^T U + \text{const}\;}
$$

$$
H = 2\,(\Phi^T \bar Q \Phi + \bar R), \qquad f = -2\,\Phi^T \bar Q\,(R_s - F x_k) = 2\,\Phi^T \bar Q\,(F x_k - R_s)
$$

- $H$ (Hessian): $x_k$ 와 무관 → **오프라인에서 한 번 계산**
- $f$ (gradient 선형항): $x_k$, $R_s$ 에 의존 → **매 스텝 갱신**
- const $= E^T\bar QE$ 는 $U$ 와 무관하므로 최적해에 영향 없음 → 버림
- Regulation이면 $R_s = 0$ 이므로 $f = 2\Phi^T\bar Q F x_k$

#### (4) $dJ/dU = 0$ 으로 해 구하기 (제약이 없을 때)

$$
\frac{\partial J}{\partial U} = 2(\Phi^T\bar Q\Phi + \bar R)\,U - 2\Phi^T\bar Q\,(R_s - Fx_k) = 0
$$

$$
\boxed{\;U^* = (\Phi^T\bar Q\Phi + \bar R)^{-1}\,\Phi^T\bar Q\,(R_s - Fx_k)\;}
$$

첫 입력만 쓰면 ($U^*$ 의 앞 $m$ 개 원소)

$$
u_k = K_r R_s - K_{mpc}\, x_k
$$

즉 **제약 없는 MPC는 결국 고정 게인을 가진 선형 상태 피드백**입니다.

---

### ★ 질문과 고민 (가장 중요한 파트)

#### Q1. 왜 $dJ/dU = 0$ 인 $U$ 를 찾으면 되는가?

- $J$ 는 $U$ 에 대한 2차 함수이고, Hessian $H = 2(\Phi^T\bar Q\Phi + \bar R)$ 는
  - $\Phi^T\bar Q\Phi \succeq 0$ ($\bar Q \succeq 0$ 이므로)
  - $\bar R \succ 0$
  - → 합은 **양의 정부호(positive definite)**
- 양정치 Hessian을 가진 2차 함수는 **밥그릇 모양의 볼록(convex) 함수**이고, 기울기가 0인 점이 **유일한 전역 최솟값**입니다.
- 그래서 미분해서 0 놓는 것만으로 최적해가 보장됩니다. (고등학교 때 $y=(x-3)^2$ 의 최솟값을 미분으로 찾은 것과 같은 원리)
- **$R \succ 0$ 이 중요한 이유**: $R=0$ 이면 $\Phi^T\bar Q\Phi$ 가 특이(singular)할 수 있어 역행렬이 없거나 해가 무한히 큰 입력이 됩니다. $R$ 은 성능 튜닝뿐 아니라 **문제를 잘 정의(well-posed)되게 만드는 역할**도 합니다.

#### Q2. 그런데 왜 constraint를 고려하지 못하는가? 왜 QP solver가 필요한가?

**핵심: "기울기 = 0" 조건은 최적점이 제약 영역 *내부*에 있을 때만 성립합니다.**

간단한 1차원 예:

$$
\min_u\; J = (u-3)^2 \quad \text{s.t.} \quad u \le 1
$$

- $dJ/du = 0$ → $u = 3$ → **제약 위반!**
- 실제 최적해는 경계 $u = 1$ 이고, 그 점에서 $dJ/du = -4 \neq 0$.
- 즉 제약이 활성화(active)되면 최적점에서 기울기가 0이 아닙니다. 대신 **KKT 조건**을 만족해야 합니다:

$$
\nabla J(U) + A^T\lambda = 0,\quad AU \le b,\quad \lambda \ge 0,\quad \lambda_i\,(A U - b)_i = 0
$$

  ($\lambda$: 라그랑주 승수. 제약이 활성이면 $\lambda_i > 0$, 비활성이면 $\lambda_i = 0$)

**"그럼 $dJ/dU=0$ 으로 구한 뒤 한계값으로 잘라내면(clipping/saturation) 되지 않나?"** → 안 됩니다.

1. **최적이 아님**: 1차원에서는 우연히 맞지만, 다변수에서는 한 입력이 제한되면 **나머지 입력들도 달리 골라야** 최적입니다. 잘라낸 해는 "제약을 모르고 세운 계획을 억지로 자른 것"입니다.
2. **출력/상태 제약은 잘라낼 수 없음**: "차간거리 ≥ 안전거리", "관절각 ≤ 한계" 같은 제약은 입력을 잘라서 해결되지 않습니다. 미래 출력이 제약을 넘지 않도록 **입력을 미리 계획**해야 합니다.
3. **미래를 고려 못함**: 예를 들어 앞차가 급정거할 때, 브레이크 한계가 있다는 걸 알면 MPC는 **미리 조금 일찍** 감속합니다. clipping 방식은 한계에 부딪힌 뒤에야 알게 됩니다.

게다가 어떤 제약이 활성화되는지(active set)는 **현재 상태 $x_k$ 에 따라 매번 달라집니다.** 그래서 닫힌 해(closed form) 하나로 표현할 수 없고, **매 스텝 수치 최적화기(QP solver: active-set, interior-point 등)** 로 풀어야 합니다.

> 참고: 제약 있는 선형 MPC의 해는 상태공간을 여러 영역으로 나눈 **구간별 아핀(piecewise affine)** 함수임이 알려져 있습니다. 이 영역들을 미리 다 계산해 두는 방법이 **Explicit MPC** 입니다.

#### Q3. LQR과 MPC의 차이는?

| 항목 | LQR | MPC |
|---|---|---|
| 예측 구간 | **무한** ($\sum_{k=0}^{\infty}$) | **유한** ($N_p$) + receding horizon |
| 해 구하는 법 | Riccati 방정식 → 고정 게인 $K$ | 매 스텝 QP 최적화 |
| 계산 시점 | **오프라인 1회** | **온라인, 매 스텝** |
| 제어 법칙 | $u = -Kx$ (선형) | 제약 활성 시 비선형 (구간별 아핀) |
| 제약조건 | **직접 못 다룸** | **명시적으로 다룸** |
| 미래 참조/외란 정보 | 활용 어려움 | Preview로 자연스럽게 활용 |
| 안정성 | ($A,B$ 안정화 가능, $(A,Q^{1/2})$ 검출 가능이면) **보장** | 유한 구간이라 **자동 보장 X** → 종단 비용/종단 제약 또는 충분히 긴 $N_p$ 필요 |
| 계산 부담 | 매우 작음 | 큼 (임베디드 구현 시 고려) |

**둘의 관계 (중요)**:
- 제약이 없고 $N_p \to \infty$ 이면 (또는 종단 가중치를 Riccati 해 $P$ 로 두면) **MPC = LQR** 입니다.
- 제약이 비활성인 영역에서는 MPC가 LQR 비슷한 선형 피드백처럼 동작하고, 제약에 가까워지면 LQR과 달라집니다.
- 한 줄 요약: **LQR은 "제약 없는 세상의 최적 게인", MPC는 "제약 있는 세상에서 매번 다시 세우는 최적 계획".**

#### Q4. 왜 첫 번째 입력만 쓰고 버리는가? (Receding Horizon)

- 모델은 절대 완벽하지 않고, 외란도 존재합니다. $N$ 스텝 계획을 끝까지 그대로 실행하면 **개루프(open-loop) 제어**가 되어 오차가 누적됩니다.
- 매 스텝 **새로 측정한 $x_k$** 로 다시 풀면 → 측정값이 계획에 반영되는 **폐루프(피드백) 제어**가 됩니다.
- 계산은 아까워 보이지만, 이것이 MPC의 강인함의 원천입니다. (이전 해를 다음 스텝의 초기값으로 쓰는 **warm start** 로 계산을 줄일 수 있음)

#### Q5. 제약 때문에 해가 없으면(infeasible)?

- 급격한 외란(예: 차량 끼어들기)이 생기면 모든 제약을 동시에 만족하는 $U$ 가 없을 수 있습니다. 이때 solver는 해를 못 내고 **제어기가 멈춥니다.**
- 해결책: **Soft constraint (제약 완화)** — 슬랙 변수 $\varepsilon \ge 0$ 을 도입해 $y \le y_{max} + \varepsilon$ 로 완화하고, 비용에 $\rho\,\varepsilon^2$ (큰 $\rho$) 를 더해 "되도록 지키되 불가능하면 조금 어기도록" 만듭니다.
- 입력 제약(물리적 한계)은 **Hard**, 출력 제약(성능·안락감)은 **Soft** 로 두는 것이 일반적입니다. → 다음 장 ACC 논문에서 실제로 사용되는 기법입니다.

---

### 3단계: Constraint 설정

QP solver는 제약을 **최적화 변수 $U$ 에 대한 선형 부등식 $A_{in}U \le b_{in}$** 형태로만 받습니다. 그래서 모든 제약을 $U$ 에 관한 식으로 바꿔야 합니다.

#### (1) 입력 제약 — 가장 간단

$$
u_{min} \le u(k+i) \le u_{max}, \quad i = 0,\dots,N-1
$$

바로 `lb`, `ub` 로 넣으면 됩니다.

$$
lb = \begin{bmatrix} u_{min} \\ \vdots \\ u_{min} \end{bmatrix},\quad
ub = \begin{bmatrix} u_{max} \\ \vdots \\ u_{max} \end{bmatrix}
$$

(또는 $\begin{bmatrix} I \\ -I \end{bmatrix} U \le \begin{bmatrix} U_{max} \\ -U_{min} \end{bmatrix}$ 로 $A$, $b$ 에 넣어도 동일)

#### (2) 출력 제약 → $U$ 에 관한 제약으로 변환 ★

$$
Y_{min} \le Y \le Y_{max}
$$

여기에 $Y = Fx_k + \Phi U$ 를 대입합니다.

$$
Y_{min} \le Fx_k + \Phi U \le Y_{max}
$$

두 개의 부등식으로 쪼개고 $U$ 항만 왼쪽에 남기면

$$
\begin{aligned}
\Phi U &\le Y_{max} - Fx_k \\
-\Phi U &\le -Y_{min} + Fx_k
\end{aligned}
$$

$$
\boxed{\;
\underbrace{\begin{bmatrix} \Phi \\ -\Phi \end{bmatrix}}_{A_{in}} U \;\le\;
\underbrace{\begin{bmatrix} Y_{max} - F x_k \\ -Y_{min} + F x_k \end{bmatrix}}_{b_{in}}
\;}
$$

- $A_{in}$ 은 고정 (오프라인 계산), **$b_{in}$ 은 $x_k$ 를 포함하므로 매 스텝 갱신**해야 합니다. ← 코딩할 때 자주 틀리는 부분!
- 상태 제약도 같은 방법: $C = I$ 로 둔 예측 행렬 $F_x, \Phi_x$ 를 만들어 $X = F_x x_k + \Phi_x U$ 로 변환.

#### (3) 입력 변화율 제약 (필요시)

$\Delta u_{min} \le u(k+i) - u(k+i-1) \le \Delta u_{max}$ 는 차분 행렬 $D$ 로

$$
D = \begin{bmatrix} I & & & \\ -I & I & & \\ & \ddots & \ddots & \\ & & -I & I \end{bmatrix},\quad
D U - \begin{bmatrix} u(k-1) \\ 0 \\ \vdots \\ 0\end{bmatrix} \in [\Delta U_{min}, \Delta U_{max}]
$$

를 만들어 위와 같은 방식으로 $A_{in}$, $b_{in}$ 에 쌓아 줍니다. (액추에이터 속도 한계, 차량 jerk 제한 등)

#### 최종적으로 쌓기

여러 제약은 **세로로 이어 붙이면** 됩니다.

$$
A_{in} = \begin{bmatrix} \Phi \\ -\Phi \\ D \\ -D \end{bmatrix},\quad
b_{in} = \begin{bmatrix} Y_{max} - Fx_k \\ -Y_{min} + Fx_k \\ \vdots \\ \vdots \end{bmatrix}
$$

---

### 4단계: QP Solver로 최적해 계산

MATLAB `quadprog` 는 다음 문제를 풉니다.

$$
\min_{x}\; \tfrac{1}{2}x^T H x + f^T x
\quad \text{s.t.} \quad
\begin{cases}
A\,x \le b & \text{(부등식 제약)}\\
A_{eq}\,x = b_{eq} & \text{(등식 제약)}\\
lb \le x \le ub & \text{(상하한)}
\end{cases}
$$

```matlab
x = quadprog(H, f, A, b, Aeq, beq, lb, ub)
x = quadprog(H, f, A, b, Aeq, beq, lb, ub, x0, options)          % 초기값, 옵션
[x, fval, exitflag, output, lambda] = quadprog(...)               % 전체 출력
```

#### 각 노테이션 상세 설명

| 인자 | 크기 | MPC에서의 의미 | 매 스텝 갱신? |
|---|---|---|---|
| `x` (출력) | $Nm \times 1$ | **최적화 변수 = 미래 입력열 $U^*$**. 이 중 `x(1:m)` 만 실제로 인가 | — |
| `H` | $Nm \times Nm$ | 2차항 행렬(Hessian). $H = 2(\Phi^T\bar Q\Phi + \bar R)$. **대칭·양정치**여야 볼록 문제 | ✗ (고정) |
| `f` | $Nm \times 1$ | 1차항 벡터. $f = 2\Phi^T\bar Q(Fx_k - R_s)$. 현재 상태와 목표가 들어가는 곳 | **✓** |
| `A` | $n_{c} \times Nm$ | 부등식 제약 $Ax \le b$ 의 계수 행렬. 예) $[\Phi; -\Phi]$ | ✗ (보통 고정) |
| `b` | $n_{c} \times 1$ | 부등식 제약의 우변. 예) $[Y_{max}-Fx_k;\, -Y_{min}+Fx_k]$ | **✓** |
| `Aeq` | $n_{eq} \times Nm$ | 등식 제약 $A_{eq}x = b_{eq}$ 의 계수. 예) 종단 제약 $y(k+N)=r$ → $\Phi$ 의 마지막 블록행 | 경우에 따라 |
| `beq` | $n_{eq} \times 1$ | 등식 제약의 우변 | 경우에 따라 |
| `lb` | $Nm \times 1$ | 변수 하한. 입력 최솟값 $u_{min}$ 을 $N$ 번 쌓은 것 | ✗ |
| `ub` | $Nm \times 1$ | 변수 상한. 입력 최댓값 $u_{max}$ 을 $N$ 번 쌓은 것 | ✗ |
| `x0` | $Nm \times 1$ | 초기 추정값. 이전 스텝 해를 한 칸 민 값을 주면 warm start (알고리즘에 따라 무시될 수 있음) | ✓ |
| `options` | — | `optimoptions('quadprog','Display','off','Algorithm','interior-point-convex')` 등 | ✗ |

**출력 인자**

| 출력 | 의미 |
|---|---|
| `fval` | 최적점에서의 목적함수 값 $\tfrac12 x^THx + f^Tx$ (상수항 제외이므로 음수일 수도 있음) |
| `exitflag` | `1`: 정상 수렴 / `0`: 반복 횟수 초과 / `-2`: **infeasible (해 없음)** / `-3`: unbounded 등. **반드시 체크!** |
| `output` | 반복 횟수, 사용 알고리즘 등 정보 |
| `lambda` | 라그랑주 승수 (`lambda.ineqlin`, `lambda.lower`, `lambda.upper` …). 0이 아니면 그 제약이 **활성**화 된 것 → Q2의 KKT 조건과 연결 |

**주의사항**

- 사용하지 않는 제약은 **빈 행렬 `[]`** 로 넣습니다. 예) 등식 제약이 없으면 `quadprog(H,f,A,b,[],[],lb,ub)`
- `quadprog` 는 **$\tfrac12$** 을 앞에 붙인 형태를 가정합니다. 그래서 $J$ 를 전개한 뒤 $H$ 에 2를 곱했습니다. 사실 비용 전체에 상수를 곱해도 최적해는 같으므로 $H = \Phi^T\bar Q\Phi + \bar R$, $f = \Phi^T\bar Q(Fx_k-R_s)$ 로 써도 **같은 $U^*$** 가 나옵니다. 영상 코드의 스케일을 확인하세요. (단 $H$, $f$ 의 스케일은 반드시 일관되게!)
- 수치 오차로 $H$ 가 미세하게 비대칭이면 경고가 뜹니다 → `H = (H+H')/2;`
- `f` 는 **열벡터**여야 합니다.

---

## 3. 전체 알고리즘 요약 + MATLAB 뼈대

```
[오프라인]
  1. A, B, C, N, Q, R 정의
  2. F, Φ 계산                          ← 1단계
  3. Q̄, R̄, H 계산                       ← 2단계
  4. A_in, lb, ub 계산                   ← 3단계 (x_k 무관 부분)

[온라인: 매 스텝 k]
  5. x_k 측정(또는 추정), R_s 구성
  6. f = 2Φᵀ Q̄ (F x_k − R_s)            ← 2단계 (x_k 의존)
  7. b_in = [Y_max − F x_k; −Y_min + F x_k]  ← 3단계 (x_k 의존)
  8. U* = quadprog(H, f, A_in, b_in, [], [], lb, ub)   ← 4단계
  9. u_k = U*(1:m) 인가
 10. k ← k+1, 5번으로
```

```matlab
%% ---- 예측 행렬 (1단계) ----
function [F, Phi] = predictionMatrices(A, B, C, N)
    n = size(A,1); m = size(B,2); p = size(C,1);
    F   = zeros(p*N, n);
    Phi = zeros(p*N, m*N);
    for i = 1:N
        F((i-1)*p+1:i*p, :) = C*A^i;
        for j = 1:i
            Phi((i-1)*p+1:i*p, (j-1)*m+1:j*m) = C*A^(i-j)*B;
        end
    end
end
```

```matlab
%% ---- 메인 루프 (2~4단계) ----
[F, Phi] = predictionMatrices(A, B, C, N);
Qbar = kron(eye(N), Q);
Rbar = kron(eye(N), R);
H = 2*(Phi'*Qbar*Phi + Rbar);  H = (H + H')/2;

Ain = [Phi; -Phi];
lb  = repmat(umin, N, 1);
ub  = repmat(umax, N, 1);
opts = optimoptions('quadprog', 'Display', 'off');

x = x0;
for k = 1:Nsim
    Rs  = repmat(r, N, 1);                          % 목표 (preview 있으면 r(k+1:k+N))
    f   = 2*Phi'*Qbar*(F*x - Rs);
    bin = [Ymax - F*x; -Ymin + F*x];
    [U, ~, exitflag] = quadprog(H, f, Ain, bin, [], [], lb, ub, [], opts);
    if exitflag ~= 1, warning('QP 실패 at k=%d (exitflag=%d)', k, exitflag); end
    u = U(1:size(B,2));                             % 첫 입력만!
    x = A*x + B*u;                                  % 플랜트 (실제론 측정)
    % 로그 저장 ...
end
```

---

## 4. 다음 장: Model Predictive Multi-Objective Vehicular Adaptive Cruise Control

> **논문**: S. Li, K. Li, R. Rajamani, J. Wang, "Model Predictive Multi-Objective Vehicular Adaptive Cruise Control," *IEEE Transactions on Control Systems Technology*, vol. 19, no. 3, pp. 556–566, 2011.
> 아래 모델·수식은 논문의 핵심 아이디어를 학부 수준으로 재구성한 것입니다. 파라미터 값과 세부 표기는 영상/원문과 반드시 대조하세요.

### 4.1 ACC(적응형 순항 제어)란?

일반 크루즈 컨트롤은 **설정 속도만** 유지합니다. ACC는 레이더/카메라로 앞차를 감지해서

- **앞차가 없으면** → 설정 속도 유지 (Speed control mode)
- **앞차가 있으면** → 적절한 **차간 거리**를 유지하며 따라감 (Spacing / Following mode)

용어: **앞차 = preceding vehicle (p)**, **내 차 = host / following vehicle (f)**

#### 계층 구조 (Hierarchical Control)

```mermaid
flowchart LR
    S[레이더: 거리 d, 상대속도 v_rel] --> U[상위 제어기<br/>MPC<br/>목표 가속도 u = a_des 결정]
    U --> L[하위 제어기<br/>엔진 스로틀 / 브레이크]
    L --> V[차량]
    V --> S
```

- **상위 제어기 (Upper-level)**: "지금 가속도를 얼마로 할지" 결정 → **여기가 MPC**
- **하위 제어기 (Lower-level)**: 원하는 가속도를 내도록 엔진/브레이크 조작
- 상위 제어기 입장에서 하위 제어기 + 차량은 "명령한 가속도를 **약간 늦게** 따라가는 시스템"으로 보이며, 이를 **1차 지연(first-order lag)** 으로 모델링합니다.

### 4.2 왜 Multi-Objective 인가?

ACC가 동시에 만족해야 하는 목표들이 서로 충돌합니다.

| 목표 | 원하는 것 | 수식적 표현 |
|---|---|---|
| ① **추종 성능 / 안전 (Tracking capability)** | 목표 차간거리 유지, 앞차 속도에 맞추기, 충돌 금지 | $\Delta d \to 0$, $v_{rel} \to 0$, $d \ge d_c$ |
| ② **연비 (Fuel economy)** | 불필요한 가감속 줄이기 | $a_f$, $u$ 작게 |
| ③ **운전자 만족 / 승차감 (Driver desired response, Comfort)** | 급가속·급제동 없이, 사람이 운전하듯 자연스럽게 | jerk $j_f$ 작게, 운전자 특성을 반영한 수렴 궤적 |

- 앞차를 **딱 붙어** 따라가려면(①) 급가감속이 필요 → 연비(②)와 승차감(③) 악화
- 연비·승차감만 챙기면 → 차간거리가 벌어지고 끼어들기 유발, 반응 느림
- 게다가 **안전거리, 가속도 한계, jerk 한계** 같은 제약이 명확히 존재

→ **여러 목표를 가중치로 하나의 비용함수에 넣고, 한계는 제약조건으로 처리할 수 있는 MPC가 딱 맞는 도구**입니다. 이게 제목의 "Model Predictive Multi-Objective" 의 의미입니다.

### 4.3 차간거리 정책 (Spacing Policy)

**일정 차두시간(Constant Time Headway, CTH)** 정책:

$$
d_{des} = d_0 + t_h\, v_f
$$

- $d_0$: 정지 시 최소 차간거리 (예: 수 m)
- $t_h$: 차두시간 (time headway, 예: 1~2 s) — "앞차 위치에 $t_h$ 초 뒤에 도착하는 거리"
- 속도가 빠를수록 차간거리를 더 벌림 → 사람이 운전하는 방식과 유사

**차간거리 오차**: $\Delta d = d - d_{des}$, **상대속도**: $v_{rel} = v_p - v_f$

### 4.4 모델링 (1단계로 가기 위한 상태공간 모델)

#### (a) 하위 제어기 + 차량 = 1차 지연

$$
\tau\,\dot a_f + a_f = u \quad (u: \text{명령 가속도}, \;\tau: \text{시정수})
$$

오일러 이산화 (샘플링 시간 $T_s$):

$$
a_f(k+1) = \Big(1 - \frac{T_s}{\tau}\Big)a_f(k) + \frac{T_s}{\tau}\,u(k)
$$

#### (b) Jerk (가가속도, 승차감 지표)

$$
j_f(k+1) = \frac{a_f(k+1) - a_f(k)}{T_s} = -\frac{1}{\tau}a_f(k) + \frac{1}{\tau}u(k)
$$

#### (c) 속도, 상대속도

$$
\begin{aligned}
v_f(k+1) &= v_f(k) + T_s\, a_f(k) \\
v_{rel}(k+1) &= v_{rel}(k) - T_s\, a_f(k) + T_s\, a_p(k)
\end{aligned}
$$

#### (d) 차간거리 오차 ($T_s^2$ 항 무시)

$d(k+1) \approx d(k) + T_s\,v_{rel}(k)$ 이므로

$$
\begin{aligned}
\Delta d(k+1) &= d(k+1) - d_0 - t_h v_f(k+1) \\
&= \Delta d(k) + T_s\, v_{rel}(k) - t_h T_s\, a_f(k)
\end{aligned}
$$

#### (e) 상태공간 형태

상태 $x = [\Delta d,\; v_f,\; v_{rel},\; a_f,\; j_f]^T$, 입력 $u$, 외란 $w = a_p$ (앞차 가속도)

$$
x(k+1) = A\,x(k) + B\,u(k) + G\,w(k)
$$

$$
A = \begin{bmatrix}
1 & 0 & T_s & -t_hT_s & 0 \\
0 & 1 & 0 & T_s & 0 \\
0 & 0 & 1 & -T_s & 0 \\
0 & 0 & 0 & 1 - \frac{T_s}{\tau} & 0 \\
0 & 0 & 0 & -\frac{1}{\tau} & 0
\end{bmatrix},\quad
B = \begin{bmatrix} 0 \\ 0 \\ 0 \\ \frac{T_s}{\tau} \\ \frac{1}{\tau} \end{bmatrix},\quad
G = \begin{bmatrix} 0 \\ 0 \\ T_s \\ 0 \\ 0 \end{bmatrix}
$$

출력 (성능 평가 대상): $y = [\Delta d,\; v_{rel},\; a_f,\; j_f]^T$

$$
C = \begin{bmatrix}
1&0&0&0&0\\ 0&0&1&0&0\\ 0&0&0&1&0\\ 0&0&0&0&1
\end{bmatrix}
$$

**왜 이렇게 상태를 잡았나?**
- $\Delta d, v_{rel}$ → 목표 ① (추종)
- $a_f$ → 목표 ② (연비)
- $j_f$ → 목표 ③ (승차감). jerk를 상태에 넣어야 비용·제약에서 직접 다룰 수 있음
- $v_f$ → 목표와 직접 관련은 없지만, **안전거리 제약 $d = \Delta d + d_0 + t_h v_f \ge d_c$ 와 속도 제한**을 표현하려면 필요

### 4.5 MPC 4단계에 대입하기

#### 1단계: 예측 — 외란 항이 추가됨

$$
Y = F\,x_k + \Phi\,U + \Gamma\,W
$$

- $\Gamma$ 는 $\Phi$ 를 만들 때 $B$ 대신 $G$ 를 넣어 만든 행렬, $W$ = 예측 구간의 앞차 가속도
- 미래의 $a_p$ 는 모르므로 보통 **"현재 값이 유지된다"** 또는 **"0"** 으로 가정합니다. (V2V 통신이 있으면 실제 값 사용 가능 → Preview의 장점)
- QP 관점에서 $\Gamma W$ 는 $Fx_k$ 처럼 **$U$ 와 무관한 항**이므로, $Fx_k$ 를 $Fx_k + \Gamma W$ 로 바꾸기만 하면 2~4단계 식이 그대로 적용됩니다.

#### 2단계: 비용함수 — 다목적을 가중치로 통합

$$
J = \sum_{i=1}^{N_p} \big\|\,y(k+i\mid k) - y_r(k+i)\,\big\|_{Q}^2 + \sum_{i=0}^{N_c-1} \big\|\,u(k+i)\,\big\|_{R}^2
$$

- $Q = \mathrm{diag}(q_{\Delta d},\, q_{v_{rel}},\, q_{a},\, q_{j})$
  - $q_{\Delta d}, q_{v_{rel}}$ ↑ → 추종 성능 ↑ (①)
  - $q_a$, $R$ ↑ → 가감속 억제 → 연비 ↑ (②)
  - $q_j$ ↑ → jerk 억제 → 승차감 ↑ (③)
- **운전자 요구 응답 (Driver desired response)**: 오차를 "즉시" 0으로 만들라고 하면 공격적인 가속이 나옵니다. 그래서 목표 $y_r$ 을 **현재 오차에서 출발해 지수적으로 부드럽게 0으로 줄어드는 기준 궤적**으로 설정합니다. 개념적으로
$$
y_r(k+i) = \rho^{\,i}\, y(k), \quad 0 < \rho < 1
$$
  처럼 $\rho$ (감쇠율)를 운전자 성향(공격적/보수적)에 맞게 고르는 방식입니다. $\rho$ 가 작을수록 빨리 수렴하는 공격적 응답. (구체적인 형태는 원문 확인)
- 결국 **가중치 튜닝 = 세 목표 사이의 절충점 선택**입니다.

#### 3단계: 제약조건

| 제약 | 식 | 의미 | 종류 |
|---|---|---|---|
| 안전거리 | $\Delta d + t_h v_f \ge d_c - d_0$ | 충돌 방지 (**상태 2개의 선형결합** → $C$ 행 하나로 표현) | 출력/상태 |
| 속도 | $v_{min} \le v_f \le v_{max}$ | 제한 속도 | 상태 |
| 가속도 | $a_{min} \le a_f \le a_{max}$ | 차량 성능, 승차감 | 출력 |
| Jerk | $j_{min} \le j_f \le j_{max}$ | 승차감 | 출력 |
| 입력 | $u_{min} \le u \le u_{max}$ | 액추에이터 한계 | 입력 (`lb`, `ub`) |
| 추종 허용 범위 | $\Delta d$, $v_{rel}$ 의 허용 범위 | 운전자가 받아들이는 차간거리 오차 | 출력 |

모두 2장 3단계의 방법대로 $Y = Fx_k + \Phi U + \Gamma W$ 를 대입해 **$A_{in}U \le b_{in}$** 으로 바꿉니다.

#### ★ Constraint Softening (제약 완화) — 이 논문의 중요한 포인트

**문제 상황**: 옆 차선 차가 갑자기 **끼어들면(cut-in)** 차간거리가 순식간에 작아집니다. 이때 "가속도 한계 + jerk 한계 + 차간거리 범위"를 동시에 만족하는 해가 존재하지 않을 수 있습니다 → QP **infeasible** → 제어기 출력 없음 → 매우 위험.

**해결**: 성능/승차감 관련 제약에 슬랙 변수 $\varepsilon \ge 0$ 을 붙여 완화

$$
y_{min} - \varepsilon\, V_{min} \;\le\; y(k+i\mid k) \;\le\; y_{max} + \varepsilon\, V_{max}
$$

$$
J' = J + \rho_\varepsilon\,\varepsilon^2 \quad (\rho_\varepsilon \text{ 매우 큼})
$$

- $V$ : 각 제약을 얼마나 완화해도 되는지 나타내는 가중 벡터 (0이면 hard 유지)
- 최적화 변수가 $[U;\, \varepsilon]$ 로 한 칸 늘어남 → $H$ 에 $\rho_\varepsilon$ 블록 추가, $A_{in}$ 에 $\varepsilon$ 열 추가
- 평소엔 $\varepsilon = 0$ (제약 준수), 비상시에만 승차감을 **조금 희생**하고 안전을 확보
- 즉 **"안전은 절대, 승차감은 되도록"** 이라는 우선순위를 수식으로 구현한 것

#### 4단계: quadprog

$$
\min_{[U;\varepsilon]}\; \tfrac12 \begin{bmatrix}U\\ \varepsilon\end{bmatrix}^T
\begin{bmatrix} H & 0 \\ 0 & 2\rho_\varepsilon \end{bmatrix}
\begin{bmatrix}U\\ \varepsilon\end{bmatrix}
+ \begin{bmatrix} f \\ 0 \end{bmatrix}^T \begin{bmatrix}U\\ \varepsilon\end{bmatrix}
\quad \text{s.t.} \quad A_{in}' \begin{bmatrix}U\\ \varepsilon\end{bmatrix} \le b_{in},\;\; \varepsilon \ge 0
$$

→ 해의 첫 원소 $u(k)$ 를 목표 가속도로 하위 제어기에 전달.

### 4.6 시뮬레이션에서 확인할 것

| 시나리오 | 관찰 포인트 |
|---|---|
| 앞차 가속/감속 | $\Delta d$, $v_{rel}$ 이 부드럽게 0으로 수렴하는가 (①) |
| 앞차 급정거 | 안전거리 제약이 지켜지는가, 가속도가 한계 안인가 |
| 끼어들기 (cut-in) | Softening 없이는 infeasible 되는지, 있으면 안전하게 복귀하는지 |
| 가중치 변경 | $Q$, $R$ 을 바꿨을 때 추종 성능 ↔ 가속도·jerk 크기의 트레이드오프 |

평가 지표 예: 차간거리 오차 RMS(①), 가속도 제곱 적분 ≈ 연비 대리 지표(②), 최대 jerk(③)

---

## 5. 쉐도우 코딩 준비 체크리스트

영상 따라 코딩할 때 아래 순서로 **2장의 4단계와 매칭**하면서 진행하면 흐름을 놓치지 않습니다.

- [ ] **파라미터 정의**: $T_s$, $\tau$, $t_h$, $d_0$, $d_c$, $N_p$, $N_c$ — 영상에서 쓰는 값 기록
- [ ] **모델**: $A$, $B$, $G$, $C$ 행렬 — 4.4(e)와 비교 (상태 순서가 영상과 같은지 확인!)
- [ ] **1단계**: $F$, $\Phi$, ($\Gamma$) 생성 함수 — `U` 형식인지 `ΔU` 형식인지 확인
- [ ] **2단계**: $Q$, $R$ 값, $\bar Q$, $\bar R$, $H$, $f$ — $\tfrac12$ 스케일 확인
- [ ] **3단계**: $A_{in}$, $b_{in}$, `lb`, `ub` — **$b_{in}$ 이 루프 안에서 갱신되는지** 확인
- [ ] **4단계**: `quadprog` 호출, `exitflag` 체크, `U(1)` 만 사용
- [ ] **루프**: 앞차 속도 프로파일 생성 → 매 스텝 상태 갱신 → 로그 저장
- [ ] **플롯**: $d$ vs $d_{des}$, $v_f$ vs $v_p$, $a_f$, $j_f$, $u$ 와 제약선 함께 그리기
- [ ] **실험**: 가중치 바꿔보기 / $N_p$ 바꿔보기 / 제약 끄고 켜서 LQR 같은 동작과 비교

> 💡 **디버깅 팁**
> 1. 제약을 모두 끈 QP 해가 $U^* = (\Phi^T\bar Q\Phi + \bar R)^{-1}\Phi^T\bar Q(R_s - Fx_k)$ 와 같은지 비교 → 1·2단계 검증
> 2. 예측 $Fx_k + \Phi U^*$ 와 실제로 $U^*$ 를 넣고 시뮬레이션한 궤적이 (외란 없을 때) 일치하는지 확인 → $F$, $\Phi$ 인덱싱 검증
> 3. `exitflag = -2` 가 뜨면 제약이 너무 빡빡하거나 $b_{in}$ 부호가 뒤집힌 경우가 대부분

---

## 부록 A. 영상 코드 파라미터 (MO-ACC) — 전사본

> 영상 53:24 부근 "Code 분석" 화면을 그대로 옮긴 것입니다. 실행 파일: [acc_params.m](../acc_params.m)

```matlab
Ts=0.1;
vf0=0;      % 내차량 초기속도
d0=8;       % desired 거리
ds0=7.5;    % minimum distance between car

tauh=2.5;
TL=0.45;
KL=1;

Wy=[0.06 0 0;0 0.1*10 0;0 0 0.5*10^(-4)];
Wu=1*10^(-4);
Wdu=0.1/Ts^2*10^(-4);
rho=3;
ymin=[-10;-3;-2];   % constant min. for y
ymax=[10;3;2];      % constant max. for y
umin=-0.6;          % constant min. for u
umax=1.5;           % constant max. for u
dumin=-2;
dumax=2;
Kv=0.25;
Kd=0.02;
TTC=-3;
Omega=[1 0 0;0 -1 0;Kd Kv -1];   % ← 화면 일부 가려짐, 재확인 필요
```

### A.1 기호 대응표 (본문 ↔ 영상 코드)

| 본문 기호 | 코드 변수 | 값 | 의미 |
|---|---|---|---|
| $T_s$ | `Ts` | 0.1 s | 샘플링 시간 (논문 Table I 의 100 ms 와 동일) |
| $t_h$ | `tauh` | 2.5 s | time headway |
| $\tau$ | `TL` | 0.45 s | 하위 제어기 1차 지연 시정수 |
| — | `KL` | 1 | 하위 제어기 정상상태 게인 |
| $d_0$ | `d0` | 8 m | 목표 차간거리 상수항 |
| $d_c$ | `ds0` | 7.5 m | 최소 안전 차간거리 |
| $Q$ | `Wy` | 3×3 | 출력 가중치, $y=[\Delta d;\,v_{rel};\,a_f]$ |
| $R$ | `Wu` | 1e-4 | 입력 가중치 |
| $R_{\Delta u}$ | `Wdu` | 0.1/Ts²·1e-4 | **입력 증분 가중치 → 이 코드는 $\Delta U$ 형식** |
| $\rho_\varepsilon$ | `rho` | 3 | slack(제약 완화) 가중치 |
| $Y_{min}, Y_{max}$ | `ymin, ymax` | 3×1 | 출력 제약 |
| $u_{min}, u_{max}$ | `umin, umax` | −0.6, 1.5 | 입력(목표 가속도) 제약 |
| $\Delta u_{min}, \Delta u_{max}$ | `dumin, dumax` | ∓2 | 입력 증분 제약 |

**출력이 3개** (`ymin`이 3×1) 이므로, 본문 4.4에서 세운 4출력 모델과 달리 영상 코드는 $y = [\Delta d,\; v_{rel},\; a_f]^T$ 를 쓰고 jerk는 `Wdu`(입력 증분 벌점)로 간접 처리하는 구조로 보입니다. → **$\Delta U$ 형식 MPC** 확정.

### A.2 논문 TABLE I 과 코드 값 비교 (다른 곳 주의)

| 파라미터 | 논문 Table I | 영상 코드 | 비고 |
|---|---|---|---|
| $w_y$ | diag([0.06, 0.1, 0.5]) | diag([0.06, **1**, **0.5e-4**]) | 2·3번째 성분을 강의자가 재튜닝 |
| $w_u$ | 1.0 | **1e-4** | 스케일 다름 |
| $w_{\Delta u}$ | 0.1 | 0.1/Ts²·1e-4 | $T_s$ 로 정규화한 형태 |
| $\rho$ | 3 | 3 | 동일 |
| $T_s$ | 100 ms | 0.1 | 동일 |
| $y_{min}$ | [−5, −1, −1.5]ᵀ | [−10, −3, −2]ᵀ | 코드 쪽이 더 넉넉 |
| $y_{max}$ | [6, 0.9, 0.6]ᵀ | [10, 3, 2]ᵀ | 코드 쪽이 더 넉넉 |
| $u_{min}$ | **−1.5** | **−0.6** | ⚠ 논문과 **뒤바뀐 것처럼 보임** |
| $u_{max}$ | **0.6** | **1.5** | ⚠ 부호 규약/단위 확인 필요 |
| $\Delta u_{min}/\Delta u_{max}$ | −0.1 / 0.01 | −2 / 2 | 코드는 $T_s$ 로 나누기 전 값(= m/s³)일 가능성 |
| $k_V$ | 0.25 | 0.25 | 동일 |
| $k_D$ | 0.02 | 0.02 | 동일 |
| TTC | −3 | −3 | inverse TTC 제약 |
| $d_{s0}$ | 5 | 7.5 | 코드 쪽이 더 보수적 |

> ⚠ `umin=-0.6; umax=1.5;` 는 논문(감속 한계 −1.5, 가속 한계 0.6)과 값이 서로 바뀌어 있습니다. 물리적으로는 **감속 한계의 절댓값이 가속 한계보다 커야** 자연스럽습니다.
> → **[6.6절 실험으로 확정](#a-uminumax-는-정말-뒤바뀐-것인가)**: 선행차가 −1.5 m/s² 로 감속하는 것만으로도 영상 값은 상대속도 제약이 깨지고 **QP가 35스텝 실패**합니다(논문 값은 0회). 뒤바뀐 것이 맞습니다.
> ⚠ 표에서 $v^l, v^u$ (slack 관련 가중 벡터) 행은 강의 중 **빨간 X로 지워져** 있었습니다 → 코드에서 해당 제약 완화 항을 단순화했다는 뜻으로 보입니다. `rho`만 남은 것과 일치합니다.

### A.3 `Omega` 와 `Kv, Kd, TTC` 의 역할 (추정 — 영상에서 확인할 것)

`Omega` 는 출력 $y=[\Delta d;\,v_{rel};\,a_f]$ 에 대한 **다면체(polytopic) 제약** $\Omega\,y \le \omega$ 의 계수 행렬로 보입니다.

$$
\Omega = \begin{bmatrix} 1 & 0 & 0 \ 0 & -1 & 0 \ k_D & k_V & -1 \end{bmatrix}
$$

- 1행: $\Delta d$ 상한 (너무 벌어지지 않게)
- 2행: $-v_{rel}$ 상한 = $v_{rel}$ 하한 (접근 속도 제한 → 안전)
- 3행: $k_D\,\Delta d + k_V\,v_{rel} - a_f \le \omega_3$ → **상황(거리·상대속도)에 따라 요구되는 최소 가속도**를 규정하는 식. 앞차에 빠르게 접근할수록 더 강한 감속을 강제하는 형태로, 논문의 "안전/운전자 수용 영역" 제약에 해당합니다.
- `TTC=-3` 은 inverse TTC 제약 ($v_{rel}/d \ge -1/3$, 즉 충돌예상시간 3 s 이상 확보) 에 쓰입니다.

---

## 부록 B. 영상 코드 — 연속시간 모델 & 상태 확장 (State Augmentation) 전사

> 영상 "Code 분석" 화면(수식 + MATLAB 코드) 전사. 실행 파일: [acc_setup.m](../acc_setup.m)

### B.1 슬라이드 수식

$$
\dot x = \Phi x + \Pi u + \Gamma v,\qquad
x = [\Delta d \;\; \Delta v \;\; a_f]^T,\quad u = a_{f,des},\quad v = a_p
$$

$$
\Phi = \begin{bmatrix} 0 & 1 & -\tau_h \ 0 & 0 & -1 \ 0 & 0 & -1/T_L \end{bmatrix},\qquad
\Pi = \begin{bmatrix} 0 \ 0 \ K_L/T_L \end{bmatrix},\qquad
\Gamma = \begin{bmatrix} 0 \ 1 \ 0 \end{bmatrix}
$$

$$
x(k+1) = Ax(k) + Bu(k) + Gv(k),\qquad y(k) = Cx(k),\quad
C = \begin{bmatrix} 1&0&0\0&1&0\0&0&1 \end{bmatrix}
$$

**State augmentation** (입력 $u$ 를 상태로 편입 → $\Delta u$ 를 새 입력으로 쓰기 위한 준비):

$$
x = [\Delta d \;\; \Delta v \;\; a_f \;\; a_{f,des}]^T
$$

$$
x(k+1) = \begin{bmatrix} A & B \ 0 & 0 \end{bmatrix} x(k) + \begin{bmatrix} 0 \ 1 \end{bmatrix} u(k) + \begin{bmatrix} G \ 0 \end{bmatrix} v(k),\qquad
y(k) = Cx(k),\quad
C = \begin{bmatrix} 1&0&0&0\0&1&0&0\0&0&1&0 \end{bmatrix}
$$

### B.2 MATLAB 코드 (화면 전사)

```matlab
%% ---- 연속시간 모델 ----
Ac=[0 1 -tauh;0 0 -1;0 0 -1/TL];
Bc=[0;0;KL/TL];
Cc=[1 0 0;0 1 0;0 0 1];
Gc=[0;1;0];

%% ---- 상태 확장 (State augmentation) ----
Ac_aug=[Ac Bc;zeros(1,3) 0];
Bc_aug=[zeros(3,1);1];
Gc_aug=[Gc;0];
Cc_aug=[Cc zeros(3,1);zeros(1,3) 1];

%% ---- 이산화 ----
Ad_aug=eye(4)+Ac_aug*Ts;
Bd_aug=Bc_aug*Ts;
Gd_aug=Gc_aug*Ts;
Cd_aug=Cc_aug;
```

### B.3 기호/표기 대응 및 확인 포인트

| 슬라이드 표기 | 코드 변수 | 크기 | 의미 |
|---|---|---|---|
| $\Phi$ (연속시간 시스템 행렬) | `Ac` | 3×3 | ⚠ 본문 §2의 예측행렬 $\Phi$(강제응답 행렬)와 **이름만 같고 다른 것**. 여기서는 그리스 문자 관례상 연속시간 $A$ 를 $\Phi$ 로 쓴 것 |
| $\Pi$ | `Bc` | 3×1 | 연속시간 입력행렬 |
| $\Gamma$ | `Gc` | 3×1 | 연속시간 외란(선행차 가속도)행렬 |
| $x=[\Delta d,\Delta v,a_f]$ | — | 3×1 | 본문 4.4의 5상태 모델보다 축소된 3상태 (jerk, $v_f$ 제외) |
| $u = a_{f,des}$ | — | 스칼라 | 목표 가속도 (하위 제어기로 전달되는 명령) |
| $v = a_p$ | — | 스칼라 | 선행차 가속도 = 측정 불가능한 외란 |
| `Ac_aug, Bc_aug, Gc_aug, Cc_aug` | — | 4×4, 4×1, 4×1, **4×4** | $u$ 를 4번째 상태로 편입 → 다음 단계에서 $\Delta u$ 기반 MPC(부록 A의 `Wdu`)를 구성하기 위한 준비 |
| `Ad_aug, Bd_aug, Gd_aug, Cd_aug` | — | 동일 | Forward Euler 이산화: $A_d = I + A_c T_s,\; B_d = B_c T_s,\; G_d = G_c T_s$ |

**주의 — 표기 충돌**: 이 부록의 $\Phi$(3×3 연속시간 행렬)는 본문 2단계·부록 A에서 쓴 **예측행렬 $\Phi$(강제응답, $(Np)\times(Nm)$ 크기)와 다른 대상**입니다. 강의자가 원 논문 표기($\Phi, \Pi, \Gamma$ = 연속시간 $A,B,G$)를 그대로 따른 것으로 보이며, 코드에서는 `Ac/Bc/Gc`로 이름이 구분되어 있어 혼동이 적습니다. 노트 작성 시 유의하세요.

**확인 필요**:
- ~~`Cc_aug`, `Cd_aug` 는 3×4 행렬로 보이나 재확인 필요.~~ → **해결(부록 D)**: `Cc` 가 3×3 이므로 `[Cc zeros(3,1); zeros(1,3) 1]` 은 **4×4 단위행렬 $I_4$** 입니다. 즉 $y_{aug} = x_{aug} = [\Delta d;\Delta v;a_f;a_{fdes}]$ 로, 비용함수의 `Var1` 이 4×4 인 것·`Phi` 가 `zeros(4*p,p)` 인 것과 정확히 맞아떨어집니다.
- `Ac`의 (2,3) 원소가 `-1`인 것은 $\dot{(\Delta v)} = -a_f + a_p$ 관계(부록 A 모델의 $\dot v_{rel} = -a_f+a_p$)와 일치합니다.

---

## 부록 C. 영상 코드 — 1) State Prediction 행렬 계산 (F, Φ) 전사

> 영상 "Code 분석" 화면(54:56 부근) 전사. 실행 파일: [acc_setup.m](../acc_setup.m)
> 이 부분이 본문 §2 **1단계**를 실제 MATLAB으로 구현한 코드입니다.

### C.1 슬라이드 수식

$$
F = \begin{bmatrix} CA \ CA^2 \ \vdots \ CA^{N_p} \end{bmatrix},\qquad
\Phi = \begin{bmatrix}
CB & 0 & 0 & \cdots & 0 \
CAB & CB & 0 & \cdots & 0 \
CA^2B & CAB & CB & \cdots & 0 \
\vdots & & & & 0 \
CA^{N_p-1}B & CA^{N_p-2}B & CA^{N_p-3}B & \cdots & 0
\end{bmatrix}
$$

$$
\text{State prediction 행렬:}\qquad Y = F x_k + \Phi U + \rho V
$$

$$
Y = \begin{bmatrix} y(k+1\mid k) \ \vdots \ y(k+N_p\mid k) \end{bmatrix},\qquad
U = \begin{bmatrix} u_k \ \vdots \ u_{k+N_p-1} \end{bmatrix},\qquad
V = \begin{bmatrix} v_k \ \vdots \ v_k \end{bmatrix}
$$

- 본문 §2 1단계의 $Y=Fx_k+\Phi U$ 에 **외란 예측항 $\rho V$** 가 추가된 형태 (본문 4.5의 $\Gamma W$ 와 같은 역할). 여기 $\rho$ 는 부록 A의 slack 가중치 `rho`와 **다른 기호**이니 주의 — 외란 예측행렬 표기로 쓰인 것으로 보이며, 다음 코드(외란 예측행렬 계산부)에서 실제 변수명을 재확인하세요.
- $V$ 는 $v_k$(현재 시점 선행차 가속도)를 예측구간 전체에 **동일하게 반복**해 채운 벡터 → "미래에도 현재 외란이 유지된다"는 가정 (본문 4.5에서 언급한 방식과 일치)

### C.2 MATLAB 코드 (화면 전사)

```matlab
p=10;%horizon length 설정

F=[];
for i=1:p
    F=[F;Cd_aug*Ad_aug^p];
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
```

### C.3 코드 해설 (본문 1단계와 대응)

| 코드 | 수식 대응 | 설명 |
|---|---|---|
| `p=10` | $N_p$ | 예측 구간 길이 |
| `F=[F; Cd_aug*Ad_aug^p]` | $F$ 의 $i$번째 블록 $= CA^i$ | 매 반복 $F$ 를 세로로 이어붙임 (`[]`에서 시작해 누적) |
| `Phi_row=[Phi_row Cd_aug*Ad_aug^(j-1)*Bd_aug]` | $\Phi$ 의 $i$행 원소들: $CA^{i-1}B, \dots, CB$ | `j`를 `i`부터 `1`까지 거꾸로 돌며 한 행(row)을 **가로로** 채움 → 대각선 포함 하삼각 구조 자연스럽게 생성 |
| `Phi=zeros(4*p,p)` → 이중 for(`kk,kkk`)로 대입 | $\Phi$ 전체 조립 | 한 행씩 만든 `Phi_row`를 `Phi`의 해당 블록 위치에 복사 |

**⚠ 확인 필요 (버그로 보이는 부분)**: `F=[F;Cd_aug*Ad_aug^p];` 에서 지수가 루프 변수 `i`가 아니라 **상수 `p`로 고정**되어 있습니다. 수식 $F=[CA;CA^2;\dots;CA^{N_p}]^T$ 대로라면

```matlab
F=[F;Cd_aug*Ad_aug^i];
```

가 되어야 각 행이 $CA^1, CA^2,\dots,CA^{N_p}$ 로 달라집니다. 화면 그대로는 **모든 블록이 $CA^{10}$ 으로 동일**해집니다.

→ **[6.2절에서 수치로 확정](#62-먼저-검증--맞게-짰는가부터)**: 예측값과 실제 10스텝 전개를 비교하면 `^i` 는 오차 5.6e-16(일치), `^p` 는 오차 **1.380(불일치)** 입니다. 버그가 맞습니다.
단, **[6.5절](#65-ad_augp-버그의-실제-영향)** 에서 보듯 이 버그로 폐루프가 발산하지는 않습니다 — MPC가 틀린 예측을 조용히 삼키기 때문이며, 그래서 이 검증이 꼭 필요합니다.

**행렬 크기 확인**: `Phi=zeros(4*p,p)` 로 열 크기가 `p`(스칼라 1개)로 잡혀 있는데, 이는 **입력 $u$ 가 스칼라(1차원)이기 때문**입니다 (`Bd_aug`가 4×1). 행 크기 `4*p` 는 `Cd_aug = I_4` (부록 B 참조) 로 출력이 4개이기 때문이며, **정확합니다**. 실행해보면 `Phi` 는 40×10 입니다.

---

## 부록 D. 영상 코드 — 2) Cost Function 구성 전사

> 슬라이드 30. 실행 파일: [acc_transcript_video.m](../acc_transcript_video.m) (2단계 부분)

### D.1 슬라이드 수식

$$
L(y,u,\Delta u) = \sum_{i=0}^{p-1}\big\|\Omega\,y(k+i+1\mid k)\big\|^2_{w_y}
+ \sum_{i=0}^{p-1}\big\|u(k+i\mid k)\big\|^2_{w_u}
+ \sum_{i=0}^{p-1}\big\|\Delta u(k+i\mid k)\big\|^2_{w_{\Delta u}}
$$

$$
L = \begin{bmatrix} Y \\ x_4 \end{bmatrix}^T
\underbrace{\begin{pmatrix} \Omega^T w_y \Omega & 0 \\ 0 & w_u \end{pmatrix}}_{\text{블록 } \to \text{ 전체를 } \tau \text{ 로 정의}}
\begin{bmatrix} Y \\ x_4 \end{bmatrix} + U^T w_{\Delta u} U
$$

$$
= U^T\{\Phi^T \tau \Phi + w_{\Delta u}\}U + 2\{x_k^T F^T \tau \Phi + V^T \rho^T \tau \Phi\}U + \text{const.}
$$

본문 §2 2단계의 $J = \tfrac12 U^THU + f^TU$ 와 정확히 같은 구조이고, 외란 항 $V^T\rho^T\tau\Phi$ 만 추가된 것입니다.

### D.2 MATLAB 코드 (화면 전사)

```matlab
%cost function 부분
Var1=[Omega'*Wy*Omega zeros(3,1);zeros(1,3) Wu];%weighting
H=2*(Phi'*blkdiag(Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1)*Phi+eye(10)*Wdu);

VV1=F'*blkdiag(Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1)*Phi; % quadprog의 f를 계산하기위함
VV2=Rho'*blkdiag(Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1,Var1)*Phi;
```

- `blkdiag(Var1 × 10)` = `kron(eye(p), Var1)` 과 완전히 동일합니다. 두 표현의 결과가 같음을 수치로 확인했습니다(부록 G 검증 ①).
- `H` 는 $x_k$ 와 무관 → **오프라인 1회 계산**. `VV1`, `VV2` 는 매 스텝 `f` 를 만들기 위한 **중간 행렬**이며 역시 오프라인 계산입니다.
- 실시간으로는 `f = 2*(VV1'*xk + VV2'*V)` 한 줄만 계산합니다. 본문 §2 "H는 고정, f는 매 스텝 갱신" 이 그대로 구현된 것입니다.

### D.3 ★ `Omega` 의 정체 — "운전자 요구 응답(Driver desired response)"

부록 A에서 "추정"으로 남겨뒀던 `Omega` 의 의미가 비용함수 코드를 보면 확정됩니다.

$$
\Omega\,y = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ k_D & k_V & -1 \end{bmatrix}
\begin{bmatrix} \Delta d \\ \Delta v \\ a_f \end{bmatrix}
= \begin{bmatrix} \Delta d \\ -\Delta v \\ \;k_D \Delta d + k_V \Delta v - a_f \end{bmatrix}
$$

가중치 $w_y = \mathrm{diag}(0.06,\,1,\,5\times10^{-5})$ 와 함께 보면 비용은

$$
0.06\,\Delta d^2 \;+\; 1\cdot \Delta v^2 \;+\; 5\times10^{-5}\big(\underbrace{k_D\Delta d + k_V\Delta v}_{\textstyle a_{des}} - a_f\big)^2
$$

**세 번째 항이 핵심입니다.** $a_{des} = k_D\Delta d + k_V\Delta v$ 는 교통공학에서 쓰는 **선형 차량추종(car-following) 모델**, 즉 "사람 운전자라면 이 상황에서 낼 가속도"입니다. 그 값과 실제 $a_f$ 의 차이를 벌점화한다는 것은

> "제어기가 수학적으로 최적인 가속도가 아니라, **사람이 낼 법한 가속도**를 내도록 유도한다"

는 뜻입니다. 본문 4.5에서 "운전자 요구 응답 = 기준 궤적을 지수 감쇠로"라고 추정했던 부분의 **실제 구현이 바로 이것**입니다. 논문 제목의 세 목표 중 ③(운전자 만족)이 이 한 줄에 들어 있습니다.

| 비용 항 | 대응 목표 | 가중치 |
|---|---|---|
| $\Delta d^2$ | ① 추종 성능 (차간거리 유지) | 0.06 |
| $\Delta v^2$ | ① 추종 성능 (속도 맞추기) | 1.0 |
| $(a_{des}-a_f)^2$ | ③ 운전자 요구 응답 | 5e-5 |
| $u^2$ (`Wu`) | ② 연비 (가속도 억제) | 1e-4 |
| $\Delta u^2$ (`Wdu`) | ③ 승차감 (jerk 억제) | 1e-3 |

> **참고**: `Omega` 2행의 `-1` 은 제곱되면서 사라지므로 비용에는 영향이 없습니다(부호는 무의미). 제약식에는 `Omega` 가 아니라 `C2` 가 쓰이므로 여기서도 영향 없습니다.
> **참고**: $w_y$ 세 번째 성분이 $5\times10^{-5}$ 로 매우 작아, 이 코드에서는 운전자 요구 응답 항이 사실상 거의 꺼져 있습니다. 논문 Table I 값(0.5)으로 올리면 이 항의 효과를 볼 수 있습니다.

---

## 부록 E. 영상 코드 — 3) Constraints 설정 전사

> 슬라이드 31·32. 본문 §2 3단계 "$Y$ 제약 → $U$ 제약 변환"의 실제 구현.

### E.1 슬라이드 수식

$$
y_{min}\cdot\mathbf{1} \le Y \le y_{max}\cdot\mathbf{1}
\;\Longrightarrow\;
y_{min}\cdot\mathbf{1} \le Fx_k + \Phi U + \rho V \le y_{max}\cdot\mathbf{1}
$$

$$
\boxed{\begin{aligned}
\Phi U &\le y_{max}\cdot\mathbf{1} - Fx_k - \rho V \\
-\Phi U &\le -y_{min}\cdot\mathbf{1} + Fx_k + \rho V
\end{aligned}}
\qquad\Longrightarrow\qquad A_{in}U \le b_{in}
$$

여기서 $U$ 는 $\Delta u_0 \sim \Delta u_{p-1}$ 입니다 (입력 그 자체가 아니라 **입력 증분**).

### E.2 MATLAB 코드 (화면 전사)

```matlab
lb=dumin*ones(p,1); % p by 1 크기의 행렬, delta_a에 대한 제한 값
ub=dumax*ones(p,1);

C1=[0 0 0 1];%eq16 umax만, row 1 % 4개의 x중 a 선택 행렬
C2=[1 0 0 0;0 1 0 0;0 0 1 0];%eq17 ymax만, row 3  %4개의 x중 y 선택 행렬

Cin=[C1;C2];

F_in1=[];
for i=1:p
    F_in1=[F_in1;Cin*Ad_aug^p];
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

Rho_in1=zeros(1*p,p);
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
```

화면에서 잘린 마지막 조립 부분은 슬라이드 수식대로 복원했습니다.

```matlab
Phi_in=[ Phi_in1;-Phi_in1];      % A_in   (80x10)
FF_in =[-F_in1  ; F_in1  ];      % x_k 계수 (80x4)
Rho_in=[-Rho_in1; Rho_in1];      % V 계수  (80x10)
% 실시간 :  bin = [bin1;bin2] + FF_in*xk + Rho_in*V
```

### E.3 코드 해설

| 코드 | 의미 |
|---|---|
| `lb`, `ub` | $\Delta u \in [-2, 2]$ m/s³. **최적화 변수 자체의 상하한** → quadprog 의 `lb`,`ub` 자리 |
| `C1=[0 0 0 1]` | 확장 상태 4개 중 **$x_4 = a_{fdes}(=u)$** 만 뽑는 행. → $u$ 제약(논문 eq.16)용 |
| `C2` (3×4) | 확장 상태 중 **$[\Delta d;\Delta v;a_f]$** 를 뽑는 행. → $y$ 제약(논문 eq.17)용 |
| `Cin=[C1;C2]` (4×4) | 둘을 합쳐 한 번에 처리. 한 블록 = $[u;\Delta d;\Delta v;a_f]$ |
| `yymax=[umax;ymax]` 반복 | 그래서 상한 벡터도 $[u_{max}; y_{max}]$ 순서로 쌓임 (4×10 = 40개) |
| `yymin=[-umin;-ymin]` | 하한을 $-\Phi U \le -y_{min}+\dots$ 형태로 옮기기 위해 **미리 부호를 뒤집어** 저장 |
| `Phi_in1`, `Rho_in1` | 1단계의 `Phi`, `Rho` 와 **완전히 같은 이중 for 문**, `Cd_aug` 자리에 `Cin` 만 바뀜 |

**중요**: `bin` 에는 $x_k$ 와 $V$ 가 들어갑니다 → 본문 §2 3단계에서 강조한 **"$A_{in}$ 은 고정, $b_{in}$ 은 매 스텝 갱신"** 이 그대로 구현되어 있습니다.

**⚠ 사소한 버그 2건 (동작에는 영향 없음)**
1. `F_in1=[F_in1;Cin*Ad_aug^p];` — 부록 C의 `F` 와 **똑같이 지수가 상수 `p`** 입니다. `^i` 가 맞습니다.
2. `Rho_in1=zeros(1*p,p);` — 인덱스가 `pp*(i-1)+kk` (최대 40) 까지 가는데 10행으로만 잡아놨습니다. MATLAB 이 자동으로 배열을 늘려주기 때문에 결과는 맞지만, `zeros(pp*p,p)` 가 옳습니다.

**⚠ 빠진 제약**: 이 코드에는 **안전거리 $d \ge d_{s0}$ 제약이 명시적으로 없습니다.** 대신 $\Delta d \ge -10$ 이 그 역할을 간접적으로 합니다 ($d = \Delta d + d_0 + t_h v_f$ 이므로 20 m/s 주행 중이면 $d \ge 48$ m 가 보장). `ds0=7.5` 는 코드에서 실제로 쓰이지 않습니다.

---

## 부록 F. 영상 코드 — 4) QP Solver / Simulink 전사

> 슬라이드 33·34. 실행 파일: [acc_solve.m](../acc_solve.m), [build_acc_simulink.m](../build_acc_simulink.m)

### F.1 Simulink 블록 구성 (슬라이드 33)

```mermaid
flowchart LR
    E["e = 3개 state 오차<br/>Δd, Δv, a_f"] --> MUX[Mux]
    UD["z⁻¹<br/>이전 u"] --> MUX
    MUX -->|xk 4x1| FCN["MATLAB Function<br/>fcn(xk, v)"]
    V["v = a_p"] --> FCN
    FCN -->|"y = a_fdes"| OUT((u))
    FCN -->|y1 = Δu| SC1[Scope]
    FCN -->|y2 = exitflag| SC2[Scope]
    OUT --> UD
```

**핵심 포인트**: 확장 상태의 4번째 원소 $x_4 = a_{fdes}(k-1)$ 는 **센서로 측정하는 값이 아니라 제어기가 직전에 자기가 낸 출력**입니다. 그래서 `z⁻¹`(Unit Delay)로 되먹임해서 Mux 로 합칩니다. 이것이 상태 확장(부록 B)의 실제 모습입니다.

### F.2 MATLAB 코드 (화면 전사)

```matlab
function [y,y1,y2] = fcn(xk,v, H, VV1, VV2, Phi_in, Rho_in, FF_in, bin1, bin2, Ts)

f=zeros(10,1);
bin=zeros(80,1);

f=2*(VV1'*xk+VV2'*(v*ones(10,1)));%실시간계산
bin=[bin1;bin2]+FF_in*xk+Rho_in*(v*ones(10,1));%실시간계산

options = optimoptions('quadprog','Algorithm','Active-set');
[x,fval,exitflag,output,lambda]=quadprog(H,f,Phi_in,bin,[],[],[],[],zeros(10,1),options);

y=xk(4,1)+x(1,1)*Ts;%시스템입력자체는 가속도가 입력이므로, delta u -> u환산 필요
y1=x(1,1); % (delta) u_k
y2=exitflag;
```

### F.3 코드 해설 — 본문 §2 4단계와 대응

| 코드 | 본문 4단계 표와 대응 |
|---|---|
| `H` | 2차항 행렬. 오프라인 고정 |
| `f=2*(VV1'*xk+VV2'*V)` | 1차항. **매 스텝 갱신** ✓ |
| `Phi_in` | quadprog 의 `A` (부등식 계수). 고정 |
| `bin` | quadprog 의 `b`. **매 스텝 갱신** ✓ |
| `[],[]` | `Aeq`, `beq` **미사용** (슬라이드에도 파란 X 표시) |
| `zeros(10,1)` | `x0` (초기 추정값) |
| `exitflag` | 1이면 정상 수렴. Scope 로 감시 ✓ |
| `x(1,1)` | **첫 번째 입력만 사용** → Receding Horizon ✓ |

**`y=xk(4,1)+x(1,1)*Ts` 한 줄의 의미**
최적화 변수는 $\Delta u$(가속도의 변화율, 단위 m/s³)인데 시스템이 받는 입력은 가속도 $a_{fdes}$ 입니다. 확장 모델 $B_{d,aug}=[0;0;0;T_s]$ 에 따라

$$
u(k) = \underbrace{u(k-1)}_{x_4} + T_s\,\Delta u(k)
$$

로 적분해서 돌려줍니다. 즉 **MPC 내부에서는 jerk 를 계획하고, 차량에는 가속도를 준다** — 이것이 `Wdu` 가 승차감 가중치인 이유입니다.

**⚠ 확인 필요 2건**
1. **`lb`,`ub` 가 quadprog 에 전달되지 않았습니다.** 슬라이드 31에서 `lb=dumin*ones(p,1)` 을 만들어놓고, 정작 호출에서는 7·8번째 인자가 `[],[]` 입니다. 이대로면 **$\Delta u$ 제한이 적용되지 않습니다.** 실제로 돌려보면 $\Delta u$ 가 한계(±2)의 **7배**까지 튑니다(§6.4 실험 1). 전달하는 것이 맞습니다.
2. `'Active-set'` 의 대소문자 — R2026a 에서는 `'active-set'` (소문자) 을 권장합니다.

---

# 6장. 직접 구현하고 돌려본 결과

> 환경: MATLAB R2026a (Optimization Toolbox, Simulink, Control System Toolbox)
> 모든 수치는 실제 실행 결과입니다.

## 6.1 만든 파일

| 파일 | 역할 |
|---|---|
| [acc_params.m](../acc_params.m) | 0단계. 설계 상수 + 실험 스위치 (부록 A 전사) |
| [acc_transcript_video.m](../acc_transcript_video.m) | **영상 화면 그대로의 전사본** (버그 포함, 대조용) |
| [acc_setup.m](../acc_setup.m) | 1~3단계 설계. 예측·비용·제약 행렬 생성 |
| [acc_solve.m](../acc_solve.m) | 4단계. QP 1스텝 — quadprog 을 부르는 **유일한** 곳 |
| [acc_simulate.m](../acc_simulate.m) | 순수 MATLAB 폐루프 시뮬레이터 |
| [acc_scenario.m](../acc_scenario.m) | 선행차 시나리오 (`main` / `brake` / `brake2`) |
| [acc_axes.m](../acc_axes.m) | 플롯 헬퍼 |
| [acc_verify.m](../acc_verify.m) | **6.2절의 3가지 자동 검증** |
| [acc_run.m](../acc_run.m) | 메인 시나리오 실행 + 그림 |
| [acc_experiments.m](../acc_experiments.m) | 실험 1~3 |
| [acc_qp_simulink.m](../acc_qp_simulink.m) | Simulink extrinsic 래퍼 |
| [build_acc_simulink.m](../build_acc_simulink.m) | Simulink 모델을 코드로 생성 |
| [run_acc_simulink.m](../run_acc_simulink.m) | 모델 생성 → 실행 → MATLAB 결과와 교차검증 |

**실행 방법**

```bash
matlab -batch "acc_verify"
```

```bash
matlab -batch "acc_run"
```

```bash
matlab -batch "acc_experiments; acc_exp3"
```

```bash
matlab -batch "run_acc_simulink"
```

## 6.2 먼저 검증 — "맞게 짰는가"부터

코드를 돌리기 전에 **3가지 자동 검증**을 통과시켰습니다. 본문 §5의 디버깅 팁 그대로입니다.

| 검증 | 방법 | 결과 |
|---|---|---|
| ① 전사본 == 함수화 버전 | 두 방식으로 만든 `F, Phi, Rho, H, VV1, VV2, Phi_in, FF_in, Rho_in, bin` 을 전부 비교 | **max 차이 0** (H만 8.7e-19, 부동소수점 오차) |
| ② 예측행렬이 진짜 미래를 맞추는가 | 임의의 $x_k, U, V$ 에 대해 $Fx_k+\Phi U+\rho V$ vs 모델을 10스텝 직접 전개한 값 | 지수 `i` → **5.6e-16 (일치)**<br>지수 `p` → **1.380 (불일치)** |
| ③ 제약 없을 때 QP == 해석해 | $U^*=-H^{-1}f$ 와 `quadprog` 결과 비교 | **max 차이 4.4e-15**<br>$H$ 최소고유값 **2.0e-3 > 0** → 볼록 확정 |

검증 ②가 **부록 C에서 지적한 `Ad_aug^p` 가 실제로 버그임을 수치로 확정**해 줍니다. 오차 1.38 은 "예측이 틀렸다"는 뜻입니다.
검증 ③은 본문 §2 Q1("왜 미분해서 0 놓으면 되는가")을 실증합니다 — Hessian이 양정치라 볼록이고, 실제로 해석해와 QP 해가 일치합니다.

## 6.3 메인 시나리오 결과

**설정**: 20 m/s 정속 추종 중, 차간거리가 목표보다 5 m 벌어진 상태에서 시작.
선행차가 $t=10$ s 가속(+1.0), $t=25$ s 감속(−0.5), $t=45$ s 재가속(+0.5).

![main](img/fig1_main.png)

```
QP solve time  : 0.48 ms/step  (Ts = 100 ms)
QP failures    : 0 / 601
RMS dd         : 2.449 m
RMS dv         : 0.392 m/s
max |a_f|      : 1.116 m/s^2  (limit 2.0)
max |jerk|     : 1.578 m/s^3
u range        : [-0.600, 1.500]  (limit [-0.6, 1.5])   <- 양쪽 한계에 정확히 붙음
du range       : [-2.000, 2.000]  (limit [-2.0, 2.0])   <- 양쪽 한계에 정확히 붙음
```

**읽는 법**

1. **잘 돌아간다**: 차간거리가 목표선($d_{des}=d_0+t_h v_f$)을 따라다니고, 속도가 선행차를 추종합니다. QP 실패 0회.
2. **제약이 실제로 작동한다**: `u` 와 `du` 가 한계값에 **정확히** 붙었습니다(1.500, -0.600, ±2.000). 이건 우연이 아니라 최적해가 **제약 경계 위**에 있다는 뜻입니다 — 본문 §2 Q2에서 말한 "기울기가 0이 아닌 최적점". 그래서 `dJ/dU=0` 만으로는 절대 나올 수 없는 해입니다.
3. **실시간성**: QP 한 번 푸는 데 0.48 ms, 샘플링 주기는 100 ms → **약 200배 여유**. MPC가 무겁다지만 이 규모(변수 10개, 제약 80개)에서는 자동차 ECU급에서도 충분합니다.
4. **$\Delta d$ 가 0으로 완전히 수렴하지 않는 것은 버그가 아니라 설계 의도**입니다. $w_y$ 에서 $\Delta v$ 가중치(1.0)가 $\Delta d$ 가중치(0.06)의 **16배**입니다. 즉 "거리를 정확히 맞추는 것보다 **속도를 부드럽게 맞추는 것**을 우선"하도록 튜닝되어 있습니다. 이것이 바로 multi-objective 의 절충 — 거리 오차를 조금 허용하는 대신 가감속과 jerk를 줄여 연비·승차감을 얻습니다.

## 6.4 실험 1 — 제약을 끄면 어떻게 되나

같은 시나리오에서 `Phi_in`/`bin` 과 `lb`/`ub` 를 모두 빼고(=본문 §2의 $dJ/dU=0$ 해와 동등) 돌려봤습니다.

| 지표 | 제약 ON | 제약 OFF | 한계 |
|---|---|---|---|
| RMS $\Delta d$ [m] | 2.449 | 2.411 | — |
| RMS $\Delta v$ [m/s] | 0.392 | 0.402 | — |
| max \|u\| [m/s²] | **1.500** | **1.674** ❌ | 1.5 |
| max \|Δu\| [m/s³] | **2.000** | **14.903** ❌ | 2.0 |
| max \|jerk\| [m/s³] | 1.578 | 2.970 | — |
| 한계 위반 | 0 스텝 | u 4스텝, Δu **14스텝** | — |

![experiments](img/fig2_experiments.png)

- 제약 OFF는 추종 성능(RMS)이 거의 같으면서 **$\Delta u$ 를 한계의 7.5배까지 요구**합니다. 실제 차량에서는 액추에이터가 못 따라가고, 승객은 덜컹거림을 느낍니다.
- **이것이 슬라이드 34의 `lb`,`ub` 미전달이 실제 문제인 이유입니다.** 만들어만 놓고 넘기지 않으면 Δu 제약이 통째로 빠집니다.
- 동시에 이 실험은 **"MPC 안 써도 되는 거 아냐?"에 대한 답**이기도 합니다. 성능만 보면 비슷한데, **지킬 걸 지키느냐**에서 갈립니다.

## 6.5 실험 2 — `Ad_aug^p` 버그의 실제 영향

| 지표 | 지수 `i` (정상) | 지수 `p` (화면 그대로) |
|---|---|---|
| RMS $\Delta d$ [m] | 2.449 | 2.135 |
| RMS $\Delta v$ [m/s] | 0.392 | 0.410 |
| max \|a_f\| | 1.116 | 0.844 |
| max \|jerk\| | 1.578 | 1.343 |
| QP 실패 | 0 | 0 |

**의외의 결과**: 버그 버전이 발산하지 않습니다. 오히려 이 시나리오에서는 RMS $\Delta d$ 가 조금 더 낮습니다.

**왜 그런가 — 그리고 이게 왜 무서운가**

- $F$ 가 틀려도 그것은 여전히 $x_k$ 에 대한 **선형 사상**입니다. 즉 "의도한 제어기"가 아니라 **다른 제어기**가 되었을 뿐, 구조가 깨진 건 아닙니다.
- 게다가 MPC는 **매 스텝 새 측정값으로 다시 풉니다(receding horizon)**. 예측이 다소 틀려도 피드백이 계속 교정하기 때문에 웬만해선 티가 안 납니다.
- 성능이 "더 좋아 보이는" 것도 우연입니다. $F$ 가 $CA^{10}$ 로 고정되면 자유응답을 과대평가해서 더 보수적(=덜 공격적)인 입력을 내는데, 이 시나리오에서는 그게 유리하게 작동했을 뿐입니다.

> **교훈**: MPC는 틀린 예측행렬을 **조용히 삼킵니다.** 시뮬레이션이 그럴듯하게 돌아간다고 1단계가 맞다는 보장이 전혀 없습니다.
> 그래서 §6.2의 검증 ②(예측값 vs 실제 전개 비교)를 **반드시** 돌려야 합니다. 이 한 줄짜리 테스트가 없었다면 이 버그는 끝까지 발견되지 않았을 겁니다.

## 6.6 실험 3 — 제약과 안전: 이 장의 하이라이트

### (a) `umin`/`umax` 는 정말 뒤바뀐 것인가

부록 A에서 "논문과 뒤바뀐 것 같다"고 의심했던 부분을 **중간 강도 제동**(선행차 −1.5 m/s², 4초)으로 검증했습니다.

| 지표 | 영상 $u\in[-0.6,\,1.5]$ | 논문 $u\in[-1.5,\,0.6]$ |
|---|---|---|
| 최대 감속 $a_f$ [m/s²] | **−0.600** (한계에 막힘) | −1.494 |
| 최저 $\Delta v$ [m/s] | **−3.930** ❌ (제약 −3 위반) | −1.322 ✓ |
| 최저 $\Delta d$ [m] | **−8.111** | −0.005 |
| QP 실패 | **35 스텝** | **0 스텝** |

![braking](img/fig3_braking.png)

**결론: 영상 코드의 `umin=-0.6`, `umax=1.5` 는 논문 Table I 의 값이 뒤바뀐 것이 맞습니다.**
감속 능력이 0.6 m/s² 밖에 없으면 선행차가 1.5 m/s² 로만 감속해도 따라잡지 못해 상대속도 제약(−3 m/s)이 깨지고, 그 순간부터 **QP가 해를 못 찾습니다**(35스텝). 물리적으로도 브레이크가 액셀보다 강한 게 정상입니다.

### (b) Hard constraint 의 함정 — 그리고 constraint softening

이번엔 **급제동**(선행차 −3 m/s², 3초)으로, 논문 값(`umin=-1.5`)을 쓰고 돌렸습니다.

| 지표 | Hard constraint | Soft constraint ($\rho=10^3$) |
|---|---|---|
| QP 실패 | **248 / 301 스텝** | **0 스텝** |
| 최소 차간거리 [m] | **−0.89 → 추돌** 💥 | **35.74** ✓ |
| 최대 감속 [m/s²] | −0.60 (제동 멈춤) | **−1.50** (풀 브레이크) |
| 최저 $\Delta v$ [m/s] | −7.53 | −5.66 |
| 최대 slack $\varepsilon$ | 0 | 4.01 |

**무슨 일이 벌어졌나**

1. 선행차가 −3 m/s² 로 제동 → 상대속도 $\Delta v$ 가 제약 하한(−3 m/s)을 **현재 상태에서 이미** 넘어감.
2. 그러면 예측 구간 전체에서 제약을 만족시킬 $U$ 가 **존재하지 않습니다** → QP infeasible, `exitflag = -2`.
3. 제어기는 해를 못 내고, 안전 fallback으로 직전 입력을 유지 → **브레이크를 더 밟지 못하고 그대로 추돌**.

이것이 본문 §2 Q5에서 말한 **feasibility 문제**의 실물입니다. 제약을 빡빡하게 잡을수록 "평소엔 완벽, 비상시엔 먹통"이 됩니다.

**해결 = 논문의 constraint softening**

$$
y_{min} - \varepsilon V \le y \le y_{max} + \varepsilon V, \qquad
J' = J + \rho\,\varepsilon^2,\quad \varepsilon \ge 0
$$

- 최적화 변수를 $[U;\ \varepsilon]$ 로 한 칸 늘리고, $A_{in}$ 에 $-V_{soft}$ 열을 붙이면 끝입니다.
- $V_{soft}$ 에서 **입력 제약(액추에이터 물리한계)은 0(hard)**, **출력 제약(성능·승차감)은 1(soft)** 로 두었습니다.
- 결과: 평소엔 $\varepsilon=0$ (제약 준수), 급제동 순간에만 $\varepsilon$ 이 4.01까지 올라가 $\Delta v$ 제약을 잠시 풀어주고, 그 덕분에 **QP가 계속 풀려서 풀 브레이크(−1.5)를 끝까지 낼 수 있었습니다.**

> 한 줄 요약: **"안전은 절대, 승차감은 되도록"** 이라는 우선순위를 슬랙 변수 하나로 수식화한 것.
> 이게 논문 제목의 "Multi-Objective" 가 실무에서 실제로 작동하게 만드는 장치입니다.

## 6.7 Simulink 모델

[build_acc_simulink.m](../build_acc_simulink.m) 이 슬라이드 33의 구조를 그대로 코드로 생성합니다 (`acc_mpc_model.slx`).

![simulink](img/fig4_simulink.png)

```
[build_acc_simulink] acc_mpc_model.slx created
[sim] acc_mpc_model done in 12.0 s

===== Simulink vs pure-MATLAB =====
  max |dd diff| = 0.000e+00 m
  max |af diff| = 0.000e+00 m/s^2
  max |u  diff| = 0.000e+00 m/s^2
  QP fail (Simulink) = 0 / 601
```

**순수 MATLAB for 루프와 Simulink 결과가 비트 단위로 일치**합니다. 그림의 빨간 점선(MATLAB)이 파란 실선(Simulink) 아래 완전히 가려져 있습니다.

**구현 팁 (영상과 다른 점)**
- MATLAB Function 블록은 코드 생성 규칙을 따르기 때문에 `quadprog` 를 그대로 넣으면 걸립니다. `coder.extrinsic('acc_qp_simulink')` 로 외부 함수 호출로 빼고, 출력 변수를 미리 `du=0; ef=0;` 으로 선언해 타입을 알려줘야 합니다.
  (영상 코드의 `f=zeros(10,1); bin=zeros(80,1);` 도 같은 이유의 사전 선언입니다.)
- 설계행렬은 블록 입력으로 10개씩 넘기는 대신 `persistent` 로 캐싱했습니다.
- `z⁻¹`(Unit Delay)이 있어서 대수 루프(algebraic loop)가 생기지 않습니다. 플랜트 $D=0$ 인 것도 같은 이유로 중요합니다.

---

# 7장. 결론 — 그래서 MPC란 무엇인가

4단계를 다 짜고, 돌리고, 부숴보고 나서 남는 것은 결국 이겁니다.

## 7.1 한 문장

> **MPC는 "모델로 앞을 내다보고, 지켜야 할 선을 넘지 않는 범위에서, 가장 좋은 미래 계획을 매 순간 다시 세우는" 제어기다.**

## 7.2 4단계를 다시 한 줄씩

| 단계 | 하는 일 | 이 프로젝트에서의 모습 |
|---|---|---|
| **1. 예측** | 미래를 $x_k$ 와 $U$ 의 **선형식**으로 표현 | $Y = Fx_k + \Phi U + \rho V$. $F$=자유응답(가만두면 벌어질 일), $\Phi$=강제응답(내가 바꿀 수 있는 몫) |
| **2. 비용** | "무엇이 좋은가"를 **2차식**으로 정의 | 차간거리·상대속도·운전자다움·연비·승차감을 가중치로 절충 → $\tfrac12U^THU+f^TU$ |
| **3. 제약** | "무엇은 안 되는가"를 **선형 부등식**으로 | $Y$ 에 대한 제약을 $Y=Fx_k+\Phi U$ 로 $U$ 에 대한 제약으로 변환 → $A_{in}U\le b_{in}$ |
| **4. 최적화** | 그 안에서 **최선의 $U$** 를 찾고 **첫 칸만** 실행 | `quadprog` 0.48 ms, `U(1)` 만 인가하고 다음 스텝에 다시 |

**1~3단계가 전부 "선형·2차" 형태로 떨어지는 것이 MPC의 마법입니다.** 그래서 비선형 최적화가 아니라 **QP**가 되고, QP는 볼록이라 **전역 최적해를 밀리초 안에** 찾을 수 있습니다. MPC 설계의 기술이란 사실상 "내 문제를 어떻게 $H, f, A, b$ 로 접어 넣을 것인가"입니다.

## 7.3 이 프로젝트가 실제로 증명한 것

1. **제약이 MPC의 존재 이유다** (§6.4)
   제약을 끄면 성능 지표는 거의 같은데 $\Delta u$ 가 한계의 7.5배로 튑니다. 성능이 아니라 **"지킬 것을 지키는 능력"**이 MPC의 값어치입니다.

2. **$dJ/dU=0$ 으로는 부족하다** (§6.3)
   메인 시나리오에서 최적 입력이 한계값(1.500 / −0.600 / ±2.000)에 **정확히 붙었습니다.** 최적점이 경계 위에 있다는 뜻이고, 미분=0으로는 절대 나올 수 없는 해입니다. **그래서 QP solver 가 필요합니다.**

3. **LQR과의 차이가 여기서 갈린다**
   제약이 비활성인 구간에서 MPC는 사실상 LQR 같은 선형 피드백입니다(§6.2 검증 ③이 그걸 보여줍니다 — 제약이 없으면 닫힌 해가 존재). 차이는 제약에 닿는 순간 나타납니다. LQR은 잘라내는 것밖에 못 하지만, MPC는 **한계를 미리 알고 그것을 감안해 계획**합니다.

4. **MPC는 틀린 모델을 조용히 삼킨다** (§6.5)
   예측행렬이 명백히 틀렸는데도(오차 1.38) 폐루프는 멀쩡히 돌았습니다. Receding horizon 의 피드백이 가려준 것입니다. **강인함인 동시에 함정**이고, 그래서 단계별 수치 검증이 필수입니다.

5. **Feasibility 는 성능이 아니라 안전 문제다** (§6.6)
   급제동에서 하드 제약은 QP를 infeasible 로 만들고 제어기를 **멈춰세워 추돌**로 이어졌습니다. Soft constraint 하나로 살아났습니다. 논문이 지면을 할애해 constraint softening 을 다루는 이유가 시뮬레이션 한 번에 드러납니다.

6. **다목적 제어는 가중치의 언어로 말한다** (§6.3, 부록 D)
   $w_y=\mathrm{diag}(0.06,\,1,\,5\text{e-}5)$ 라는 숫자 세 개가 "거리 정확도보다 속도 부드러움을 16배 중시하고, 사람다운 가속은 거의 고려 안 한다"는 **설계 철학**을 그대로 담고 있습니다. $\Delta d$ 가 0으로 안 붙는 건 버그가 아니라 이 선택의 결과입니다.

## 7.4 MPC를 쓸지 말지 판단하는 기준

| 이런 문제라면 | 추천 |
|---|---|
| 제약이 없거나 거의 안 닿음, 계산자원 빠듯 | **LQR / PID** — MPC 써봐야 같은 답 |
| 액추에이터 한계·안전 한계에 **자주 닿음** | **MPC** |
| 입력·출력이 여러 개이고 서로 얽힘 | **MPC** (SISO 루프 여러 개보다 깔끔) |
| 목표가 여러 개이고 **절충**이 필요 | **MPC** (가중치로 명시적 조절) |
| 미래 경로·외란을 **미리 알 수 있음** | **MPC** (preview 로 선제 대응) |
| 샘플링 주기가 수십 µs 급 | MPC는 신중히 (explicit MPC 검토) |

## 7.5 다음에 해볼 것

- [ ] $w_y$ 세 번째 성분을 논문 값(0.5)으로 올려 **운전자 요구 응답** 항의 효과 확인
- [ ] $N_p$ 를 10 → 20, 30 으로 늘려가며 성능·계산시간 트레이드오프 측정
- [ ] 안전거리 $d \ge d_{s0}$ 를 **명시적 제약**으로 추가 (현재는 $\Delta d \ge -10$ 이 대신하고 있음)
- [ ] `TTC` (inverse time-to-collision) 제약 추가 — 파라미터는 있는데 코드에서 미사용
- [ ] 끼어들기(cut-in) 시나리오: $\Delta d$ 가 순간적으로 크게 음수가 되는 상황
- [ ] 플랜트에 모델 오차·센서 노이즈를 넣어 강인성 확인
- [ ] Model Predictive Control Toolbox 의 `mpc` 객체로 같은 문제를 풀어 직접 구현과 비교
