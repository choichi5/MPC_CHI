<div align="center">

# MPC_CHI

### 모델 예측 제어(MPC)를 밑바닥부터 구현하고, 부숴보고, 증명하기

**논문 재현 프로젝트** · Model Predictive Multi-Objective Vehicular Adaptive Cruise Control

![MATLAB](https://img.shields.io/badge/MATLAB-R2026a-orange)
![Simulink](https://img.shields.io/badge/Simulink-verified-blue)
![Optimization](https://img.shields.io/badge/Optimization%20Toolbox-quadprog-green)
![Tests](https://img.shields.io/badge/verification-3%2F3%20PASS-success)

</div>

---

## TL;DR

MPC 4단계(예측 → 비용 → 제약 → 최적화)를 **툴박스 없이 행렬부터 직접** 짜고,
차량 적응형 순항제어(ACC)에 적용한 뒤, **제약을 껐다 켜고 일부러 망가뜨려** 가며
"MPC가 대체 뭘 해주는 물건인지"를 숫자로 확인한 기록입니다.

| | |
|---|---|
| 🎯 **핵심 질문** | 왜 미분해서 0으로 못 풀고 QP solver가 필요한가? LQR과 뭐가 다른가? |
| 🔬 **검증** | 예측행렬·비용함수·QP해를 자동 검사 (3/3 PASS) |
| 🧪 **실험** | 제약 ON/OFF · 예측행렬 버그 · 급제동 infeasibility |
| ⚡ **실시간성** | QP 1회 **0.48 ms** (제어주기 100 ms 대비 200배 여유) |
| ✅ **교차검증** | 순수 MATLAB 루프 ↔ Simulink 결과 오차 **0.000e+00** |

<div align="center">
<img src="docs/img/fig1_main.png" width="88%">
<br><sub><b>MO-ACC MPC 폐루프 응답</b> — u와 Δu가 한계값에 <b>정확히 붙는다</b>. 최적해가 제약 경계 위에 있다는 뜻.</sub>
</div>

---

## 1. MPC란 무엇인가

> 매 순간 **모델로 미래를 예측**하고,
> **제약을 지키면서 비용을 최소화**하는 미래 입력열을 **최적화로** 구한 뒤,
> **첫 번째 입력만 실행**하고 다음 순간 전부 다시 계산하는 제어기.

### 운전자 비유

| 운전자가 하는 일 | MPC의 구성요소 |
|---|---|
| 앞 도로를 내다본다 | **예측 모델** |
| "차선 이탈·과속은 안 된다" | **제약조건** |
| "빠르고 편하게 가고 싶다" | **비용함수** |
| 조작 계획을 세운다 | **최적화(QP)** |
| 계획대로 끝까지 가지 않고 **다시 본다** | **Receding Horizon** |

마지막 줄이 핵심입니다. 계획을 끝까지 실행하면 개루프지만, 매 순간 다시 세우면 **피드백**이 됩니다.

---

## 2. 왜 쓰는가 / 어디에 쓰는가

### 이럴 때 씁니다

| 상황 | 이유 |
|---|---|
| 🚧 **한계에 자주 부딪힌다** | 토크·조인트각·안전거리를 **수식 안에서** 직접 다룬다 |
| 🔀 **입출력이 여러 개** | MIMO를 행렬 하나로 처리 (SISO 루프 여러 개보다 깔끔) |
| ⚖️ **목표가 여러 개** | 성능 vs 연비 vs 승차감을 **가중치로 명시적 절충** |
| 🔮 **미래를 미리 안다** | 경로·외란 preview로 **선제 대응** (커브 전 미리 감속) |

### 안 써도 됩니다

제약에 거의 안 닿거나, 샘플링이 수십 µs 급이라면 **LQR/PID로 충분**합니다.
제약이 비활성인 구간에서 MPC는 사실상 LQR과 같은 답을 냅니다.

### 실제 적용 영역

`자동차 ACC/차선유지` · `로봇 매니퓰레이터 궤적` · `드론·UAV` · `화학 공정(원조)` · `배터리 충전` · `HVAC` · `보행 로봇 ZMP`

---

## 3. 설계 4단계

```mermaid
flowchart LR
    A["<b>1단계 · 예측</b><br/>미래를 선형식으로<br/>Y = F·xk + Φ·U"]
    B["<b>2단계 · 비용</b><br/>좋음을 2차식으로<br/>J = ½UᵀHU + fᵀU"]
    C["<b>3단계 · 제약</b><br/>안됨을 선형부등식으로<br/>A·U ≤ b"]
    D["<b>4단계 · 최적화</b><br/>QP 풀고 첫 칸만 실행<br/>quadprog → u(k)"]
    A --> B --> C --> D
    D -. "다음 스텝에 다시" .-> A
```

**1~3단계가 전부 '선형·2차'로 떨어지는 것이 MPC의 마법입니다.**
그래서 비선형 최적화가 아니라 **QP**가 되고, QP는 볼록이라 **전역 최적해를 밀리초 안에** 찾습니다.
MPC 설계의 기술이란 결국 *"내 문제를 어떻게 H, f, A, b 로 접어 넣을 것인가"* 입니다.

| 단계 | 수식 | 코드 | 계산 시점 |
|:---:|---|---|:---:|
| **1** | `Y = F·xk + Φ·U + ρ·V` | [`acc_setup.m`](acc_setup.m) | 오프라인 |
| **2** | `H = 2(ΦᵀτΦ + w_Δu)` | [`acc_setup.m`](acc_setup.m) | 오프라인 |
| **3** | `Φ_in·U ≤ b_in` | [`acc_setup.m`](acc_setup.m) | A 고정 / **b 매 스텝** |
| **4** | `quadprog(H,f,A,b,…)` | [`acc_solve.m`](acc_solve.m) | **매 스텝** |

> `F` = **자유 응답** (가만두면 벌어질 미래) · `Φ` = **강제 응답** (내가 바꿀 수 있는 몫)
> MPC는 `F·xk`로 흘러가는 미래를 `Φ·U`로 원하는 방향으로 꺾는 문제입니다.

---

## 4. ★ 이 프로젝트의 핵심 — 다섯 가지 질문

> 공식을 외우는 것보다 이 질문들에 답할 수 있는 게 훨씬 중요합니다.
> **모든 답은 실제 실험 수치로 뒷받침됩니다.**

<table>
<tr><td width="40">❓</td><td><b>Q1. 왜 dJ/dU = 0 으로 풀면 되는가?</b></td></tr>
</table>

`H = 2(ΦᵀτΦ + w_Δu·I)` 가 **양의 정부호**라서 J가 밥그릇 모양(볼록)이기 때문입니다.
볼록 함수는 기울기가 0인 점이 **유일한 전역 최솟값**입니다.

> 🔬 **실측**: H 최소고유값 `2.0007e-03 > 0` → 볼록 확정. 제약 없는 QP 해와 해석해 `-H\f` 의 차이 `4.4e-15`.
> 💡 `R > 0` 은 성능 튜닝용이 아니라 **문제를 잘 정의되게 만드는** 역할도 합니다. R=0이면 역행렬이 없을 수 있습니다.

<table>
<tr><td width="40">❗</td><td><b>Q2. 그런데 왜 제약을 못 다루는가? 왜 QP solver가 필요한가?</b></td></tr>
</table>

**"기울기 = 0"은 최적점이 제약 영역 *내부*에 있을 때만 성립하기 때문입니다.**

```
min (u-3)²  s.t.  u ≤ 1
   → dJ/du=0 이면 u=3 … 제약 위반!
   → 진짜 답은 경계 u=1, 그 점에서 dJ/du = -4 ≠ 0
```

경계에서는 기울기가 0이 아니라 **KKT 조건**을 만족합니다. "구한 뒤 잘라내면(clipping) 되지 않나?" → 안 됩니다:
① 한 입력이 막히면 **나머지 입력도 달리 골라야** 최적 ② **출력 제약은 자를 수 없다** ③ 한계를 **미리 알고 계획**할 수 없다.

> 🔬 **실측**: 메인 시나리오에서 최적 입력이 한계값 `1.500 / -0.600 / ±2.000` 에 **정확히** 붙었습니다.
> → 최적점이 경계 위에 있다는 뜻이고, **미분=0으로는 절대 나올 수 없는 해**입니다.

<table>
<tr><td width="40">⚖️</td><td><b>Q3. LQR과 MPC의 차이는?</b></td></tr>
</table>

| | LQR | MPC |
|---|---|---|
| 예측 구간 | 무한 | 유한 + receding horizon |
| 해 | Riccati → **고정 게인** | 매 스텝 **QP** |
| 계산 | 오프라인 1회 | **온라인, 매 스텝** |
| 제약 | ❌ 직접 못 다룸 | ✅ 명시적 |
| 미래 정보 | 활용 어려움 | ✅ preview |
| 안정성 | 보장 | 종단비용/긴 Np 필요 |

**제약이 없고 Np→∞ 면 MPC = LQR 입니다.** 차이는 **제약에 닿는 순간** 갈립니다.
LQR은 잘라내는 것밖에 못 하지만, MPC는 한계를 알고 **그것을 감안해 계획**합니다.

> 🔬 **실측**: 제약을 끄면 RMS 성능은 거의 같은데(2.449 → 2.411) **Δu가 한계의 7.5배**(14.9)까지 튑니다.
> → MPC의 값어치는 성능이 아니라 **지킬 것을 지키는 능력**에 있습니다.

<table>
<tr><td width="40">🔁</td><td><b>Q4. 왜 첫 번째 입력만 쓰고 나머지는 버리는가?</b></td></tr>
</table>

모델은 완벽하지 않고 외란도 있습니다. 계획을 끝까지 실행하면 **개루프**가 되어 오차가 누적됩니다.
매 스텝 새 측정값으로 다시 풀어야 **폐루프(피드백)** 가 됩니다.

> ⚠️ **그런데 이게 함정이기도 합니다.** 예측행렬 `F`를 일부러 틀리게 만들어도(오차 1.380)
> 폐루프는 **발산하지 않고 멀쩡히 돌았습니다.** 피드백이 가려주기 때문입니다.
> **MPC는 틀린 모델을 조용히 삼킵니다.** 그래서 [`acc_verify.m`](acc_verify.m) 같은 단계별 수치 검증이 필수입니다.

<table>
<tr><td width="40">💥</td><td><b>Q5. 제약 때문에 해가 없으면(infeasible) 어떻게 되는가?</b></td></tr>
</table>

**제어기가 멈춥니다.** 그리고 그건 성능 문제가 아니라 **안전 문제**입니다.

> 🔬 **실측 (급제동 −3 m/s²)**
> | | Hard constraint | Soft constraint |
> |---|---|---|
> | QP 실패 | **248 / 301 스텝** | **0** |
> | 최소 차간거리 | **−0.89 m → 💥 추돌** | **35.74 m** ✅ |
> | 최대 감속 | −0.60 (제동 중단) | **−1.50** (풀 브레이크) |

상대속도가 제약 하한을 이미 넘어버리면 **어떤 U로도 제약을 만족할 수 없어** QP가 해를 못 냅니다.
해법은 논문의 **constraint softening** — slack 변수 ε 하나로 *"안전은 절대, 승차감은 되도록"* 을 수식화합니다.

$$y_{min} - \varepsilon V \le y \le y_{max} + \varepsilon V, \qquad J' = J + \rho\,\varepsilon^2$$

입력 제약(물리 한계)은 **hard**, 출력 제약(성능·승차감)은 **soft**로 두는 것이 요령입니다.

---

## 5. 코드 아키텍처

```mermaid
flowchart TD
    subgraph OFF ["⚙️ 오프라인 (한 번만)"]
        P["<b>acc_params.m</b><br/>설계 상수 · 실험 스위치"]
        S["<b>acc_setup.m</b><br/>1~3단계 설계<br/>F Φ Rho / H VV1 VV2 / 제약"]
        P --> S
    end

    subgraph ON ["⚡ 실시간 (매 스텝)"]
        SOL["<b>acc_solve.m</b><br/>4단계 QP 1스텝<br/>f·b 갱신 → quadprog → Δu"]
    end

    subgraph RUNNER ["🔄 실행 경로 (둘 다 같은 결과)"]
        SIM["<b>acc_simulate.m</b><br/>순수 MATLAB 루프"]
        SL["<b>acc_qp_simulink.m</b><br/>↓<br/><b>acc_mpc_model.slx</b>"]
    end

    subgraph OUT ["📊 진입점"]
        V["<b>acc_verify.m</b><br/>3가지 자동 검증"]
        R["<b>acc_run.m</b><br/>메인 시뮬레이션"]
        E["<b>acc_experiments.m</b><br/>실험 1~3"]
        RS["<b>run_acc_simulink.m</b><br/>교차검증"]
    end

    S --> SOL
    SOL --> SIM
    SOL --> SL
    SC["<b>acc_scenario.m</b><br/>선행차 프로파일"] --> SIM
    SIM --> R & E
    SL --> RS
    S -.대조.-> V
    T["<b>acc_transcript_video.m</b><br/>영상 화면 그대로 (학습용)"] -.대조.-> V

    style SOL fill:#fff3cd,stroke:#d39e00,stroke-width:2px
    style S fill:#d1ecf1,stroke:#0c5460,stroke-width:2px
    style T fill:#f8d7da,stroke:#721c24
```

### 설계 원칙 3가지

| 원칙 | 구현 |
|---|---|
| **QP를 푸는 곳은 단 하나** | `acc_solve.m` 하나만 quadprog를 호출. MATLAB 루프와 Simulink가 같은 함수를 쓰므로 **두 결과가 어긋날 수 없다** (실측 오차 0) |
| **오프라인/실시간을 분리** | `H`·`A`는 오프라인 고정, `f`·`b`만 매 스텝 갱신 → 100 ms 주기로 돌아가는 이유 |
| **원본은 훼손하지 않는다** | `acc_transcript_video.m` 은 강의 화면 그대로(버그 포함) 보존하고, `acc_verify.m` 이 리팩토링 버전과 **매번 대조** |

---

## 6. 실험 결과

### 실험 1·2 — 제약의 효과 / 예측행렬 버그

<div align="center"><img src="docs/img/fig2_experiments.png" width="85%"></div>

| 지표 | 제약 ON | 제약 OFF |
|---|---|---|
| max \|u\| | **1.500** ✅ | 1.674 ❌ |
| max \|Δu\| | **2.000** ✅ | **14.903** ❌ (한계의 7.5배) |
| 한계 위반 | 0 스텝 | u 4스텝, Δu 14스텝 |

### 실험 3 — 제동 상황의 제약과 constraint softening

<div align="center"><img src="docs/img/fig3_braking.png" width="85%"></div>

**(a) 논문 파라미터가 옳았습니다.** 영상 코드의 `umin=-0.6, umax=1.5` 는 논문 Table I(`-1.5, 0.6`)과 뒤바뀌어 있습니다.
선행차가 −1.5 m/s²로 감속하는 것만으로 영상 값은 **QP가 35스텝 실패**(논문 값은 0회). 물리적으로도 브레이크가 액셀보다 강해야 정상입니다.

**(b) Soft constraint가 추돌을 막았습니다.** (위 Q5 표 참조)

### Simulink 교차검증

<div align="center"><img src="docs/img/fig4_simulink.png" width="80%"></div>

```
max |dd diff| = 0.000e+00 m      ← 순수 MATLAB 루프와 비트 단위로 일치
max |af diff| = 0.000e+00 m/s^2
max |u  diff| = 0.000e+00 m/s^2
```

---

## 7. 실행 방법

**요구사항**: MATLAB R2026a+ · Optimization Toolbox · Simulink · Control System Toolbox

```bash
git clone https://github.com/choichi5/MPC_CHI.git
```

| 순서 | 명령 | 소요 |
|:--:|---|:--:|
| 1️⃣ | `matlab -batch "acc_verify"` — **설계가 맞는지 먼저 검사** | ~10 s |
| 2️⃣ | `matlab -batch "acc_run"` — 메인 시뮬레이션 + 그림 | ~15 s |
| 3️⃣ | `matlab -batch "acc_experiments"` — 실험 1~3 | ~60 s |
| 4️⃣ | `matlab -batch "run_acc_simulink"` — Simulink 생성·실행·교차검증 | ~40 s |

### 실험해보기

```matlab
S = acc_setup('umin',-1.5,'umax',0.6);      % 논문 파라미터로
S = acc_setup('useSoft',true,'rhoEps',1e3); % 제약 완화 켜기
S = acc_setup('p',20);                      % 예측 구간 2배
S = acc_setup('useIneq',false);             % 제약 끄기 (= dJ/dU=0 해)
S = acc_setup('fixFexp',false);             % 영상의 예측행렬 버그 재현
```

모든 스위치는 [`acc_params.m`](acc_params.m) 한 파일에 주석과 함께 정리되어 있습니다.

---

## 8. 파일 구조

```
MPC_CHI/
├── acc_params.m              ⚙️  설계 상수 + 실험 스위치 (여기부터 읽으세요)
├── acc_setup.m               📐  1~3단계 : 예측·비용·제약 행렬 생성
├── acc_solve.m               ⚡  4단계 : QP 1스텝 (quadprog를 부르는 유일한 곳)
├── acc_simulate.m            🔄  폐루프 시뮬레이터
├── acc_scenario.m            🚗  선행차 주행 시나리오
├── acc_axes.m                🎨  플롯 헬퍼
│
├── acc_verify.m              ✅  자동 검증 3종
├── acc_run.m                 ▶️  메인 시뮬레이션
├── acc_experiments.m         🧪  비교 실험 1~3
│
├── acc_qp_simulink.m         🔌  Simulink extrinsic 래퍼
├── build_acc_simulink.m      🏗️  Simulink 모델을 코드로 생성
├── run_acc_simulink.m        ▶️  모델 실행 + 교차검증
├── acc_mpc_model.slx         📦  생성된 모델
│
├── acc_transcript_video.m    📼  강의 화면 그대로의 전사본 (버그 포함, 대조용)
│
└── docs/
    ├── MPC_개념정리.md        📚  이론 정리 + 코드 전사 해설 + 결과 분석 (전문)
    └── img/                  🖼️
```

> 📚 **이론·수식·코드 한 줄씩의 상세 해설**은 [docs/MPC_개념정리.md](docs/MPC_개념정리.md) 에 있습니다.
> 예측행렬 유도, 비용함수 전개, 제약 변환, 영상 코드 전사(부록 A~F), 실험 분석까지 전부 담겨 있습니다.

---

## 9. 참고자료

- 📄 S. Li, K. Li, R. Rajamani, J. Wang, **"Model Predictive Multi-Objective Vehicular Adaptive Cruise Control,"** *IEEE Trans. Control Systems Technology*, vol. 19, no. 3, pp. 556–566, 2011.
- 🎥 [Model Predictive Control (MPC) 개념 복습 및 Matlab 코드 구현](https://www.youtube.com/watch?v=BGt7I8_hoW8) — 논문 스터디: ACC Car-following
- 📘 L. Wang, *Model Predictive Control System Design and Implementation Using MATLAB*, Springer, 2009. (F, Φ 표기의 출처)

---

<div align="center">
<sub>광운대학교 로봇학부 · 제어 스터디 기록</sub>
</div>
