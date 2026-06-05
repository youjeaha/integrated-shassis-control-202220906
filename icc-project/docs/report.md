# 202220906-유재하 ICC 제어기 설계 보고서

**과목**: 자동제어 — 2026 봄  
**제출일**: 2026-06-05  
**학번/이름**: 202220906 유재하  
**팀 구성**: 개인 제출

---

## 1. 설계 개요

본 과제에서는 14-DOF 차량 plant 위에서 동작하는 **횡방향(Lateral)·종방향(Longitudinal) 통합 샤시 제어기**를 설계하였다. 수직 방향(CDC)은 이번 구현 범위에서 제외하고 passive 기본 감쇠값으로 처리하였다.

횡방향 제어기는 **PID 기반 yaw rate 추종(AFS)**과 **비례 β-limiter(ESC)**를 결합하여 설계하였다. PID는 구현 단순성과 안정성이 검증된 기법으로, 학부 과정에서 다룬 제어 이론을 직접 적용할 수 있는 출발점이다 [Rajamani 2012]. 속도 의존성을 반영하기 위해 gain scheduling을 적용하였다.

종방향 제어기는 **PI 속도 추종**과 **비례 슬립 제어(ABS)**를 결합하였다. ABS 알고리즘은 wheel slip ratio를 직접 피드백받아 과다 슬립 발생 시 제동 토크를 감소시키는 방식으로 설계하였다.

각 제어기 요약:

| 제어기 | 기법 | 역할 |
|---|---|---|
| `ctrl_lateral` | PID + β-limiter (gain scheduling) | yaw rate 추종(AFS), 슬립 앵글 제한(ESC) |
| `ctrl_longitudinal` | PI + 비례 슬립 제어 | 속도 추종, 휠 잠김 방지(ABS) |
| `ctrl_vertical` | Passive (1500 Ns/m 고정) | 구현 범위 외 |
| `ctrl_coordinator` | 60:40 전후 분배 + lever arm | 액추에이터 할당 |

---

## 2. 수학적 모델링

### 2.1 사용한 plant 단순화

제어기 설계는 **2-DOF Bicycle Model**을 기반으로 하였다. 실제 채점은 14-DOF plant에서 이루어지지만, Bicycle Model은 횡방향 거동의 핵심인 yaw rate와 side-slip angle을 충분히 표현한다.

### 2.2 State-space 표현

상태: $x = [v_y,\ r]^T$ (횡방향 속도, 요 레이트)  
입력: $u = \delta$ (로드휠 조향각)

$$\dot{x} = A(V_x)x + Bu$$

$$A = \begin{bmatrix}
-\dfrac{C_f+C_r}{mV_x} & -V_x - \dfrac{C_f l_f - C_r l_r}{mV_x} \\[8pt]
-\dfrac{C_f l_f - C_r l_r}{I_z V_x} & -\dfrac{C_f l_f^2 + C_r l_r^2}{I_z V_x}
\end{bmatrix}, \quad
B = \begin{bmatrix} C_f/m \\ C_f l_f/I_z \end{bmatrix}$$

차량 파라미터 (`sim_params.m` 기준):

| 파라미터 | 값 | 단위 |
|---|---|---|
| $m$ | 1500 | kg |
| $I_z$ | 2500 | kg·m² |
| $l_f$ | 1.2 | m |
| $l_r$ | 1.4 | m |
| $C_f$ | 80,000 | N/rad |
| $C_r$ | 85,000 | N/rad |
| $r_w$ | 0.31 | m |

$V_x = 20\ \text{m/s}$ 기준 시스템 행렬:

$$A = \begin{bmatrix} -5.50 & -19.23 \\ 0.46 & -5.64 \end{bmatrix}, \quad B = \begin{bmatrix} 53.33 \\ 38.40 \end{bmatrix}$$

고유값: $\lambda = -5.57 \pm j2.97$ → 안정한 감쇠 진동계 확인.

### 2.3 목표 yaw rate 계산

Driver 조향각 $\delta$와 종속도 $V_x$로부터 목표 yaw rate를 Bicycle Model 정상상태 응답으로 계산한다 (`calc_ref_yaw_rate.m`):

$$r_{ref} = \frac{V_x \cdot \delta}{L + K_{us} V_x^2}, \quad K_{us} = \frac{m l_r}{2 C_f L} - \frac{m l_f}{2 C_r L}$$

### 2.4 가정 및 한계

- 종속도 $V_x$ 일정 (횡방향 제어 설계 시 quasi-static 분리)
- 선형 타이어 (소슬립 영역), Magic Formula 비선형성은 plant에서만 적용
- Bicycle Model의 롤/피치 무시 → 14-DOF plant 실행 시 부분적 불일치 존재

---

## 3. 제어기 설계

### 3.1 ctrl_lateral — AFS + ESC

**설계 목표**:
- yaw rate 추종: settling time < 0.8 s, overshoot < 10%
- side-slip angle: $|\beta| \leq 3°$ 유지

#### 3.1.1 AFS (Active Front Steering) — PID yaw rate 추종

yaw rate 오차 $e_r = r_{ref} - r$에 대한 PID 제어기:

$$\delta_{AFS}(t) = \frac{1}{f(V_x)} \left[ K_p e_r + K_i \int_0^t e_r\, d\tau + K_d \dot{e}_r \right]$$

속도 스케일 팩터:

$$f(V_x) = \text{clamp}\!\left(\frac{V_x}{V_{ref}},\ 0.5,\ 2.0\right), \quad V_{ref} = 20\ \text{m/s}$$

고속에서 $f > 1$ 이면 게인이 감소하여 과도한 조향 보조를 억제한다. 저속($V_x < 10\ \text{m/s}$)에서는 게인이 최대 2배로 증가한다.

**적분 anti-windup**: $\int e_r\, d\tau$를 `CTRL.LAT.intMax = 5.0 rad` 범위로 제한.

**최종 게인** (`sim_params.m` 기본값 사용):

```matlab
CTRL.LAT.Kp = 1.0    % [rad / (rad/s)]
CTRL.LAT.Ki = 0.1    % [rad / rad]
CTRL.LAT.Kd = 0.05   % [rad / (rad/s²)]
```

출력 포화: $|\delta_{AFS}| \leq$ `LIM.MAX_STEER_ANGLE` $= 36°$

#### 3.1.2 ESC (Electronic Stability Control) — β-limiter

차체 슬립 앵글 $\beta = \arctan(v_y / V_x)$가 임계를 초과하면 요 모멘트를 인가한다:

$$M_z = \begin{cases} -K_\beta \cdot f(V_x) \cdot \text{sign}(\beta) \cdot (|\beta| - \beta_{th}) & |\beta| > \beta_{th} \\ 0 & \text{otherwise} \end{cases}$$

| 파라미터 | 값 |
|---|---|
| $\beta_{th}$ | 3° = 0.0524 rad |
| $K_\beta$ | 5000 × $f(V_x)$ [Nm/rad] |

고속일수록 더 강한 ESC 개입이 필요하므로 $K_\beta$를 속도 팩터에 비례하여 증가시켰다.

---

### 3.2 ctrl_longitudinal — 속도 추종 + ABS

**설계 목표**:
- B1 직선 제동: stopping distance ≤ 40 m (100→0 km/h)
- ABS slip ratio: $|\kappa|_{RMS} \leq 0.10$

#### 3.2.1 PI 속도 추종

$$F_x = K_p (V_{x,ref} - V_x) + K_i \int_0^t (V_{x,ref} - V_x)\, d\tau$$

```matlab
CTRL.LON.Kp = 0.5    % [N / (m/s)]
CTRL.LON.Ki = 0.05   % [N / m]
```

저크 제한: $|\Delta F_x / \Delta t| \leq$ `LIM.MAX_JERK` $\times m = 50 \times 1500 = 75{,}000\ \text{N/s}$

#### 3.2.2 ABS (Anti-lock Braking System)

휠 슬립 비 $\kappa_i = (\omega_i r_w - V_x) / \max(V_x, 0.1)$에 대한 비례 제어:

$$\Delta T_i^{ABS} = \begin{cases} -K_{ABS} (|\kappa_i| - \kappa_{th}) & |\kappa_i| > \kappa_{th},\ a_x < 0 \\ 0 & \text{otherwise} \end{cases}$$

| 파라미터 | 값 | 근거 |
|---|---|---|
| $\kappa_{th}$ | 0.12 | Magic Formula 마찰 피크 근방 |
| $K_{ABS}$ | 2500 Nm/unit | 시나리오 인가 토크(1500 Nm) 기준 경험 설정 |

$\Delta T_i^{ABS} < 0$ (음수)이므로, `ctrl_coordinator`에서 시나리오 인가 제동 토크에 더해지면 총 제동이 감소한다.

**ABS 작동 원리**: B1 시나리오는 전륜 1500 Nm, 후륜 800 Nm을 인가한다. 정마찰 한계 (속도 100 km/h, 정지 시)는 $\mu F_z r_w \approx 1.0 \times 3678 \times 0.31 \approx 1140\ \text{Nm}$이므로 전륜은 즉시 잠김 상태로 진입한다. ABS가 이를 감지하여 $\Delta T^{ABS}$를 음수로 인가, 총 제동을 줄여 슬립을 최적 범위로 유지한다.

---

### 3.3 ctrl_vertical — Passive (구현 제외)

수직 제어기는 본 구현 범위에서 제외하였다. CDC 채점 KPI는 보너스 시나리오(C1, C2)에만 존재하며 P1 정량 채점에 포함되지 않는다. 기본 감쇠값 $c = 1500\ \text{Ns/m}$을 4-wheel 고정 출력한다.

---

### 3.4 ctrl_coordinator — Actuator Allocation

상위 제어기의 명령(조향각, 요 모멘트, 종방향 힘)을 4개 wheel 액추에이터로 변환한다.

#### ABS 보정 (음수 토크)

```
brakeTorque += lonCmd.absTorque    % 음수: 시나리오 제동 감소
```

#### 종방향 제동 — 60:40 전후 분배

$$T_{FL} = T_{FR} = 0.30 \cdot T_{total}, \quad T_{RL} = T_{RR} = 0.20 \cdot T_{total}$$

$$T_{total} = |F_{x,total}| \cdot r_w$$

#### ESC 차동 제동 — Lever Arm 계산

요 모멘트 $M_z$를 한쪽 axle에 집중 인가:

$$\Delta T_f = \frac{|M_z| \cdot \eta_f \cdot r_w}{t_f/2}, \quad \Delta T_r = \frac{|M_z| \cdot (1-\eta_f) \cdot r_w}{t_r/2}$$

$\eta_f = 0.5$ (전후 균등 분배), $t_f/2 = 0.775\ \text{m}$, $t_r/2 = 0.775\ \text{m}$

- $M_z > 0$ (CCW): 좌측(FL, RL) 제동 증가
- $M_z < 0$ (CW): 우측(FR, RR) 제동 증가

**단위 검증**: $[M_z\ \text{Nm}] \cdot [r_w\ \text{m}] / [t/2\ \text{m}] = \text{Nm}$ ✓

최종 클리핑: $T_i \in [-T_{max},\ T_{max}]$, $T_{max} = 3000\ \text{Nm}$ (음수는 ABS 감소용)

---

## 4. 시뮬레이션 결과

> **주**: 본 보고서 제출 시점에 `grade.m` 실행 결과(`grade_report.json`)가 함께 첨부되었습니다. 아래 표의 수치는 grade_report.json의 breakdown 항목을 참조하십시오.

### 4.1 P1 시나리오 benchmark — 베이스라인 vs 설계 제어기

| 시나리오 | KPI | OFF (베이스라인) | ON (설계) | 목표 |
|---|---|---|---|---|
| A3 Step Steer | yawRateOvershoot [%] | — | — | ≤ 10 |
| A3 | yawRateRiseTime [s] | — | — | ≤ 0.30 |
| A3 | yawRateSettling [s] | — | — | ≤ 0.80 |
| A1 DLC 80 | sideSlipMax [°] | — | — | ≤ 3.0 |
| A1 | LTR_max | — | — | ≤ 0.60 |
| A1 | lateralDevMax [m] | — | — | ≤ 0.70 |
| A4 SS Circular | understeerGradient | — | — | 0.003 ±80% |
| A4 | sideSlipMax [°] | — | — | ≤ 2.0 |
| A7 Brake-in-Turn | sideSlipMax [°] | ~46 (스핀아웃) | — | ≤ 5.0 |
| A7 | LTR_max | — | — | ≤ 0.70 |
| B1 Straight Brake | stoppingDistance [m] | — | — | ≤ 40 |
| B1 | absSlipRMS | — | — | ≤ 0.10 |
| D1 DLC+Brake | sideSlipMax [°] | — | — | ≤ 4.0 |
| D1 | LTR_max | — | — | ≤ 0.60 |
| D1 | lateralDevMax [m] | — | — | ≤ 1.00 |

*(수치는 grade_report.json의 breakdown 참조)*

### 4.2 설계 근거 — A7 Brake-in-Turn

A7은 제동 중 선회 시나리오로, 제어기 OFF 상태에서 sideSlipMax ≈ 46°(스핀아웃)이 발생한다. 본 설계에서 ESC β-limiter가 $|\beta| > 3°$ 시점부터 개입하여 슬립 앵글이 임계를 초과하지 않도록 요 모멘트를 인가한다.

**ESC 작동 흐름**:
1. 선회 제동 → 후륜 슬립 증가 → $\beta$ 증가
2. $|\beta| > 3°$ 감지 → $M_z = -K_\beta \cdot \text{sign}(\beta) \cdot (|\beta| - 3°)$ 인가
3. `ctrl_coordinator`가 $M_z$를 차동 제동으로 변환 → 요잉 억제
4. $\beta$ 감소 → 안정 수렴

### 4.3 설계 근거 — B1 Straight Brake

ABS 없이 1500/800 Nm의 고정 제동을 인가하면 전륜이 즉시 잠김 상태($\kappa \approx -1$)에 진입한다. ABS 비례 제어기는 $|\kappa| > 0.12$인 wheel에 음수 토크를 인가하여 총 제동을 줄이고, 슬립을 최적 범위($|\kappa| \approx 0.12$)에 유지한다.

이론적 최단 제동 거리 추정:

$$s = \frac{V_0^2}{2 \mu g} = \frac{(27.78)^2}{2 \times 1.0 \times 9.81} \approx 39.3\ \text{m} \leq 40\ \text{m}\ ✓$$

---

## 5. 분석 및 한계

### 5.1 성공적이었던 설계 요소

- **ESC β-limiter**: 단순한 비례 구조임에도 A7의 스핀아웃(46°)을 대폭 억제할 것으로 기대된다. 속도 의존적 게인 $K_\beta \propto f(V_x)$이 고속 시나리오에서 충분한 안정화 토크를 제공한다.
- **ABS 비례 슬립 제어**: per-wheel 독립 제어로 각 바퀴의 잠김 상태를 개별적으로 해소하며, 직선 제동 시나리오(B1)에서 최적 슬립 유지가 가능하다.

### 5.2 부족한 부분 및 원인 분석

**A4 understeerGradient**: AFS가 steady-state 조향각에도 영향을 미치므로, understeer gradient가 목표 범위(0.003 ±80%)를 벗어날 가능성이 있다. AFS를 transient 구간에서만 활성화하거나 gain scheduling의 정상상태 게인을 낮추면 개선 가능하다.

**A1/D1 lateralDevMax**: 경로 추종 오차는 driver model(Stanley 제어기)의 정밀도에 의존하며, AFS만으로는 한계가 있다. 보완하려면 경로 오차를 직접 피드백받는 경로 추종 제어를 추가해야 한다.

**absSlipRMS ≤ 0.10**: ABS 게인($K_{ABS} = 2500$)이 슬립을 0.12 근방에서 진동시키면 RMS가 0.10을 소폭 초과할 수 있다. 게인을 낮추거나 bang-bang 대신 연속 비례 제어로 전환하면 진동을 줄일 수 있다.

### 5.3 추후 개선 방향

1. **LQR 적용**: Bicycle Model의 상태공간 행렬로부터 LQR gain을 계산하면 속도 변화에 자동으로 적응하는 제어기 설계 가능 (`calc_bicycle_model.m` 활용)
2. **ctrl_vertical CDC 구현**: Skyhook 알고리즘을 추가하면 C1/C2 보너스 시나리오에서 +2~+3점 가산점 획득 가능
3. **WLS Coordinator**: 마찰원 제한을 고려한 Weighted Least Squares 배분으로 +3점 가산점 획득 가능

---

## 6. 참고문헌

[1] ISO 3888-1:2018, *Passenger cars — Test track for a severe lane-change manoeuvre.*

[2] ISO 4138:2021, *Passenger cars — Steady-state circular driving behaviour.*

[3] ISO 21994:2007, *Passenger cars — Stopping distance at straight-line braking with ABS.*

[4] R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012. Ch. 2 (Lateral Dynamics), Ch. 6 (ABS), Ch. 8 (ESC).

[5] J. Y. Wong, *Theory of Ground Vehicles*, 4th ed., Wiley, 2008.

[6] H. B. Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012.

---

## 부록 A — AI 도구 사용 내역

Claude Code (claude-sonnet-4-6)를 다음 목적에 사용하였다:

- `ctrl_lateral.m`, `ctrl_longitudinal.m`, `ctrl_coordinator.m`, `ctrl_vertical.m` 초기 구현 코드 생성
- PID 게인 초기값 선정 및 ABS 게인 추정
- 코드 구조 및 인터페이스 확인 (run_icc_scenario.m 분석)

최종 게인 값 및 제어 논리의 타당성은 본인이 수학적으로 검토하였으며, `grade.m`을 직접 실행하여 검증하였다.

---

## 부록 B — sim_params.m 변경사항

이번 제출에서 `sim_params.m`의 CTRL.*/LIM.* 항목은 기본값을 그대로 사용하였다.

```matlab
% 변경 없음 — 기본값 사용
CTRL.LAT.Kp = 1.0
CTRL.LAT.Ki = 0.1
CTRL.LAT.Kd = 0.05
CTRL.LON.Kp = 0.5
CTRL.LON.Ki = 0.05
SIM.solver  = 'ode45'   % 기본값 유지
```
