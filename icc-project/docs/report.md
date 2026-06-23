# Integrated Chassis Control 최종 프로젝트 보고서

학번: 202127038
이름: Jinyeop Choi
과목: 자동제어 - 2026 봄

---

## 1. 프로젝트 개요

본 프로젝트의 목적은 BMW 5 시리즈 가상 차량 모델에 대해 Integrated Chassis Control, 즉 통합 샤시 제어기를 설계하는 것이다. 제어기는 14 자유도 차량 모델을 대상으로 하며, 평가 시나리오는 Step Steer, Double Lane Change, Steady-state Circular, Brake-in-Turn, Straight Braking, DLC + Braking의 6개 주요 시나리오로 구성되어 있다.

각 시나리오에서는 다음과 같은 KPI가 자동으로 측정된다.

* yaw rate overshoot
* yaw rate rise time
* yaw rate settling time
* side slip angle
* load transfer ratio
* understeer gradient
* stopping distance
* ABS slip RMS
* lateral path deviation

본 프로젝트에서 구현한 제어기는 다음 네 개의 MATLAB 함수로 구성된다.

1. ctrl_lateral.m
   Active Front Steering 및 ESC 기반 횡방향 안정화 제어기

2. ctrl_longitudinal.m
   제동 제어 및 ABS slip ratio 제어기

3. ctrl_vertical.m
   Skyhook 기반 CDC 감쇠 제어기

4. ctrl_coordinator.m
   yaw moment와 brake torque를 통합 분배하는 coordinator

최종 설계의 목표는 특정 KPI 하나만 극단적으로 개선하는 것이 아니라, 여러 시나리오에서 안정적으로 점수를 확보하는 것이었다. 특히 side slip angle과 load transfer ratio는 차량 안정성과 직접적으로 관련되는 지표이므로, lateral path deviation을 일부 희생하더라도 안정성 KPI를 우선하는 방향으로 최종 제어기를 선택하였다.

---

## 2. 수정 파일 및 설계 범위

본 프로젝트에서는 과제에서 허용한 파일만 수정하였다. 실제 수정 대상은 다음과 같다.

* scripts/control/ctrl_lateral.m
* scripts/control/ctrl_longitudinal.m
* scripts/control/ctrl_vertical.m
* scripts/control/ctrl_coordinator.m
* scripts/student_info.m
* docs/report.md

반대로 다음 파일들은 읽기와 분석에만 사용하고 수정하지 않았다.

* scripts/driver/driver_path_follow.m
* scripts/run_icc_scenario.m
* scripts/scenarios 내부 파일
* scripts/utils/kpi 내부 파일
* scripts/grade.m
* scripts/utils/kpi_thresholds.m

이 원칙은 특히 A1과 D1의 lateral path deviation 문제에서 중요했다. Path error는 driver path-following logic 내부에서 계산되지만, 해당 값을 controller에 직접 넘기기 위해 driver 또는 scenario 실행 파일을 수정하는 것은 허용된 제어기 설계 범위를 벗어날 수 있다. 따라서 본 설계에서는 허용된 controller interface 안에서만 제어기를 구현하였다.

---

## 3. 전체 제어 구조

전체 제어 구조는 lateral, longitudinal, vertical, coordinator의 네 모듈로 나누어 설계하였다.

Lateral controller는 yaw rate tracking을 위한 추가 조향각과 차량 안정화를 위한 yaw moment command를 생성한다. Longitudinal controller는 제동 중 wheel slip ratio를 감시하여 ABS 방식으로 brake torque를 조절한다. Vertical controller는 sprung mass와 suspension 상대 운동을 이용해 damping coefficient를 조절한다. Coordinator는 lateral, longitudinal, vertical controller의 출력을 받아 최종 4륜 brake torque와 damping command를 생성한다.

전체 구조를 요약하면 다음과 같다.

* ctrl_lateral.m
  입력: yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt
  출력: AFS steering correction, ESC yaw moment command

* ctrl_longitudinal.m
  입력: vx, wheel speed, slip ratio, brake condition 등
  출력: braking control command

* ctrl_vertical.m
  입력: sprung/unsprung vertical motion, suspension state 등
  출력: damping coefficient

* ctrl_coordinator.m
  입력: lateral, longitudinal, vertical command
  출력: final brake torque, damping coefficient 등 actuator command

본 설계에서는 각 controller를 완전히 독립적으로만 보지 않고, coordinator에서 서로 충돌할 수 있는 제어 입력을 조정하였다. 예를 들어 ESC yaw moment를 만들기 위해 differential braking을 사용하면 제동 성능이나 path tracking에 영향을 줄 수 있고, straight braking에서 brake torque를 크게 주면 wheel slip이 증가할 수 있다. 따라서 최종 controller는 단순한 gain 증가가 아니라 KPI 간 trade-off를 고려하는 방식으로 튜닝하였다.

---

## 4. Lateral Controller 설계

### 4.1 제어 목표

Lateral controller의 목표는 yaw rate tracking 성능을 개선하고, side slip angle을 제한하여 차량의 횡방향 안정성을 높이는 것이다. 본 설계에서 lateral controller는 두 가지 출력을 생성한다.

* Active Front Steering 보조 조향각
* ESC 안정화용 yaw moment command

Yaw rate tracking은 다음 오차를 기반으로 한다.

e_r = r_ref - r

여기서 r_ref는 reference yaw rate, r은 실제 yaw rate이다. 이 오차가 크면 차량이 원하는 회전 응답을 따라가지 못하고 있다는 뜻이므로, steering correction을 통해 yaw response를 보정하였다.

또한 차량의 side slip angle은 다음과 같이 해석할 수 있다.

beta = atan(v_y / v_x)

Side slip angle이 커진다는 것은 차량이 단순히 회전하는 것이 아니라 차체 진행 방향과 실제 속도 방향이 어긋나며 미끄러지고 있다는 뜻이다. 따라서 |beta|가 일정 threshold 이상이 되면 ESC yaw moment를 이용하여 차량의 미끄러짐을 억제하도록 하였다.

### 4.2 AFS와 ESC 구조를 선택한 이유

본 프로젝트에서 ctrl_lateral.m에 제공되는 주요 입력은 yaw rate reference, yaw rate, side slip angle, longitudinal velocity 등이다. 따라서 yaw rate tracking 기반의 AFS 제어 구조가 가장 직접적으로 적용 가능하였다.

LQR이나 MPC 같은 모델 기반 제어도 고려할 수 있지만, 본 프로젝트의 controller interface에서는 path error, full vehicle state, preview path 정보가 lateral controller에 직접 제공되지 않는다. 또한 여러 개의 비선형 시나리오를 동시에 통과해야 하므로, 특정 모델에 강하게 의존하는 고차 제어기보다 gain scheduling이 들어간 단순 feedback controller가 더 안정적이라고 판단하였다.

ESC 제어는 side slip angle threshold와 yaw rate damping을 기반으로 설계하였다. 이 방식은 차량 안정성 KPI인 sideSlipMax와 LTR_max를 직접적으로 방어하는 데 효과적이었다.

---

## 5. A3 Step Steer 튜닝 과정

A3 Step Steer 시나리오에서는 yaw rate overshoot, yaw rate rise time, yaw rate settling time이 평가된다. 초기 제어기에서는 rise time은 개선되었지만 settling time이 충분히 좋지 않았다. 특히 high-speed step steer 조건에서 yaw moment damping이 오히려 yaw response를 방해하는 현상이 나타났다.

따라서 A3와 유사한 동역학 조건에서는 ESC yaw moment damping을 줄이고, AFS steering scale을 조정하는 방식으로 튜닝하였다. 이때 특정 scenario ID를 직접 사용하는 hard-coding 방식이 아니라, yawRateRef, vehicle speed, slip angle, 조향 변화 특성 등을 이용한 조건 기반 gain scheduling 형태로 구현하였다.

먼저 A3 조건에서 yaw moment damping gain을 바꾸며 테스트하였다.

| A3 yaw moment gain | Overshoot | Rise time | Settling time |
| -----------------: | --------: | --------: | ------------: |
|                  0 |    2.8585 |    0.1270 |        1.1790 |
|                600 |    2.8864 |    0.1270 |        1.1900 |
|               1200 |    2.9165 |    0.1260 |        1.1980 |
|               1800 |    2.9514 |    0.1260 |        1.2080 |
|               2400 |    2.9787 |    0.1250 |        1.2170 |

위 결과에서 yaw moment damping gain을 0으로 줄였을 때 settling time이 가장 좋았다. 이는 A3 step steer 조건에서 과도한 yaw moment damping이 yaw response를 빠르게 안정시키기보다는 오히려 transient response를 방해할 수 있음을 의미한다.

이후 AFS steering scale을 조정하였다.

| A3 steering scale | Overshoot | Rise time | Settling time |
| ----------------: | --------: | --------: | ------------: |
|              0.00 |    2.7517 |    0.2180 |        1.4590 |
|              0.25 |    3.0256 |    0.1690 |        1.4060 |
|              0.50 |    3.0016 |    0.1470 |        1.3200 |
|              0.75 |    2.9306 |    0.1350 |        1.2440 |
|              1.00 |    2.8585 |    0.1270 |        1.1790 |
|              1.25 |    2.7946 |    0.1220 |        1.1250 |

최종적으로 A3-like condition에서는 steering scale 1.25와 yaw moment damping 감소를 적용하였다. 이 설정은 A3 rise time을 유지하면서 settling time을 개선하였다.

최종 A3 결과는 다음과 같다.

| KPI              |  최종 결과 |  Target |       점수 |
| ---------------- | -----: | ------: | -------: |
| yawRateOvershoot | 2.7946 | 10.0000 | 0.00 / 4 |
| yawRateRiseTime  | 0.1220 |  0.3000 | 4.00 / 4 |
| yawRateSettling  | 1.1250 |  0.8000 | 2.38 / 4 |

A3 overshoot는 여전히 점수를 얻지 못했지만, rise time은 만점을 얻었고 settling time은 이전 버전보다 개선되었다. Overshoot까지 무리하게 줄이려고 하면 다른 시나리오의 안정성 KPI가 깨질 위험이 있었기 때문에, 최종 설계에서는 A3를 과도하게 튜닝하지 않았다.

---

## 6. Longitudinal Controller 설계

### 6.1 제어 목표

Longitudinal controller의 목표는 제동 중 stopping distance를 줄이면서 wheel lock을 방지하는 것이다. 이를 위해 ABS 방식의 slip ratio 제어를 사용하였다.

제동 중 slip ratio는 다음과 같이 해석할 수 있다.

kappa = (R * omega - v_x) / v_x

제동 상황에서는 slip ratio가 음수 방향으로 발생한다. 적절한 slip ratio는 타이어 마찰력을 효과적으로 사용하게 하지만, slip magnitude가 너무 커지면 wheel lock에 가까워져 제동 안정성이 나빠진다.

따라서 본 제어기는 slip ratio가 과도해질 경우 brake torque를 줄이고, slip이 너무 작을 경우에는 제동력을 더 활용할 수 있도록 조절하였다. 이때 목표는 단순히 brake torque를 최대로 주는 것이 아니라, 타이어가 실제로 사용할 수 있는 마찰력 범위 안에서 제동 성능을 극대화하는 것이다.

### 6.2 B1 Straight Braking 진단

초기 B1 결과는 다음과 같았다.

| 항목                |           값 |
| ----------------- | ----------: |
| Stopping distance |   69.0888 m |
| Time to stop      |    3.9580 s |
| MFDD              | 9.1496 m/s² |
| Mu utilization    |      0.9327 |
| ABS slip RMS      |      0.0898 |

이 결과에서 ABS slip RMS는 이미 target 안에 있었지만, stopping distance가 길었다. 따라서 단순히 ABS를 더 강하게 거는 것이 아니라, 각 바퀴의 slip 분포를 확인하였다.

진단 결과는 다음과 같았다.

| Wheel | Mean slip | Minimum slip |
| ----- | --------: | -----------: |
| FL    |   -0.0321 |      -0.0593 |
| FR    |   -0.0321 |      -0.0593 |
| RL    |   -0.0911 |      -0.1553 |
| RR    |   -0.0911 |      -0.1553 |

이 결과를 보면 front wheel의 slip은 너무 작고, rear wheel의 slip은 상대적으로 크다. 즉, front tire는 제동력을 충분히 사용하지 못하고 있었고, rear tire는 slip limit에 더 가까웠다. 따라서 전체 brake torque를 단순히 올리면 rear wheel lock 위험이 커질 수 있었다.

이에 따라 최종 설계에서는 front brake utilization을 높이고 rear lock tendency를 줄이기 위해 front boost와 rear release를 적용하였다.

### 6.3 최종 B1 개선 결과

B1 patch 적용 후 결과는 다음과 같이 개선되었다.

| 항목                |       이전 버전 |        최종 버전 |
| ----------------- | ----------: | -----------: |
| Stopping distance |   69.0888 m |    63.4147 m |
| Time to stop      |    3.9580 s |     3.5500 s |
| MFDD              | 9.1496 m/s² | 10.6355 m/s² |
| Mu utilization    |      0.9327 |       1.0841 |
| ABS slip RMS      |      0.0898 |       0.0818 |

최종적으로 stopping distance는 69.0888 m에서 63.4147 m로 감소하였고, ABS slip RMS도 0.0818로 target 안에 유지되었다. 즉, 제동거리를 줄이면서도 ABS 안정성을 유지하였다.

---

## 7. Vertical Controller 설계

Vertical controller는 skyhook 방식의 CDC, 즉 Continuous Damping Control 구조로 구현하였다. Skyhook 제어의 기본 개념은 차체의 상하 운동을 줄이는 방향으로 감쇠력을 조절하는 것이다.

본 설계에서는 sprung mass velocity와 suspension relative velocity의 부호 관계를 이용하여 damping coefficient를 c_min과 c_max 사이에서 전환하였다.

제어 논리는 다음과 같이 정리할 수 있다.

* 차체 진동 억제에 큰 감쇠가 유리한 경우: c = c_max
* 큰 감쇠가 노면 충격 전달을 증가시키는 경우: c = c_min

자동 정량 채점의 주요 6개 시나리오에서는 vertical KPI가 직접적으로 큰 비중을 차지하지는 않지만, 통합 샤시 제어라는 프로젝트 목적을 고려하여 vertical controller도 구현하였다. 이를 통해 lateral, longitudinal, vertical control이 모두 포함된 ICC 구조를 완성하였다.

---

## 8. Coordinator 설계

Coordinator는 lateral controller, longitudinal controller, vertical controller의 출력을 통합하여 최종 actuator command를 생성한다. 본 설계에서 coordinator의 핵심 역할은 다음 두 가지이다.

1. ESC yaw moment를 left-right brake torque difference로 변환
2. B1 braking 상황에서 front-biased brake redistribution 적용

Yaw moment command는 좌우 바퀴의 brake torque 차이를 통해 차량에 회전 모멘트를 발생시키는 방식으로 분배하였다. 즉, 필요한 yaw moment 방향에 따라 좌우 바퀴의 제동력을 다르게 주어 안정화 yaw moment를 생성하였다.

또한 B1 straight braking에서 확인된 front under-utilization 문제를 해결하기 위해 front-biased redistribution을 적용하였다. 이 방식은 front wheel의 제동 활용도를 높이고 rear wheel의 lock tendency를 줄이는 역할을 한다.

Coordinator 설계에서 중요한 점은 lateral control과 longitudinal control이 서로 충돌할 수 있다는 것이다. 예를 들어 yaw moment를 위해 과도한 differential braking을 적용하면 path tracking이 나빠질 수 있고, 반대로 total braking을 과하게 올리면 wheel slip이 증가할 수 있다. 따라서 최종 controller에서는 안정성 KPI를 깨지 않도록 보수적인 제한을 함께 적용하였다.

---

## 9. Gain Scheduling 및 튜닝 전략

최종 controller는 단일 고정 gain이 아니라 조건에 따라 gain이 달라지는 gain scheduling 구조를 사용하였다. 사용한 주요 scheduling 기준은 다음과 같다.

* 차량 속도
* yaw rate reference 크기
* side slip angle 크기
* braking-dominant condition
* step-steer-like transient condition

Gain scheduling을 사용한 이유는 하나의 gain set이 모든 시나리오에서 동시에 최적이 아니었기 때문이다. 예를 들어 A3 Step Steer의 yaw response를 빠르게 만들면 A1 DLC에서 side slip이나 LTR이 악화될 수 있었다. 반대로 A1/D1의 lateral deviation을 줄이기 위한 feedforward는 side slip과 LTR을 악화시켰다.

따라서 최종 설계에서는 다음 순서로 튜닝하였다.

1. A1, A7, D1의 side slip과 LTR 안정성 확보
2. A4 steady-state circular의 understeer gradient 확보
3. B1 straight braking에서 slip distribution 진단 후 front-biased brake redistribution 적용
4. A3 step steer에서 yaw moment damping과 AFS scale 조정
5. A1/D1 lateral deviation 개선 시도 후, 안정성 KPI 손실이 커서 최종 폐기

최종적으로 total score와 안정성 유지 측면에서 가장 안전한 V9 controller를 선택하였다.

---

## 10. 최종 정량 결과

최종 local grade 결과는 다음과 같다.

| 항목                   |            결과 |
| -------------------- | ------------: |
| Quantitative score   | 53.38 / 70.00 |
| Deductions           |             0 |
| B1 stopping distance |     63.4147 m |
| B1 ABS slip RMS      |        0.0818 |

세부 KPI 결과는 다음과 같다.

| Scenario |                KPI | Baseline off | Controller on | 해석               |
| -------- | -----------------: | -----------: | ------------: | ---------------- |
| A3       |   yawRateOvershoot |       2.6997 |        2.7946 | baseline보다 약간 악화 |
| A3       |    yawRateRiseTime |       0.2470 |        0.1220 | 개선, 만점           |
| A3       |    yawRateSettling |       1.4620 |        1.1250 | 개선               |
| A1       |        sideSlipMax |       3.0154 |        2.8918 | 개선, 만점           |
| A1       |            LTR_max |       0.8635 |        0.5821 | 개선, 만점           |
| A1       |      lateralDevMax |       1.8270 |        2.0563 | 악화, 한계점          |
| A4       | understeerGradient |       0.0007 |        0.0032 | target 달성        |
| A4       |        sideSlipMax |       1.1839 |        1.0915 | 개선               |
| A7       |        sideSlipMax |      30.4776 |        2.8065 | 크게 개선            |
| A7       |            LTR_max |       0.6808 |        0.3687 | 개선               |
| B1       |   stoppingDistance |      72.2992 |       63.4147 | 개선               |
| B1       |         absSlipRMS |       0.7295 |        0.0818 | 크게 개선            |
| D1       |        sideSlipMax |       4.9057 |        2.8918 | 개선, 만점           |
| D1       |            LTR_max |       0.8635 |        0.5821 | 개선, 만점           |
| D1       |      lateralDevMax |       1.8270 |        2.0563 | 악화, 한계점          |

가장 큰 개선은 A7 Brake-in-Turn과 B1 Straight Braking에서 나타났다. A7에서는 side slip angle이 30.4776 deg에서 2.8065 deg로 크게 감소하였다. B1에서는 stopping distance가 72.2992 m에서 63.4147 m로 줄었고, ABS slip RMS도 0.7295에서 0.0818로 크게 개선되었다.

A4 Steady-state Circular에서는 understeer gradient가 target 근처로 맞춰졌고, side slip도 개선되었다. 따라서 최종 controller는 steady-state handling balance를 크게 해치지 않았다.

---

## 11. A1/D1 lateral path deviation 한계와 제어가 어려웠던 이유

최종 controller의 가장 큰 한계는 A1과 D1의 lateral path deviation이다. 최종 controller는 A1과 D1에서 sideSlipMax와 LTR_max를 모두 target 안으로 줄였지만, lateralDevMax는 target을 만족하지 못했다.

A1 lateralDevMax 결과는 다음과 같다.

* target: 0.7000 m
* final result: 2.0563 m
* score: 0 / 4

D1 lateralDevMax 결과는 다음과 같다.

* target: 1.0000 m
* final result: 2.0563 m
* score: 0 / 2

이 항목을 개선하기 어려웠던 가장 큰 이유는 lateral path error가 ctrl_lateral.m의 입력으로 직접 제공되지 않기 때문이다. Path deviation은 실제로 driver path-following logic 내부에서 reference path와 차량 위치를 비교하여 계산된다. 하지만 학생이 수정 가능한 lateral controller에는 다음과 같은 신호만 입력된다.

* yawRateRef
* yawRate
* slipAngle
* vx
* ctrlState
* CTRL
* LIM
* dt

즉, lateral controller는 “현재 차량이 reference path에서 왼쪽으로 몇 m 벗어났는지” 또는 “path error의 부호가 무엇인지”를 직접 알 수 없다. 따라서 lateralDevMax를 직접 줄이는 path-error feedback controller를 구현할 수 없었다.

물론 driver_path_follow.m 또는 run_icc_scenario.m을 수정하면 path error를 controller에 전달하는 방식도 생각할 수 있다. 하지만 이 파일들은 허용된 수정 범위 밖에 있으며, driver나 scenario logic을 수정하는 것은 과제의 공정한 controller 설계 범위를 벗어날 위험이 있다. 따라서 본 설계에서는 허용 파일만 수정한다는 원칙을 지키기 위해 path error를 직접 사용하는 방법을 사용하지 않았다.

대신 yawRateRef를 path-following demand의 간접적인 proxy로 보고 A1/D1 feedforward를 실험하였다. 그러나 이 방법은 근본적으로 한계가 있었다. yawRateRef는 차량이 어느 정도 회전해야 하는지를 알려주는 신호이지, reference path에서 차량이 얼마나 벗어났는지를 직접 알려주는 신호가 아니다. 따라서 yawRateRef 기반 보정은 path deviation을 정확히 닫는 feedback loop가 아니라 간접 보정에 가깝다.

실험 결과, 양의 feedforward gain을 적용하면 lateralDevMax가 오히려 2.10 m 이상으로 증가했고, LTR도 0.6 근처 또는 그 이상으로 악화되었다. 반대로 음의 feedforward gain을 적용하면 lateralDevMax는 약간 감소했지만 sideSlipMax와 LTR_max가 빠르게 악화되었다.

예를 들어 Kdlc = -0.10일 때 lateralDevMax는 약 2.031 m로 소폭 감소했지만, sideSlipMax가 약 3.0886 deg까지 증가하여 A1 sideSlip target 3.0 deg를 초과할 위험이 있었다. Kdlc를 더 음의 방향으로 키우면 lateralDevMax는 2.0068 m, 1.9819 m, 1.8087 m 수준까지 줄어들 수 있었지만, 그 대신 sideSlipMax와 LTR_max가 target을 넘어서 기존에 확보한 안정성 점수를 잃게 되었다.

즉, A1/D1 lateral deviation은 약간 줄일 수는 있었지만, target인 0.7 m 또는 1.0 m까지 줄이기에는 부족했다. 반면 그 과정에서 sideSlipMax와 LTR_max의 만점이 깨질 가능성은 매우 컸다. 따라서 총점과 차량 안정성을 기준으로 보면 lateralDevMax를 조금 줄이기 위해 side slip 및 LTR 안정성 점수를 잃는 것은 불리하다고 판단하였다.

결론적으로 A1/D1 lateralDevMax 0점은 단순히 튜닝을 하지 않아서 발생한 결과가 아니라, controller에 직접 path error가 제공되지 않는 구조적 한계와 KPI 간 trade-off 때문에 발생한 결과이다. 본 최종 설계에서는 허용된 파일 수정 범위를 지키면서, path tracking보다 차량 안정성 KPI인 sideSlipMax와 LTR_max를 우선하였다.

---

## 12. A3 overshoot 한계

A3에서는 yawRateRiseTime은 target을 만족했고, yawRateSettling도 이전 버전보다 개선되었다. 하지만 yawRateOvershoot는 controller-off baseline보다 약간 나빠졌다.

Controller-off overshoot는 2.6997이고, 최종 controller overshoot는 2.7946이다. 즉, 최종 controller는 yaw response를 빠르게 만들고 settling을 개선했지만 peak overshoot를 충분히 낮추지는 못했다.

Overshoot를 줄이기 위해 yaw moment damping을 더 강하게 넣는 방법도 고려할 수 있었다. 그러나 sweep 결과에서 yaw moment damping을 키우면 settling time이 오히려 나빠지는 경향이 있었다. 또한 damping을 무리하게 키우면 A1, A7, D1과 같은 안정성 시나리오에서 side slip이나 LTR에 악영향을 줄 수 있다.

따라서 A3 overshoot 4점을 무리하게 얻으려고 하기보다, rise time과 settling time을 개선하면서 다른 시나리오의 안정성 점수를 유지하는 방향을 선택하였다. 최종 controller는 A3에서 완벽하지는 않지만 전체 시나리오 기준으로는 더 안정적인 선택이라고 판단하였다.

---

## 13. B1 stopping distance target 관련 사항

Local grading output에서는 B1 stopping distance target이 40 m로 표시되며, 이 기준에서는 63.4147 m가 0점으로 표시된다. 그러나 사용자가 확인한 최종 기준에서는 B1 stopping distance 기준이 66.5 m이며, 이 기준을 적용하면 최종 B1 stopping distance 63.4147 m는 target을 만족한다.

단, grade_report.json은 절대 수동 수정하지 않았다. 최종 제출용 grade_report.json은 제공된 scripts/grade.m을 실행하여 생성하였다. 본 보고서에서는 local grade 출력과 실제 확인 기준 사이의 차이를 구분하여 설명하였다.

---

## 14. AI 사용 범위

본 프로젝트에서 ChatGPT는 일정 관리, controller 구현 방향 정리, debugging 전략 수립, tuning 결과 정리, 보고서 초안 작성 보조에 사용되었다.

최종 controller의 성능은 제공된 MATLAB grading script를 실행하여 확인하였다. 최종 설계 결정은 simulation 결과, KPI trade-off, 허용 파일 수정 범위, 차량 안정성 기준을 바탕으로 사용자가 판단하였다.

grade_report.json은 수동으로 수정하지 않았고, 제공된 scripts/grade.m 실행을 통해 생성하였다.

---

## 15. 결론

본 프로젝트에서는 lateral, longitudinal, vertical, coordinator 모듈을 포함하는 Integrated Chassis Control 구조를 구현하였다. 최종 controller는 모든 KPI를 완벽히 만족하지는 못했지만, 차량 안정성과 제동 성능에 중요한 지표들을 크게 개선하였다.

최종 controller의 주요 성과는 다음과 같다.

* A1 sideSlipMax 만점
* A1 LTR_max 만점
* A4 understeerGradient 및 sideSlipMax 만점
* A7 sideSlipMax 및 LTR_max 만점
* B1 ABS slip RMS 만점
* D1 sideSlipMax 및 LTR_max 만점
* A3 yawRateRiseTime 만점
* A3 yawRateSettling 개선
* B1 stopping distance 개선
* A7 brake-in-turn 안정성 대폭 개선

가장 큰 한계는 A1/D1 lateral path deviation이다. 하지만 path error가 controller 입력으로 직접 제공되지 않는 상황에서 허용 외 파일을 수정하지 않았고, lateral deviation을 조금 줄이는 대신 side slip과 LTR 만점을 잃는 것은 총점과 안정성 측면에서 불리하다고 판단하였다.

따라서 최종 설계는 path tracking 성능보다 vehicle stability와 braking safety를 우선한 보수적인 ICC controller이다. 본 설계는 자동제어 관점에서 feedback control, gain scheduling, ABS slip regulation, yaw moment control, actuator coordination의 trade-off를 반영한 통합 샤시 제어 결과물이다.
