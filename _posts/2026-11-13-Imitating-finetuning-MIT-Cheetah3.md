---
title: "[논문 리뷰] Imitating and Finetuning Model Predictive Control for Robust and Symmetric Quadrupedal Locomotion"
hero: 1
excerpt: "Combining MPC and RL for robust, symmetric quadrupedal locomotion"
categories:
  - Locomotion
tags:
  - locomotion
  - quadruped
  - mini cheetah
  - mpc
  - imitation learning
  - reinforcement learning
author_profile: false
header:
  image: /assets/images/posts/imitating_finetuning/header.png
  teaser: /assets/images/posts/imitating_finetuning/header.png
---
<div class="sl"></div>

이 논문은 사족보행 로봇의 걷는 태스크를 다룬 논문이다. 로봇의 사족보행의 제어 문제는 고차원 동역학의 어려운 문제다. 저자들은 이 문제를 풀면서 기여한 부분을 세가지로 요약했다:

> 1. We propose a novel Imitating and Finetuning Model Predictive Control (IFM) framework to take the benefits of MPC and RL.
> 2. We demonstrate that IFM can significantly improve the performance of MPC and reduces the computation time.
> 3. We demonstrate that IFM can improve the performance of Vanilla RL in terms of overall tracking errors and motion styles, with less burden of reward engineering.

위 내용을 대략 설명하면, 

- 모델 기반 제어와 학습기반의 제어는 각자 단점이 있다. 모델기반 제어로는 비정형의 지역에서의 정확한 수학적 제어 모델을 구축하기가 어렵고, 학습 기반의 제어는 반복적인 보상 설계가 쉽지가 않다는 문제다. 그래서 두 방식의 장점만 융합하는 것이다: <i>기본적인 걸음 패턴을 모델 기반 제어인 MPC로 먼저 구축하고, 이 걸음 스타일을 모방학습을 이용해 신경망으로 모사한뒤 비정형지역에서 주기적인 걸음이 깨지는 상황에서의 대처를 강화학습으로 미세조정</i> 했다. 이런식으로 두가지 제어기법의 장점을 가져와 더 나은 성능을 만들어냈다.
- MPC를 시뮬레이션으로 빼고 그 결과를 신경망으로 학습시키면서 MPC를 개선할 수 있으면서도 연산속도를 줄이는 게 가능했다. 저자들이 쓴 MPC 최적화 기법은 Differential Dynamic Programming으로 최적화에만 12.382ms가 걸리고 전체 계산 한스텝에 15.4 ms이 걸리는데, 강화학습시킨 모델은 추론 한 스텝에 1.0ms밖에 걸리지 않았다.
- 이 기법은 Vanilla RL보다 모션 품질(CoT, PPI)과 각속도 추종, 미끄러운 지형 주행, 학습 효율에서 일관되게 우수했다. 다만 접촉 보상 설정에서는 선속도 추종이 Vanilla RL보다 약간 낮았고, 미학습 지형에서의 생존 시간은 비슷하거나 약간 낮았다.

<div class="sl"></div>

# 아키텍처

![image.png](/assets/images/posts/imitating_finetuning/architecture.png)

- ***MIT Cheetah 3: Design and Control of a Robust, Dynamic Quadruped Robot*** 의 구조와 비슷하다. Swing Leg Ctrl은 Raibert heuristic, Stance Leg Ctrl은 MPC로 다리의 상태에 따라 제어기를 스위칭한다. *(전 포스팅에 관련 내용 있음)*
- MPC 에서 계산된 목표 토크값은 바로 Action으로 쓰이지 않는다. 하드웨어에 큰 진동을 일으킬 수 있기때문에 Action Conversion을 거친다. 모터 드라이버에서 쓰는 관절공간 PD 식을 타겟 관절각도에 대한 식으로 구성해서 Action으로 삼았다.



<div class="sl"></div>

# 성능 지표

아래는 논문에서 사용한 성능 지표다:

- **Track err (linear / angular)**: 속도 명령 `[vx, vy, ωz]`과 실제 속도의 차이. 낮을수록 좋음. 시뮬에서는 무작위 명령, 하드웨어에서는 6초짜리 고정 명령을 5회 반복해 평균. 오차 계산식은 논문에 명시되지 않음.
- **CoT (Cost of Transport)**: `CoT = P / (m·g·v)`. 단위 거리·체중당 에너지 소모로, 낮을수록 효율적. 하드웨어 1 m/s에서 측정함.
- **PPI (Phase-Portrait Index)**: 좌우 다리 같은 관절의 관절각–관절속도 궤적(phase portrait)이 서로 얼마나 다른지를 나타내는 지표. 낮을수록 좌우 대칭적인 보행.
- **대칭성 (Fig. 8)**: 좌우 다리의 phase portrait를 겹쳐 그려 비교. 
- **학습 효율**: reward 학습곡선 기준으로 IFM은 약 2000 iteration, Vanilla RL은 약 4000 iteration에 수렴했다.
- **로버스트성**: 거친 지형·미끄러운 지형·컨베이어(학습에 쓰지 않은 지형)에서의 생존 시간, 단차(2.5/5/7.5 cm) 성공률, 미끄러운 구간(μ=0.22) 2 m 통과 시간을 쟀다.



<div class="sl"></div>

# 실험 결과 및 분석

<figure class="half">

  <img src="/assets/images/posts/imitating_finetuning/table1.png" alt="Table I">

  <img src="/assets/images/posts/imitating_finetuning/table2.png" alt="Table II">

</figure>

#### FLAT TERRAIN (Table 1)

- 평평한 지면에서의 비교(***Table 1***)를 보면 하드웨어에서 Concurrent RL이 각속도 Track Error도, CoT도 가장 낮고 선속도 Track error 도 상위권이라 종합적으로는 가장 좋은 제어기로 보인다 (PPI는 인용 논문[42] 포함하여 정의나 계산식이 없고 비교할 벤치마크 값도 없어 분석에서 제외함).
- Hardware Tracking Performance에서 ***"Concurrent RL has complex rewards (nine terms) and an additional state estimation for better sim to real transferability."*** 라는 문구를 보면, 논문은 IFM(SR)이 Concurrent RL보다 성능이 좋다고 확언하긴 어려운 수준이라, 보상 설계와 상태 추정 부담이 더 적으면서도 비슷한 성능을 낸다는 점을 강조하는 것으로 보였다.



#### CHALLENGING TERRAINS (Table 2)

- Table 2는 **단차넘기**와 **미끄러운 지면** 테스트 실험이다. 높이가 2.5 cm, 5 cm, 7.5 cm인 단차 세 개 각각을 따로 넘는 시도 10번을 해서 성공률을 쟀다. 미끄러운 지면의 실험은 6m의 화이트보드 위에 붕산(boric acid) 가루를 뿌려 미끄러운 환경을 조성하여 2m 구간 통과 시간을 쟀다.  
- MPC기반 WBIC는 7.5cm 단차와 미끄러운 지면에서 성공하지 못했으나 IFM은 7.5cm에서도 성공률이 높았고(CR), 미끄러운 지면에서도 실패하지 않았다. 
- Concurrent RL은 2.5cm 단차는 성공했으나 그 뒤 5, 7.5cm 모두 성공률이 0%였다. Ji et al.의 정책을 그대로 사용했으며 [9], IFM·Vanilla RL과 같은 지형 커리큘럼(step/cliff 포함)으로 재학습했는지는 명시되지 않았다.  
같은 커리큘럼을 쓴 Vanilla RL이 단순한 보상만으로도 5 cm 단차를 모두 통과한 점을 보면, Concurrent RL의 단차 실패는 방법 자체보다 학습 환경 차이를 반영했을 가능성이 있다. WBIC의 7.5 cm 실패도 저자가 foot clearance를 원인으로 들고 있어, 단차에 맞춘 튜닝 없이 고정된 스윙 높이를 쓴 영향으로 보인다.

<div class="sl"></div>

# Discussion!

- 이 논문은 Di Carlo et al.의 Convex MPC 구조를 따라 모방학습용 expert를 만들었지만, 최적화에는 condensed QP 대신 DDP를 사용해 12.382 ms가 걸렸고 시뮬레이션에서만 사용했다.
- 왜 굳이 DDP를 선택했는지? 본문이 이 제어기를 “convex MPC”라고 부르는 것으로 보아, 동역학 모델은 비선형이 아닌 선형 모델로 추정된다. 선형 모델이라면 DDP를 굳이 쓸 이유가 없다. 실제로 보행 제어 관련 참고문헌(Di Carlo, WBIC)도 모두 QP 기반이다. horizon 설정은 다르지만 Di Carlo 논문에서는 condensed QP로 1 ms 미만에 풀리므로, 같은 방식을 썼다면 제어주기 안에 충분히 들어왔을 것으로 보인다.
- 그럼에도 논문은 “IFM reduces MPC’s computation time from 0.0154s to 0.0010s, thanks to its simple network architecture. This showcases the benefits of IFM in scalable learning and real-time control.” 라고 계산 시간을 줄였다고 주장한다. 그러나 이 MPC는 애초에 시뮬레이션에서만 돌리는 expert 역할이었으므로 그 MPC와 신경망의 계산 시간 비교는 실시간 제어의 이점을 보여주는 근거가 되기엔 어렵다고 본다. 하드웨어 실험의 베이스라인인 convex MPC with WBIC도 이미 실시간 제어기이기 때문이다.
- 다만 MPC를 신경망으로 모사한 뒤 RL로 파인튜닝해 환경에 유연하게 대응하도록 만든 점, 그리고 순수 RL보다 주기적인 보행 패턴을 잘 유지한다는 점(Fig. 8)은 이 논문의 기여로 인정된다.

<div class="sl"></div>