---
title: "MIT Cheetah 3 Locomotion in Simulation <small><i>– Part 2. Force Control</i></small>"
series: "MIT Cheetah 3 Locomotion"
tagline: "A step-by-step implementation in MuJoCo (Go2)"
excerpt: "Ground Reaction Force Optimization via Convex Model Predictive Control(MPC)"
categories:
  - Locomotion
tags:
  - locomotion
  - control
author_profile: false
header:
  image: /assets/images/unsplash-image-4.jpg
  teaser: /assets/images/unsplash-image-4.jpg
---

<p style="text-align: left; color: #7d8590; font-size: 0.9rem; margin-top: -1.1.1rem; margin-bottom: 2rem; font-style: italic;">
Dynamic Locomotion in the MIT Cheetah 3 Through Convex Model-predictive Control
</p>

이 논문은 MIT Cheetah3 논문에서 Force Control을 담당하는 MPC 블록을 자세히 설명한다.

## 모델

여기서 사용된 동역학식은 선형화되었다. 병진운동과 회전운동에 대한 식은 아래와 같다:

$$
\begin{aligned}
\frac{\mathrm{d}}{\mathrm{~d} t}\left[\begin{array}{c}
\hat{\boldsymbol{\Theta}} \\
\hat{\mathbf{p}} \\
\hat{\boldsymbol{\omega}} \\
\hat{\dot{\mathbf{p}}}
\end{array}\right] & =\left[\begin{array}{llll}
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{R}_z(\psi) & \mathbf{0}_3 \\
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{1}_3 \\
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 \\
\mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3 & \mathbf{0}_3
\end{array}\right]\left[\begin{array}{c}
\hat{\mathbf{\Theta}} \\
\hat{\mathbf{p}} \\
\hat{\mathbf{\omega}} \\
\hat{\dot{\mathbf{p}}}
\end{array}\right]+ \\
& {\left[\begin{array}{ccc}
\mathbf{0}_3 & \cdots & \mathbf{0}_3 \\
\mathbf{0}_3 & \cdots & \mathbf{0}_3 \\
\hat{\mathbf{I}}^{-1}\left[\mathbf{r}_1\right]_{\times} & \cdots & \hat{\mathbf{I}}^{-1}\left[\mathbf{r}_n\right]_{\times} \\
\mathbf{1}_3 / m & \cdots & \mathbf{1}_3 / m
\end{array}\right]\left[\begin{array}{c}
\mathbf{f}_1 \\
\vdots \\
\mathbf{f}_n
\end{array}\right]+\left[\begin{array}{c}
0 \\
0 \\
0 \\
\mathbf{g}
\end{array}\right] }
\end{aligned}
$$

중력상태항을 Ax 안에 포함시켜 상태공간식으로 만들 수 있다:

$$
\dot{\mathbf{x}}(t)=\mathbf{A}_c(\psi) \mathbf{x}(t)+\mathbf{B}_c\left(\mathbf{r}_1, \ldots, \mathbf{r}_n, \psi\right) \mathbf{u}(t)
$$

x는 13개의 변수값으로 이뤄진 벡터다(12개 + 중력상태). 


2. Cheetah 3 MPC의 비용함수와 제약조건 (Di Carlo 논문 기준)
(a) 원래 형태: (18)~(24)

비용함수

min Σᵢ₌₀^{k−1} ‖xᵢ₊₁ − xᵢ₊₁,ref‖{Qᵢ} + ‖uᵢ‖{Rᵢ}

여기서 ‖a‖_S = aᵀSa입니다.

제약조건

동역학 (19): xᵢ₊₁ = Â xᵢ + B̂ᵢ uᵢ
(17)을 영차 유지(ZOH)로 이산화한 것입니다.
Â는 horizon 전체에서 평균 yaw로 한 번만 계산합니다.
B̂ᵢ는 각 스텝의 기준 yaw와 예상 발 위치 rᵢ로 매번 계산합니다.
힘 부등식 (20): 지지 발마다 10개의 부등식을 둡니다. 이것을 (22)~(24)로 풀어 쓰면 다음과 같습니다.
f_min ≤ f_z ≤ f_max
−μf_z ≤ ±f_x ≤ μf_z
−μf_z ≤ ±f_y ≤ μf_z
즉 수직력 범위와, 마찰원뿔을 사각뿔로 근사한 조건입니다.
스윙 발 (21): Dᵢuᵢ = 0. 공중에 있는 발의 힘을 0으로 고정해서 gait를 강제합니다.
(b) Condensed 형태: (28)~(32)

비용함수 (28)

J(U) = ‖A_qp x₀ + B_qp U − x_ref‖_L + ‖U‖_K

L ∈ R^{13k×13k}: 상태 오차 가중치(대각행렬)
K = α·I: 힘 크기 가중치. 모든 힘에 같은 가중치를 줍니다.

QP 표준형 (29)~(32)

min ½ UᵀHU + Uᵀg s.t. c ≤ CU ≤ c̄

H = 2(B_qpᵀ L B_qp + K)
g = 2B_qpᵀ L (A_qp x₀ − x_ref)
동역학은 사라졌고, 남은 제약은 (22)~(24)의 힘 부등식뿐입니다.
해 U의 첫 3n개 원소, 즉 현재 스텝의 힘만 로봇에 적용합니다.


