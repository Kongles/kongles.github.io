---
title: "EKF-SLAM, Graph SLAM, Visual SLAM은 무엇이 다를까?"
date: 2026-11-25
topics: [slam, fusion]
summary: "같은 복도 주행을 EKF·그래프·카메라로 풀어 현재 위치와 과거 궤적을 비교합니다. 수식의 단위, 재관측 실험, 파이썬 검산을 함께 읽습니다."
---

로봇이 복도 벽을 따라 오른쪽으로 갔다가 같은 표지를 다시 봤다. 표지는 출발 때와 같은 자리에 보이는데, 바퀴 눈금을 더하면 로봇은 출발점보다 40 cm 오른쪽에 있다. 지금 위치를 고칠까, 지도에 찍어 둔 표지를 옮길까, 지나온 경로까지 다시 그릴까? 같은 기록 네 줄을 세 방법으로 계산해 보자.

먼저 세 이름의 관계부터 짚자. **EKF-SLAM과 Graph SLAM은 무엇을 저장하고 어떻게 추정하는가**를 말한다. **Visual SLAM은 카메라에서 관측을 얻는다**는 뜻이다. 그래서 한 시스템에 두 이름이 동시에 붙는다. ORB-SLAM3는 영상 특징을 추적하면서 여러 카메라 자세와 지도점을 함께 최적화한다. FAST-LIO2는 LiDAR와 IMU를 사용하면서 반복 칼만 필터로 상태를 갱신한다. [ORB-SLAM3](https://arxiv.org/abs/2007.11898) · [FAST-LIO2](https://arxiv.org/abs/2107.06829)

이 글의 출발점은 Zhang·Shi·Li의 2024년 리뷰 *3D LiDAR SLAM: A survey*다. **그림 1**은 LiDAR 단독 방법을 특징 기반·직접 정합·투영 기반으로 나누고, 센서 융합을 LiDAR–관성·LiDAR–영상·세 센서 결합으로 나눈다. **그림 2**는 인접 스캔 정합, 재방문 검출, 백엔드 보정의 관계를 보여준다. 아래에서는 이 분류에 고전 확률 추정과 카메라 SLAM을 연결하고, 리뷰 이후의 2025~2026년 사례까지 살펴본다. [기준 리뷰, pp. 459–460 및 §3](https://doi.org/10.1111/phor.12497)

| 논문에서 먼저 물어볼 질문 | 가능한 답 | 실제로 확인할 것 |
|---|---|---|
| 무엇을 관측하는가? | 카메라, 2D·3D LiDAR, IMU와의 결합 | 픽셀·거리·각속도 중 무엇이 들어오는가 |
| 어떤 상태를 기억하는가? | 현재 자세와 지도, 여러 경로 가설, 과거 키프레임들의 그래프 | 재방문 때 어떤 시각의 추정치까지 바뀌는가 |
| 지도에는 무엇이 남는가? | 랜드마크, 점유 격자, 점·평면, 신경장, 3D 가우시안 | 장애물 질의·재위치 추정·새 시점 렌더링 중 무엇이 가능한가 |

**한 주행을 세 번 풀기**

[주행 기록](#shared-log) · [① EKF 갱신](#ekf-corridor) · [② 그래프 최적화](#graph-corridor) · [③ 카메라 재투영](#visual-corridor) · [비교 실험](#compare) · [파이썬 검산](#lab) · [연습문제](#practice)

**다른 SLAM 논문으로 이어 읽기**

[FastSLAM](#fastslam) · [LiDAR 정합](#lidar) · [센서 융합](#fusion) · [학습과 3D 가우시안](#learned) · [평가 지표](#evaluation)

## 공통 문제 · 무엇을 관측했고 무엇을 추정하는가?

시각 t의 로봇 자세를 xₜ, 환경 지도를 M이라고 쓰자. 자세는 평면 로봇이라면 가로 위치·세로 위치·방향각이다. uₜ는 이동 입력이나 오도메트리, zₜ는 벽이나 표지판을 본 센서값이다. 다음 식은 특정 경로와 지도가 그동안의 측정을 얼마나 잘 설명하는지 나타낸다. 정적 환경, 직전 자세에 의존하는 이동, 자세·지도와 대응 관계가 주어졌을 때 독립인 관측을 가정한 기본형이다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mrow><mn>0</mn><mi>:</mi><mi>t</mi></mrow></msub><mo>&#x0002C;</mo><mi>M</mi><mo>&#x02223;</mo><msub><mi>z</mi><mrow><mn>1</mn><mi>:</mi><mi>t</mi></mrow></msub><mo>&#x0002C;</mo><msub><mi>u</mi><mrow><mn>1</mn><mi>:</mi><mi>t</mi></mrow></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0221D;</mo><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>0</mn></msub><mo>&#x0002C;</mo><mi>M</mi><mo stretchy="false">&#x00029;</mo><munderover><mo>&#x0220F;</mo><mrow><mi>k</mi><mo>&#x0003D;</mo><mn>1</mn></mrow><mrow><mi>t</mi></mrow></munderover><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mi>k</mi></msub><mo>&#x02223;</mo><msub><mi>x</mi><mrow><mi>k</mi><mo>&#x02212;</mo><mn>1</mn></mrow></msub><mo>&#x0002C;</mo><msub><mi>u</mi><mi>k</mi></msub><mo stretchy="false">&#x00029;</mo><mspace width="0.167em" /><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>z</mi><mi>k</mi></msub><mo>&#x02223;</mo><msub><mi>x</mi><mi>k</mi></msub><mo>&#x0002C;</mo><mi>M</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">p(x_{0:t},M\mid z_{1:t},u_{1:t})\propto p(x_0,M)\prod_{k=1}^{t}p(x_k\mid x_{k-1},u_k)\,p(z_k\mid x_k,M)</annotation></semantics></math></div>

x₀:ₜ는 0부터 t까지의 자세 전체, z₁:ₜ와 u₁:ₜ는 그동안 모은 관측과 이동 입력, M은 지도다. p(x₀,M)은 출발 때의 사전분포다. ∏는 시각 k마다 이동·관측 우도를 곱하라는 뜻이며 ∝는 정규화 전의 비례 관계다. 전체 경로 중 현재 xₜ와 M만 필요하면 과거 자세를 주변화한다.

이동 항은 ‘이전 자세에서 이만큼 움직였을 가능성’, 관측 항은 ‘그 자세와 지도에서 이 눈금이 나올 가능성’이다. **데이터 연관**은 지금 본 문이 지도 속 어느 문인지 정하는 과정이다. 똑같이 생긴 옆문을 연결하면 수학적으로 오차가 작은 엉뚱한 지도도 만들 수 있다. **프런트엔드**가 대응 후보와 측정 제약을 만들고, **백엔드**가 그 제약에 맞춰 상태를 보정하는 이유다. [Cadena 등의 SLAM 튜토리얼](https://arxiv.org/abs/1606.05830)

## 비교에 쓸 주행 기록 · 바퀴가 기록한 귀환 위치는 +40 cm
{: #shared-log}

복도 벽을 바라보는 카메라를 수레에 고정한다. 수레는 벽과 평행하게 오른쪽으로 나갔다가 **몸체 방향을 그대로 유지한 채** 왼쪽으로 돌아온다. 세계 좌표의 오른쪽을 양(+)으로 잡고 출발점 x₀=0 m를 정확히 고정한다. 벽에 붙은 표지의 가로 위치 m은 모른다. 첫 프레임과 마지막 프레임에서 같은 모서리를 보았다고 가정한다. 아래 수치는 설명을 위해 만든 관측 기록이다.

| 시각 | 바퀴가 잰 이동 | 표지의 상대 가로 눈금 | 데이터가 말해 주는 것 |
|---|---:|---:|---|
| 0 · 출발 | — | +3.00 m | 표지의 첫 추정 위치는 3.00 m |
| 1 · 방향 전환 | +2.00 m | 관측 없음 | 바퀴만 적분하면 x₁=2.00 m |
| 2 · 재관측 | −1.60 m | +3.00 m | 바퀴만 적분하면 x₂=0.40 m인데 표지는 출발 때처럼 보임 |

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>u</mi><mi>k</mi></msub><mo>&#x0003D;</mo><msub><mi>x</mi><mi>k</mi></msub><mo>&#x02212;</mo><msub><mi>x</mi><mrow><mi>k</mi><mo>&#x02212;</mo><mn>1</mn></mrow></msub><mo>&#x0002B;</mo><msub><mi>w</mi><mi>k</mi></msub><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>z</mi><mi>k</mi></msub><mo>&#x0003D;</mo><mi>m</mi><mo>&#x02212;</mo><msub><mi>x</mi><mi>k</mi></msub><mo>&#x0002B;</mo><msub><mi>v</mi><mi>k</mi></msub></mrow><annotation encoding="application/x-tex">u_k=x_k-x_&#123;k-1}+w_k,\qquad z_k=m-x_k+v_k</annotation></semantics></math></div>

xₖ는 시각 k의 수레 가로 위치, uₖ는 부호 있는 이동량, zₖ는 표지가 수레보다 오른쪽에 있는 거리다. z는 광선 방향으로 잰 사거리와 구별한다. wₖ와 vₖ는 각각 이동과 관측의 오차다. 네 눈금의 오차를 독립인 평균 0 가우시안으로 두고 표준편차를 모두 0.20 m로 둔다. 분산은 각각 0.04 m²다. 기준점 외에는 어느 위치도 정확하다고 지정하지 않았다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/corridor-log.png" aria-label="크게 보기 · 바퀴를 적분한 마지막 수레 위치는 0.40 m이고, 같은 표지의 첫 눈금과 마지막 눈금은 모두 3.00 m다."><img src="/assets/slam/corridor-log.png" alt="바퀴를 적분한 마지막 수레 위치는 0.40 m이고, 같은 표지의 첫 눈금과 마지막 눈금은 모두 3.00 m다." width="1089" height="561" loading="lazy"></a><figcaption>화살표는 수레의 두 이동 눈금이다. 실제 마지막 위치를 미리 0으로 고정하지 않고, 서로 맞지 않는 네 눈금에서 위치와 지도를 추정한다.</figcaption></figure>

실제 LiDAR라면 스캔을 맞춰 상대 자세를 만들고, 영상이라면 같은 모서리에 대응하는 픽셀을 찾는다. 리뷰 459쪽 그림 1에서 ‘특징 기반·직접·투영’은 LiDAR 단독 계열의 나눔이고, 460쪽 그림 2에서 ‘필터링·그래프 최적화’는 만들어진 제약을 상태에 반영하는 선택이다. 다음 세 절에서는 **지금 무엇을 측정했고, 어떤 변수에 그 오차를 돌려주는지** 따져 본다. [Zhang·Shi·Li, 그림 1–2](https://doi.org/10.1111/phor.12497)

## EKF-SLAM · 로봇을 고치면 왜 지도 속 문도 움직일까?
{: #ekf}

이전 칼만 필터 예제에서는 기둥의 좌표를 알고 있었다. 이제 기둥 좌표도 모른다고 하자. 고전적인 2D EKF-SLAM은 **현재 로봇 자세와 관측한 랜드마크 좌표 전부**를 벡터에 이어 붙인다. P는 그 전체의 공분산이다. P의 비대각 블록에는 로봇과 기둥, 서로 다른 두 기둥의 오차가 어떻게 함께 움직이는지가 담긴다. [KF·EKF 기초 글](/concepts/kalman-filter-ekf/) · [Durrant-Whyte와 Bailey의 SLAM 튜토리얼](https://doi.org/10.1109/MRA.2006.1638022)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003BC;</mi><mo>&#x0003D;</mo><mo stretchy="false">&#x00028;</mo><mi>x</mi><mo>&#x0002C;</mo><mi>y</mi><mo>&#x0002C;</mo><mi>&#x003B8;</mi><mo>&#x0002C;</mo><msub><mi>m</mi><mrow><mn>1</mn><mi>x</mi></mrow></msub><mo>&#x0002C;</mo><msub><mi>m</mi><mrow><mn>1</mn><mi>y</mi></mrow></msub><mo>&#x0002C;</mo><mi>&#x02026;</mi><msup><mo stretchy="false">&#x00029;</mo><mi>T</mi></msup><mo>&#x0002C;</mo><mspace width="2em" /><mi>P</mi><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msub><mi>P</mi><mrow><mi>r</mi><mi>r</mi></mrow></msub></mtd><mtd><msub><mi>P</mi><mrow><mi>r</mi><mi>m</mi></mrow></msub></mtd></mtr><mtr><mtd><msub><mi>P</mi><mrow><mi>m</mi><mi>r</mi></mrow></msub></mtd><mtd><msub><mi>P</mi><mrow><mi>m</mi><mi>m</mi></mrow></msub></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">\mu=(x,y,\theta,m_{1x},m_{1y},\ldots)^T,\qquad P=\begin{bmatrix}P_{rr}&amp;P_{rm}\\P_{mr}&amp;P_{mm}\end{bmatrix}</annotation></semantics></math></div>

μ는 공동 평균, 위첨자 T는 전치다. Pᵣᵣ은 로봇 자세, Pₘₘ은 지도, Pᵣₘ과 Pₘᵣ은 양쪽의 교차 공분산이다. 위치–위치 항은 m², 위치–각도 항은 m·rad다.

**예측.** 이동 모델 f로 로봇을 움직이고 정적인 랜드마크의 평균은 그대로 둔다. 전체 상태에 대한 야코비안 F와 이동 잡음 Q를 사용해 공분산을 전파한다. 여기서 Q는 로봇 블록에 이동 잡음을 넣은 전체 상태 크기의 행렬이다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>&#x003BC;</mi><mo>&#x02212;</mo></msup><mo>&#x0003D;</mo><mi>f</mi><mo stretchy="false">&#x00028;</mo><msup><mi>&#x003BC;</mi><mo>&#x0002B;</mo></msup><mo>&#x0002C;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msup><mi>P</mi><mo>&#x02212;</mo></msup><mo>&#x0003D;</mo><mi>F</mi><msup><mi>P</mi><mo>&#x0002B;</mo></msup><msup><mi>F</mi><mi>T</mi></msup><mo>&#x0002B;</mo><mi>Q</mi></mrow><annotation encoding="application/x-tex">\mu^-=f(\mu^+,u),\qquad P^-=FP^+F^T+Q</annotation></semantics></math></div>

앞 시각의 μ⁺, P⁺가 입력 u를 거쳐 새 시각의 μ⁻, P⁻가 된다. F는 f를 이전 상태로 미분한 행렬이다. FPFᵀ는 기존 오차의 전파량, Q는 이번 이동에 새로 들어온 오차의 공분산이다.

**재관측.** 기둥 j까지의 상대 좌표를 Δx = mⱼₓ − x, Δy = mⱼᵧ − y라고 하자. 거리·방향 센서의 예상 눈금은 다음과 같다. 방향 잔차는 ±π 경계를 넘어갈 때 짧은 쪽 각도로 감싼다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>h</mi><mi>j</mi></msub><mo stretchy="false">&#x00028;</mo><mi>&#x003BC;</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msqrt><mrow><mi>&#x00394;</mi><msup><mi>x</mi><mn>2</mn></msup><mo>&#x0002B;</mo><mi>&#x00394;</mi><msup><mi>y</mi><mn>2</mn></msup></mrow></msqrt></mtd></mtr><mtr><mtd><mo /><mrow><mi>a</mi><mi>t</mi><mi>a</mi><mi>n</mi><mn>2</mn></mrow><mo stretchy="false">&#x00028;</mo><mi>&#x00394;</mi><mi>y</mi><mo>&#x0002C;</mo><mi>&#x00394;</mi><mi>x</mi><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><mi>&#x003B8;</mi></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">h_j(\mu)=\begin{bmatrix}\sqrt{\Delta x^2+\Delta y^2}\\ \operatorname{atan2}(\Delta y,\Delta x)-\theta\end{bmatrix}</annotation></semantics></math></div>

hⱼ의 첫 행은 거리(m), 둘째 행은 로봇 전방 기준 방위각(rad)이다. atan2는 좌표 차의 사분면까지 반영한다. θ는 세계에서 잰 로봇의 전방 각도다.

잔차 ν는 실제 눈금에서 예상 눈금을 뺀 값이다. H는 예측점에서 hⱼ를 미분한 행렬, R은 센서 잡음 공분산이다. 이득 K의 행이 모든 상태에 걸쳐 있으므로 한 기둥의 관측이 다른 상태의 보정으로도 이어질 수 있다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003BD;</mi><mo>&#x0003D;</mo><mi>z</mi><mo>&#x02212;</mo><msub><mi>h</mi><mi>j</mi></msub><mo stretchy="false">&#x00028;</mo><msup><mi>&#x003BC;</mi><mo>&#x02212;</mo></msup><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>S</mi><mo>&#x0003D;</mo><mi>H</mi><msup><mi>P</mi><mo>&#x02212;</mo></msup><msup><mi>H</mi><mi>T</mi></msup><mo>&#x0002B;</mo><mi>R</mi><mo>&#x0002C;</mo><mspace width="1em" /><mi>K</mi><mo>&#x0003D;</mo><msup><mi>P</mi><mo>&#x02212;</mo></msup><msup><mi>H</mi><mi>T</mi></msup><msup><mi>S</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup></mrow><annotation encoding="application/x-tex">\nu=z-h_j(\mu^-),\quad S=HP^-H^T+R,\quad K=P^-H^TS^{-1}</annotation></semantics></math></div>

센서 눈금 z와 예측 hⱼ의 차 ν가 보정 방향을 준다. S는 혁신 공분산, H는 상태에서 관측으로 가는 미분, R은 새 센서 잡음 공분산이다. K는 관측의 단위를 각 상태의 단위로 바꾸는 이득이다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>&#x003BC;</mi><mo>&#x0002B;</mo></msup><mo>&#x0003D;</mo><msup><mi>&#x003BC;</mi><mo>&#x02212;</mo></msup><mo>&#x0002B;</mo><mi>K</mi><mi>&#x003BD;</mi><mo>&#x0002C;</mo><mspace width="2em" /><msup><mi>P</mi><mo>&#x0002B;</mo></msup><mo>&#x0003D;</mo><mo stretchy="false">&#x00028;</mo><mi>I</mi><mo>&#x02212;</mo><mi>K</mi><mi>H</mi><mo stretchy="false">&#x00029;</mo><msup><mi>P</mi><mo>&#x02212;</mo></msup></mrow><annotation encoding="application/x-tex">\mu^+=\mu^-+K\nu,\qquad P^+=(I-KH)P^-</annotation></semantics></math></div>

I는 공동 상태 크기의 단위행렬이다. Kν는 상태에 더할 변화량, P⁺는 보정 후 공분산이다. 같은 갱신을 유한 정밀도로 계산할 때에는 (I−KH)P⁻(I−KH)ᵀ+KRKᵀ 형태로 대칭성을 더 잘 보존할 수 있다.

### 같은 주행 ① · 상태 두 개로 마지막 위치와 표지 고치기
{: #ekf-corridor}

출발점이 고정되어 있으므로 첫 눈금으로 m=3.00 m, 분산 0.04 m²인 표지를 만든다. 이 눈금은 여기서 한 번 사용했다. 두 이동을 더한 뒤에는 x₂=0.40 m이고 독립인 이동 오차 두 개가 더해져 분산은 0.08 m²다. 아직 마지막 표지 눈금을 넣지 않은 상태에서 둘의 교차 공분산은 0이다. 지도를 만드는 첫 위치를 정확히 알고, 이동 잡음과 표지 잡음도 독립으로 가정한 결과다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>&#x003BC;</mi><mo>&#x02212;</mo></msup><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0.40</mn></mtd></mtr><mtr><mtd><mn>3.00</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><msup><mi>P</mi><mo>&#x02212;</mo></msup><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0.08</mn></mtd><mtd><mn>0</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd><mtd><mn>0.04</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>H</mi><mo>&#x0003D;</mo><mo stretchy="false">[</mo><mo>&#x02212;</mo><mn>1</mn><mo>&#x0002C;</mo><mtext>&#x000A0;</mtext><mn>1</mn><mo stretchy="false">]</mo></mrow><annotation encoding="application/x-tex">\mu^-=\begin&#123;bmatrix}0.40\\3.00\end&#123;bmatrix},\quad P^-=\begin&#123;bmatrix}0.08&amp;0\\0&amp;0.04\end&#123;bmatrix},\quad H=[-1,\ 1]</annotation></semantics></math></div>

상태의 순서는 [현재 위치 x₂, 표지 위치 m]다. μ⁻는 재관측 직전 평균(m), P⁻는 그 오차 공분산(m²)이다. H는 관측 m−x₂를 각 변수로 미분한 행이다. 수레가 오른쪽으로 1 m 움직이면 눈금은 1 m 줄고, 표지가 오른쪽으로 1 m 움직이면 눈금은 1 m 늘기 때문에 두 부호가 반대다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003BD;</mi><mo>&#x0003D;</mo><mn>3.00</mn><mo>&#x02212;</mo><mo stretchy="false">&#x00028;</mo><mn>3.00</mn><mo>&#x02212;</mo><mn>0.40</mn><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mn>0.40</mn><mo>&#x0002C;</mo><mspace width="1em" /><mi>S</mi><mo>&#x0003D;</mo><mn>0.08</mn><mo>&#x0002B;</mo><mn>0.04</mn><mo>&#x0002B;</mo><mn>0.04</mn><mo>&#x0003D;</mo><mn>0.16</mn><mo>&#x0002C;</mo><mspace width="1em" /><mi>K</mi><mo>&#x0003D;</mo><mfrac><mn>1</mn><mrow><mn>0.16</mn></mrow></mfrac><mo>&#x0005B;</mo><mtable><mtr><mtd><mo>&#x02212;</mo><mn>0.08</mn></mtd></mtr><mtr><mtd><mn>0.04</mn></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">\nu=3.00-(3.00-0.40)=0.40,\quad S=0.08+0.04+0.04=0.16,\quad K=\frac1&#123;0.16}\begin&#123;bmatrix}-0.08\\0.04\end&#123;bmatrix}</annotation></semantics></math></div>

ν는 관측 3.00 m에서 예상 눈금 2.60 m를 뺀 **혁신**이다. S는 눈금 차의 분산(m²)이다. 첫 두 항은 위치와 표지의 불확실성, 마지막 항은 새 눈금의 센서 분산 R이다. K=[−0.50, 0.25]ᵀ는 눈금 차 1 m를 각 상태의 몇 m로 반영할지 정한다. 예상보다 상대 거리가 멀게 나왔으므로 수레는 왼쪽, 표지는 오른쪽으로 보정한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>&#x003BC;</mi><mo>&#x0002B;</mo></msup><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0.40</mn></mtd></mtr><mtr><mtd><mn>3.00</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002B;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mo>&#x02212;</mo><mn>0.50</mn></mtd></mtr><mtr><mtd><mn>0.25</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mn>0.40</mn><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0.20</mn></mtd></mtr><mtr><mtd><mn>3.10</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msup><mi>P</mi><mo>&#x0002B;</mo></msup><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0.04</mn></mtd><mtd><mn>0.02</mn></mtd></mtr><mtr><mtd><mn>0.02</mn></mtd><mtd><mn>0.03</mn></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">\mu^+=\begin&#123;bmatrix}0.40\\3.00\end&#123;bmatrix}+\begin&#123;bmatrix}-0.50\\0.25\end&#123;bmatrix}0.40=\begin&#123;bmatrix}0.20\\3.10\end&#123;bmatrix},\qquad P^+=\begin&#123;bmatrix}0.04&amp;0.02\\0.02&amp;0.03\end&#123;bmatrix}</annotation></semantics></math></div>

μ⁺와 P⁺는 마지막 눈금을 반영한 뒤의 값이다. 수레는 20 cm 왼쪽으로, 표지는 10 cm 오른쪽으로 움직인다. 보정 뒤 예상 눈금은 2.90 m다. 남은 0.10 m는 센서 눈금에도 불확실성이 있으므로 허용되는 차이다. P⁺의 교차항 0.02 m²는 이후에 두 좌표를 독립으로 다루면 안 된다는 표시다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/joint-update.png" aria-label="크게 보기 · 공동 상태를 그린 평면에서 수레 위치 평균은 0.40에서 0.20 m로, 표지 평균은 3.00에서 3.10 m로 이동한다."><img src="/assets/slam/joint-update.png" alt="공동 상태를 그린 평면에서 수레 위치 평균은 0.40에서 0.20 m로, 표지 평균은 3.00에서 3.10 m로 이동한다." width="990" height="693" loading="lazy"></a><figcaption>윤곽은 마할라노비스 거리 1인 타원이다. 대각 점선 위의 모든 상태는 마지막 눈금 3.00 m를 정확히 예측한다. 한 눈금은 두 변수가 함께 평행이동하는 방향을 구별하지 못한다.</figcaption></figure>

**중간 위치는 어떻게 될까?** 이 필터가 시각 1에 보고한 값은 2.00 m였다. 현재 상태 벡터에는 x₁이 없으므로 마지막 갱신에서 옛 보고값을 다시 출력하지 않는다. 과거 위치까지 다시 추정하려면 그 위치를 상태로 보관하거나 평활기를 쓴다. 이 예의 운동·관측식은 선형이어서 EKF의 선형화가 정확하다. 일반 거리·방향 센서에서는 아래처럼 야코비안이 현재 위치에 따라 달라진다.

### 실제 거리·방향 눈금을 선형화하는 두 행
{: #ekf-jacobian}

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>H</mi><mi>j</mi></msub><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mo>&#x02212;</mo><mi>a</mi><mo>&#x0002F;</mo><mi>r</mi></mtd><mtd><mo>&#x02212;</mo><mi>b</mi><mo>&#x0002F;</mo><mi>r</mi></mtd><mtd><mn>0</mn></mtd><mtd><mi>a</mi><mo>&#x0002F;</mo><mi>r</mi></mtd><mtd><mi>b</mi><mo>&#x0002F;</mo><mi>r</mi></mtd></mtr><mtr><mtd><mi>b</mi><mo>&#x0002F;</mo><mi>q</mi></mtd><mtd><mo>&#x02212;</mo><mi>a</mi><mo>&#x0002F;</mo><mi>q</mi></mtd><mtd><mo>&#x02212;</mo><mn>1</mn></mtd><mtd><mo>&#x02212;</mo><mi>b</mi><mo>&#x0002F;</mo><mi>q</mi></mtd><mtd><mi>a</mi><mo>&#x0002F;</mo><mi>q</mi></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>q</mi><mo>&#x0003D;</mo><msup><mi>a</mi><mn>2</mn></msup><mo>&#x0002B;</mo><msup><mi>b</mi><mn>2</mn></msup><mo>&#x0002C;</mo><mspace width="1em" /><mi>r</mi><mo>&#x0003D;</mo><msqrt><mi>q</mi></msqrt></mrow><annotation encoding="application/x-tex">H_j=\begin&#123;bmatrix}-a/r&amp;-b/r&amp;0&amp;a/r&amp;b/r\\ b/q&amp;-a/q&amp;-1&amp;-b/q&amp;a/q\end&#123;bmatrix},\quad q=a^2+b^2,\quad r=\sqrt q</annotation></semantics></math></div>

여기서 a=mⱼₓ−x, b=mⱼᵧ−y다. 열은 [로봇 x, 로봇 y, 방향 θ, 표지 x, 표지 y] 순서이고 다른 표지의 열은 0이다. 첫 행은 거리(m), 둘째 행은 방위각(rad)의 민감도다. 방위각의 위치 미분은 rad/m, θ 미분은 −1이다. r=0에서는 방위각이 정의되지 않는다. 거리와 방위각을 함께 쓰는 R의 대각은 각각 m², rad²라 두 잔차의 숫자를 그대로 제곱해 더할 수 없다.

표지가 로봇에서 (3,4) m 떨어져 있으면 r=5 m다. 로봇이 오른쪽으로 0.10 m 움직일 때 첫 행은 거리 변화 −0.060 m를 예측한다. 둘째 행은 방위각 변화 +(4/25)×0.10=+0.016 rad를 예측한다. 로봇도 표지도 함께 0.10 m 움직이면 두 열의 기여가 지워져 눈금 변화가 0이 된다. 아래에는 **이미 로봇과 지도가 상관된 상황**에서 갱신하는 별도의 예도 있다.

### 응용 · 지도와 로봇이 이미 상관되어 있을 때

문이 로봇 앞에 있고 로봇 위치는 2 m, 문 위치는 5 m로 예측했다. 예상 거리 3 m, 측정 거리 4 m이므로 잔차는 +1 m다. 관측식은 ‘문 위치 − 로봇 위치’이므로 H = [−1, 1]이다. 아래 숫자는 설명을 위해 정한 공분산이며 분산 단위는 m²다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>P</mi><mo>&#x02212;</mo></msup><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0.25</mn></mtd><mtd><mn>0.10</mn></mtd></mtr><mtr><mtd><mn>0.10</mn></mtd><mtd><mn>1.00</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>R</mi><mo>&#x0003D;</mo><mn>0.15</mn><mo>&#x0002C;</mo><mspace width="1em" /><mi>S</mi><mo>&#x0003D;</mo><mn>0.25</mn><mo>&#x0002B;</mo><mn>1.00</mn><mo>&#x02212;</mo><mn>2</mn><mo stretchy="false">&#x00028;</mo><mn>0.10</mn><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><mn>0.15</mn><mo>&#x0003D;</mo><mn>1.20</mn></mrow><annotation encoding="application/x-tex">P^-=\begin{bmatrix}0.25&amp;0.10\\0.10&amp;1.00\end{bmatrix},\quad R=0.15,\quad S=0.25+1.00-2(0.10)+0.15=1.20</annotation></semantics></math></div>

대각선의 0.25와 1.00은 로봇과 문의 분산, 0.10은 둘의 교차 공분산이다. 문의 위치에서 로봇의 위치를 빼므로 분산 합에 교차항 −2×0.10이 생긴다. 여기에 독립인 새 눈금 분산 0.15를 더한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>K</mi><mo>&#x0003D;</mo><mfrac><mrow><mn>1</mn></mrow><mrow><mn>1.20</mn></mrow></mfrac><mo>&#x0005B;</mo><mtable><mtr><mtd><mo>&#x02212;</mo><mn>0.15</mn></mtd></mtr><mtr><mtd><mn>0.90</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mo>&#x02212;</mo><mn>0.125</mn></mtd></mtr><mtr><mtd><mn>0.75</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><msup><mi>&#x003BC;</mi><mo>&#x0002B;</mo></msup><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>1.875</mn></mtd></mtr><mtr><mtd><mn>5.750</mn></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">K=\frac{1}{1.20}\begin{bmatrix}-0.15\\0.90\end{bmatrix}=\begin{bmatrix}-0.125\\0.75\end{bmatrix},\quad \mu^+=\begin{bmatrix}1.875\\5.750\end{bmatrix}</annotation></semantics></math></div>

이 예에서 K의 첫 행은 눈금 1 m당 로봇 위치 변화, 둘째 행은 문 위치 변화다. 관측 전 평균 [2,5] m에 두 보정량을 더한 값이 오른쪽의 μ⁺다.

로봇은 12.5 cm 뒤로, 더 불확실했던 문은 75 cm 앞으로 이동한다. 보정한 간격은 3.875 m다. **처음 보는 문**이라면 거리·방향을 현재 자세에서 지도 좌표로 변환해 새 상태를 만들고, 그때의 자세 오차가 새 문에도 전달되도록 교차 공분산을 초기화한다. 랜드마크 N개를 모두 유지하는 고전 밀집 EKF는 공분산 저장 공간과 일반적인 한 번의 관측 갱신 비용이 N² 규모로 커진다. [FastSLAM 원 논문의 EKF 비교](https://robots.stanford.edu/papers/montemerlo.fastslam-tr.pdf)

### 처음 보는 표지에는 어떤 공분산을 붙일까?

평면 로봇의 자세가 (x,y,θ)이고 거리 r와 방위각 β로 새 점을 얻었다고 하자. 각도 합 α=θ+β는 세계 좌표에서 본 광선 방향이다. 전체 기존 상태를 s, 측정 둘을 z=(r,β)라 쓰면 지도에 넣을 점과 새 공동 공분산은 다음과 같다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>m</mi><mrow><mi mathvariant="normal">n</mi><mi mathvariant="normal">e</mi><mi mathvariant="normal">w</mi></mrow></msub><mo>&#x0003D;</mo><mi>g</mi><mo stretchy="false">&#x00028;</mo><mi>s</mi><mo>&#x0002C;</mo><mi>z</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mi>x</mi><mo>&#x0002B;</mo><mi>r</mi><mi>cos</mi><mi>&#x003B1;</mi></mtd></mtr><mtr><mtd><mi>y</mi><mo>&#x0002B;</mo><mi>r</mi><mi>sin</mi><mi>&#x003B1;</mi></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>P</mi><mrow><mi mathvariant="normal">a</mi><mi mathvariant="normal">u</mi><mi mathvariant="normal">g</mi></mrow></msub><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mi>P</mi></mtd><mtd><mi>P</mi><msubsup><mi>G</mi><mi>s</mi><mi>T</mi></msubsup></mtd></mtr><mtr><mtd><msub><mi>G</mi><mi>s</mi></msub><mi>P</mi></mtd><mtd><msub><mi>G</mi><mi>s</mi></msub><mi>P</mi><msubsup><mi>G</mi><mi>s</mi><mi>T</mi></msubsup><mo>&#x0002B;</mo><msub><mi>G</mi><mi>z</mi></msub><mi>R</mi><msubsup><mi>G</mi><mi>z</mi><mi>T</mi></msubsup></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">m_&#123;\rm new}=g(s,z)=\begin&#123;bmatrix}x+r\cos\alpha\\y+r\sin\alpha\end&#123;bmatrix},\qquad P_&#123;\rm aug}=\begin&#123;bmatrix}P&amp;PG_s^T\\G_s P&amp;G_s P G_s^T+G_z R G_z^T\end&#123;bmatrix}</annotation></semantics></math></div>

P는 관측 전의 전체 상태 공분산, R은 거리·방위각 잡음의 공분산이다. Gₛ는 g를 기존 상태로, Gz는 새 눈금으로 미분한 행렬이다. 오른쪽 아래의 첫 항은 기존 자세가 흔들려 점이 움직이는 양, 둘째 항은 센서 자체의 잡음이 전달된 양이다. 왼쪽 아래와 오른쪽 위에 공분산이 생기는 것은 새 점을 놓을 때 같은 로봇 좌표를 사용했기 때문이다. 측정 잡음과 기존 상태 오차가 독립이라는 가정에서 얻은 일차 근사다.

수레가 정면의 5 m 표지를 보고 방향각에만 표준편차 2°가 있다고 하자. 미터 단위의 옆 방향 표준편차는 일차적으로 5×(2π/180)≈0.175 m다. 거리를 정확히 읽어도 방향각에서 이만큼의 불확실성이 넘어온다. 같은 첫 관측을 초기화 직후 ‘새로운 재관측’으로 한 번 더 넣으면 지도점에 실제보다 많은 확신을 주게 된다. [가우시안의 공분산 전파](/state-estimation/07/) · [EKF-SLAM의 공동 상태](https://doi.org/10.1109/MRA.2006.1638022)

## Graph SLAM · 돌아온 문 하나가 중간 경로를 어떻게 고칠까?
{: #graph}

그래프에서는 **노드**가 추정할 자세나 랜드마크이고, **팩터**가 여러 변수 사이의 측정 관계다. 연속 두 자세 사이의 이동량은 짧은 연결이고, 출발할 때 본 문을 돌아와 다시 확인하면 멀리 떨어진 두 시각 사이에 **루프 제약**이 생긴다. 자세만 노드로 두는 포즈 그래프는 랜드마크까지 함께 두는 팩터 그래프의 한 경우다. [Thrun과 Montemerlo의 GraphSLAM](https://robots.stanford.edu/papers/thrun.graphslam.html)

Tᵢ가 시각 i의 로봇 좌표를 세계 좌표로 보내는 강체변환이라면, Tᵢ⁻¹Tⱼ는 두 자세로부터 예측한 상대변환이다. Zᵢⱼ는 같은 방향으로 정의한 상대변환 측정값이다. 다음 잔차는 둘이 일치할 때 0이다. Log는 남은 회전·이동 차이를 작은 좌표 벡터로 옮긴다. Ω는 잔차 좌표에서 나타낸 측정 공분산의 역행렬이고 ρ는 큰 오차의 영향력을 제한할 수 있는 손실 함수다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>e</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo>&#x0003D;</mo><mo>Log</mo><mo stretchy="false">&#x00028;</mo><msubsup><mi>Z</mi><mrow><mi>i</mi><mi>j</mi></mrow><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msubsup><mi>T</mi><mi>i</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mi>T</mi><mi>j</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msup><mi>T</mi><mo>&#x0002A;</mo></msup><mo>&#x0003D;</mo><msub><mo>argmin</mo><mi>T</mi></msub><munder><mo>&#x02211;</mo><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo>&#x0002C;</mo><mi>j</mi><mo stretchy="false">&#x00029;</mo></mrow></munder><mi>&#x003C1;</mi><mo stretchy="false">&#x00028;</mo><msubsup><mi>e</mi><mrow><mi>i</mi><mi>j</mi></mrow><mi>T</mi></msubsup><msub><mi>&#x003A9;</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><msub><mi>e</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">e_{ij}=\operatorname{Log}(Z_{ij}^{-1}T_i^{-1}T_j),\qquad T^*=\operatorname{argmin}_T\sum_{(i,j)}\rho(e_{ij}^T\Omega_{ij}e_{ij})</annotation></semantics></math></div>

eᵢⱼ는 상대 자세의 오차 벡터, T*는 비용을 가장 작게 하는 자세들의 집합이다. Ωᵢⱼ는 거리(m)와 각도(rad)의 혼합 잔차를 그 불확실성에 맞춰 가중한다. ρ를 항등함수로 두면 보통의 가중 최소제곱이다.

상대 측정만으로는 지도 전체를 함께 옮기거나 돌려도 비용이 같다. 첫 자세를 고정해 기준을 잡고, 현재 궤적에서 잔차를 선형화한다. 가우스–뉴턴 한 단계는 아래 식의 증분 δ를 구해 자세에 합성하는 과정이다. J는 잔차의 야코비안, W는 측정 가중치다. 관련된 노드에만 미분값이 생겨 큰 문제에서도 희소 행렬 구조를 이용할 수 있다. [Grisetti 등의 그래프 SLAM 튜토리얼](https://mediawiki.isr.tecnico.ulisboa.pt/images/1/12/A_Tutorial_on_Graph-Based_SLAM.pdf)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo stretchy="false">&#x00028;</mo><msup><mi>J</mi><mi>T</mi></msup><mi>W</mi><mi>J</mi><mo stretchy="false">&#x00029;</mo><mi>&#x003B4;</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><msup><mi>J</mi><mi>T</mi></msup><mi>W</mi><mi>e</mi></mrow><annotation encoding="application/x-tex">(J^TWJ)\delta=-J^TWe</annotation></semantics></math></div>

e는 현재 모든 잔차를 쌓은 벡터이고 e+Jδ는 증분 δ를 적용했을 때의 일차 예측이다. W의 블록에는 정보행렬을 두고, 강건 손실을 쓰면 현재 잔차에서 정한 가중치도 반영한다. JᵀWJ는 어느 방향을 얼마나 제약하는지 나타낸다.

### 같은 주행 ② · 네 눈금의 오차를 과거 자세까지 나누기
{: #graph-corridor}

이번에는 출발점을 고정한 채 x₁, x₂, m을 모두 남긴다. 첫 눈금으로 만든 지도를 확정값으로 고정하면 EKF에 넣은 것과 다른 문제가 된다. 바퀴 두 번, 표지 두 번을 각각 **한 번씩** 팩터로 넣어 앞과 같은 자료를 사용한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>A</mi><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>1</mn></mtd><mtd><mn>0</mn></mtd><mtd><mn>0</mn></mtd></mtr><mtr><mtd><mo>&#x02212;</mo><mn>1</mn></mtd><mtd><mn>1</mn></mtd><mtd><mn>0</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd><mtd><mn>0</mn></mtd><mtd><mn>1</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd><mtd><mo>&#x02212;</mo><mn>1</mn></mtd><mtd><mn>1</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>b</mi><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>2.00</mn></mtd></mtr><mtr><mtd><mo>&#x02212;</mo><mn>1.60</mn></mtd></mtr><mtr><mtd><mn>3.00</mn></mtd></mtr><mtr><mtd><mn>3.00</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>&#x003BE;</mi><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msub><mi>x</mi><mn>1</mn></msub></mtd></mtr><mtr><mtd><msub><mi>x</mi><mn>2</mn></msub></mtd></mtr><mtr><mtd><mi>m</mi></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">A=\begin&#123;bmatrix}1&amp;0&amp;0\\-1&amp;1&amp;0\\0&amp;0&amp;1\\0&amp;-1&amp;1\end&#123;bmatrix},\quad b=\begin&#123;bmatrix}2.00\\-1.60\\3.00\\3.00\end&#123;bmatrix},\quad \xi=\begin&#123;bmatrix}x_1\\x_2\\m\end&#123;bmatrix}</annotation></semantics></math></div>

A의 각 행은 순서대로 ‘x₁’, ‘x₂−x₁’, ‘m’, ‘m−x₂’를 계산한다. b는 네 측정값(m), ξ는 세 미지수(m)다. 잔차 e=Aξ−b는 여기서는 **예측−관측**으로 쓴다. EKF의 혁신과 부호가 반대지만 각 유도 안에서 일관되게 쓰면 같은 해가 나온다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mover accent="true"><mi>&#x003BE;</mi><mo>&#x0005E;</mo></mover><mo>&#x0003D;</mo><msub><mo>argmin</mo><mrow><mi>&#x003BE;</mi></mrow></msub><munderover><mo>&#x02211;</mo><mrow><mi>i</mi><mo>&#x0003D;</mo><mn>1</mn></mrow><mrow><mn>4</mn></mrow></munderover><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>A</mi><mi>i</mi></msub><mi>&#x003BE;</mi><mo>&#x02212;</mo><msub><mi>b</mi><mi>i</mi></msub><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msubsup><mi>&#x003C3;</mi><mi>i</mi><mn>2</mn></msubsup></mrow></mfrac><mo>&#x0002C;</mo><mspace width="2em" /><msup><mi>A</mi><mi>T</mi></msup><mi>W</mi><mi>A</mi><mover accent="true"><mi>&#x003BE;</mi><mo>&#x0005E;</mo></mover><mo>&#x0003D;</mo><msup><mi>A</mi><mi>T</mi></msup><mi>W</mi><mi>b</mi></mrow><annotation encoding="application/x-tex">\hat\xi=\operatorname&#123;argmin}_&#123;\xi}\sum_&#123;i=1}^&#123;4}\frac&#123;(A_i\xi-b_i)^2}&#123;\sigma_i^2},\qquad A^TWA\hat\xi=A^TWb</annotation></semantics></math></div>

Aᵢ는 i번째 행, σᵢ는 그 눈금의 표준편차(m), W는 대각에 1/σᵢ²를 둔 정보행렬(m⁻²)이다. 각 항은 잔차를 자기 표준편차 단위로 표현한 뒤 제곱한다. 미분해 0으로 놓으면 오른쪽 정규방정식이 된다. 이번에는 네 분산이 같아 공통 인자 25를 양변에서 지울 수 있다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>2</mn></mtd><mtd><mo>&#x02212;</mo><mn>1</mn></mtd><mtd><mn>0</mn></mtd></mtr><mtr><mtd><mo>&#x02212;</mo><mn>1</mn></mtd><mtd><mn>2</mn></mtd><mtd><mo>&#x02212;</mo><mn>1</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd><mtd><mo>&#x02212;</mo><mn>1</mn></mtd><mtd><mn>2</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mover accent="true"><mi>&#x003BE;</mi><mo>&#x0005E;</mo></mover><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>3.60</mn></mtd></mtr><mtr><mtd><mo>&#x02212;</mo><mn>4.60</mn></mtd></mtr><mtr><mtd><mn>6.00</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><mover accent="true"><mi>&#x003BE;</mi><mo>&#x0005E;</mo></mover><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>1.90</mn></mtd></mtr><mtr><mtd><mn>0.20</mn></mtd></mtr><mtr><mtd><mn>3.10</mn></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">\begin&#123;bmatrix}2&amp;-1&amp;0\\-1&amp;2&amp;-1\\0&amp;-1&amp;2\end&#123;bmatrix}\hat\xi=\begin&#123;bmatrix}3.60\\-4.60\\6.00\end&#123;bmatrix},\qquad \hat\xi=\begin&#123;bmatrix}1.90\\0.20\\3.10\end&#123;bmatrix}</annotation></semantics></math></div>

첫 행은 2x₁−x₂=3.60이고 셋째 행은 −x₂+2m=6.00이다. 둘에서 x₁과 m을 x₂로 표현해 가운데 행에 대입하면 x₂=0.20 m가 나온다. 각 눈금에 해를 다시 넣어 보면 예측−관측 잔차는 −0.10, −0.10, +0.10, −0.10 m다. 한 잔차를 억지로 0으로 만들지 않아도 네 개가 함께 가장 잘 맞는 해다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/factor-chain.png" aria-label="크게 보기 · 공통 주행의 두 바퀴 눈금과 두 표지 눈금이 네 팩터를 이루고, 마지막 프레임의 관측이 과거 자세와 같은 표지를 연결한다."><img src="/assets/slam/factor-chain.png" alt="공통 주행의 두 바퀴 눈금과 두 표지 눈금이 네 팩터를 이루고, 마지막 프레임의 관측이 과거 자세와 같은 표지를 연결한다." width="1138" height="594" loading="lazy"></a><figcaption>원은 위치 변수, 작은 사각형은 측정 팩터다. x₀를 고정했기 때문에 위치 원점이 정해진다. 두 번의 표지 관측이 같은 m에 걸려 궤적에 고리가 생긴다.</figcaption></figure>

**두 결과가 왜 일치할까?** 독립 가우시안 잡음, 동일한 선형 모델, 동일한 기준점과 대응을 사용했다. 이 조건에서 사후분포는 하나의 가우시안이고 평균과 최빈값이 같다. 그래프 해의 [x₂,m]을 꺼내면 앞의 필터와 평균뿐 아니라 주변 공분산까지 일치한다. 그래프는 과거 x₁도 2.00 m에서 1.90 m로 고친다. 비선형 주행에서 오래된 관측을 새 자세에서 다시 선형화하거나 다른 강건 손실을 쓰면 이러한 수치 일치를 보장할 수 없다. **과거 자세를 얼마 동안 보관하는지**가 실제 구현을 비교할 때 중요한 이유다.

### 표지를 없애도 재방문 정보는 남는다
{: #landmark-elimination}

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo stretchy="false">&#x00028;</mo><mi>m</mi><mo>&#x02212;</mo><msub><mi>z</mi><mn>0</mn></msub><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup><mo>&#x0002B;</mo><mo stretchy="false">&#x00028;</mo><mi>m</mi><mo>&#x02212;</mo><msub><mi>x</mi><mn>2</mn></msub><mo>&#x02212;</mo><msub><mi>z</mi><mn>2</mn></msub><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup><mo>&#x0003D;</mo><mn>2</mn><msup><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><mi>m</mi><mo>&#x02212;</mo><mfrac><mrow><msub><mi>z</mi><mn>0</mn></msub><mo>&#x0002B;</mo><msub><mi>x</mi><mn>2</mn></msub><mo>&#x0002B;</mo><msub><mi>z</mi><mn>2</mn></msub></mrow><mrow><mn>2</mn></mrow></mfrac><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow><mn>2</mn></msup><mo>&#x0002B;</mo><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>2</mn></msub><mo>&#x0002B;</mo><msub><mi>z</mi><mn>2</mn></msub><mo>&#x02212;</mo><msub><mi>z</mi><mn>0</mn></msub><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><mn>2</mn></mrow></mfrac></mrow><annotation encoding="application/x-tex">(m-z_0)^2+(m-x_2-z_2)^2=2\left(m-\frac&#123;z_0+x_2+z_2}&#123;2}\right)^2+\frac&#123;(x_2+z_2-z_0)^2}&#123;2}</annotation></semantics></math></div>

동일 분산인 두 표지 팩터에서 m에 대해 완전제곱을 만들었다. z₀와 z₂는 출발과 귀환 시의 상대 눈금(m)이다. 첫 항이 최소가 되는 m을 대입하면 두 번째 항만 남는다. 따라서 자세만의 그래프에서는 x₂−x₀=z₀−z₂=0 m라는 상대 측정으로 같은 정보를 표현할 수 있다. 독립 오차 둘을 뺐으므로 이 제약의 분산은 0.04+0.04=0.08 m²다. 원래 두 팩터와 여기서 얻은 루프를 동시에 넣으면 같은 자료를 두 번 세게 된다. 아래의 별도 포즈 그래프 예에서는 루프를 독립 측정으로 직접 받는다.

### 응용 · 자세만 남긴 그래프에서 루프를 직접 측정할 때

직선 위에서 첫 위치는 0, 이동량은 차례로 +2 m, −1 m다. 누적하면 중간은 2 m, 마지막은 1 m다. 재방문 측정은 ‘마지막 위치가 출발점과 같다’고 말한다. 세 측정의 독립적인 오차 분산을 같게 두면 비용은 다음과 같다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>E</mi><mo>&#x0003D;</mo><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x02212;</mo><mn>2</mn><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup><mo>&#x0002B;</mo><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>2</mn></msub><mo>&#x02212;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x0002B;</mo><mn>1</mn><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup><mo>&#x0002B;</mo><msubsup><mi>x</mi><mn>2</mn><mn>2</mn></msubsup></mrow><annotation encoding="application/x-tex">E=(x_1-2)^2+(x_2-x_1+1)^2+x_2^2</annotation></semantics></math></div>

세 괄호는 첫 이동, 둘째 이동, 귀환 제약의 예측−관측 잔차(m)다. 공통 분산의 역수를 생략해도 최솟값의 위치는 같다. 이 포즈 그래프 예는 앞의 공통 주행과 다른 측정 세트를 쓴다.

두 변수로 각각 미분해 0으로 놓으면 2x₁ − x₂ = 3, −x₁ + 2x₂ = −1이다. 해는 **중간 5/3 m, 마지막 1/3 m**다. 세 잔차의 절댓값이 각각 1/3 m가 된다. 루프 측정을 더 정밀하게 설정하면 마지막 위치는 0에 더 가까워진다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/loop-correction.png" aria-label="크게 보기 · 세 위치를 이은 그래프. 재방문 측정을 추가하면 마지막 위치는 1 m에서 0.33 m로, 중간 위치도 2 m에서 1.67 m로 바뀐다."><img src="/assets/slam/loop-correction.png" alt="세 위치를 이은 그래프. 재방문 측정을 추가하면 마지막 위치는 1 m에서 0.33 m로, 중간 위치도 2 m에서 1.67 m로 바뀐다." width="1093" height="625" loading="lazy"></a><figcaption>이 별도 예에서는 이동 두 개와 루프 측정 하나를 같은 분산으로 놓았다. 마지막 위치만 출발점에 붙이지 않고 중간 자세까지 함께 고친다.</figcaption></figure>

복도처럼 문이 반복되는 곳에서는 **후보 검색 → 실제 기하 검증 → 루프 제약 추가**의 순서가 중요하다. 틀린 문을 매우 정밀한 제약으로 넣으면 최적화도 그 문에 맞춰 지도 전체를 휠 수 있다. [Zhang 등의 리뷰, §2 루프 폐쇄 검출](https://doi.org/10.1111/phor.12497)

## Visual SLAM · 카메라에서는 무엇을 오차로 삼을까?
{: #visual}

**특징점 방식.** 첫 영상에서 문틀 모서리를 찾아 다음 영상과 대응시킨다. 충분한 시점 차이가 있는 대응점으로 3D 위치를 삼각측량하고, 이미 만든 3D 점은 현재 영상에 다시 투영해 카메라 자세를 구한다. 중요한 영상을 키프레임으로 남긴 뒤 여러 자세와 지도점을 함께 고치는 계산이 **번들 조정(BA)**이다. ORB-SLAM3는 카메라 구성에 따라 단안·스테레오·RGB-D를 지원하고, 장소를 다시 인식해 지도를 보정하거나 연결할 수 있다. [ORB-SLAM3 원 논문](https://arxiv.org/abs/2007.11898)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003C0;</mi><mo stretchy="false">&#x00028;</mo><mi>X</mi><mo>&#x0002C;</mo><mi>Y</mi><mo>&#x0002C;</mo><mi>Z</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msub><mi>f</mi><mi>x</mi></msub><mi>X</mi><mo>&#x0002F;</mo><mi>Z</mi><mo>&#x0002B;</mo><msub><mi>c</mi><mi>x</mi></msub></mtd></mtr><mtr><mtd><msub><mi>f</mi><mi>y</mi></msub><mi>Y</mi><mo>&#x0002F;</mo><mi>Z</mi><mo>&#x0002B;</mo><msub><mi>c</mi><mi>y</mi></msub></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo>&#x0003D;</mo><msub><mi>u</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo>&#x02212;</mo><mi>&#x003C0;</mi><mo stretchy="false">&#x00028;</mo><msubsup><mi>T</mi><mi>i</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mi>m</mi><mi>j</mi></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">\pi(X,Y,Z)=\begin{bmatrix}f_xX/Z+c_x\\f_yY/Z+c_y\end{bmatrix},\qquad r_{ij}=u_{ij}-\pi(T_i^{-1}m_j)</annotation></semantics></math></div>

X,Y,Z는 카메라에서 본 점의 좌표(m)이고 Z는 양의 광축 깊이다. fₓ,fᵧ는 픽셀 단위 초점거리, cₓ,cᵧ는 주점(px)이다. Tᵢ⁻¹가 세계 지도점 mⱼ를 카메라로 옮기며 π가 이를 픽셀로 투영한다. rᵢⱼ는 관측 픽셀에서 예측 픽셀을 뺀 2차원 벡터다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo stretchy="false">&#x00028;</mo><msup><mi>T</mi><mo>&#x0002A;</mo></msup><mo>&#x0002C;</mo><msup><mi>M</mi><mo>&#x0002A;</mo></msup><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><msub><mo>argmin</mo><mrow><mi>T</mi><mo>&#x0002C;</mo><mi>M</mi></mrow></msub><munder><mo>&#x02211;</mo><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo>&#x0002C;</mo><mi>j</mi><mo stretchy="false">&#x00029;</mo></mrow></munder><mi>&#x003C1;</mi><mo stretchy="false">&#x00028;</mo><msubsup><mi>r</mi><mrow><mi>i</mi><mi>j</mi></mrow><mi>T</mi></msubsup><msub><mi>&#x003A9;</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><msub><mi>r</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">(T^*,M^*)=\operatorname{argmin}_{T,M}\sum_{(i,j)}\rho(r_{ij}^T\Omega_{ij}r_{ij})</annotation></semantics></math></div>

별표 붙은 T와 M은 최적화한 키프레임 자세와 지도점이다. 합은 실제로 대응이 있었던 (프레임 i, 점 j) 쌍만 돈다. Ωᵢⱼ는 픽셀 잔차 공분산의 역행렬(px⁻²)이며 ρ는 잘못 맞춘 특징 하나의 영향력을 줄일 수 있다.

여기서 Tᵢ는 카메라→세계 변환, mⱼ는 세계 좌표의 지도점, uᵢⱼ는 영상에서 찾은 픽셀이다. f는 픽셀 단위 초점거리, c는 주점이다. 예를 들어 fₓ = 400, cₓ = 320이고 카메라 좌표에서 X = 1 m, Z = 4 m이면 예상 가로 위치는 **420 px**다. 관측이 423 px라면 가로 재투영 잔차는 **3 px**다. 보정된 스테레오에서는 알려진 기선 B와 시차 d로 깊이 Z = fₓB/d를 얻는다. 일반 단안 영상만 쓰면 장면과 이동 길이를 같은 비율로 늘려도 투영이 같아 실제 미터 척도를 결정하기 어렵다.

### 같은 주행 ③ · 같은 표지를 픽셀로 보면 무엇이 달라질까?
{: #visual-corridor}

카메라는 벽을 정면으로 보고 수레는 영상의 가로축과 평행하게 움직인다. 회전은 고정, 렌즈 왜곡은 보정했고, 이 실험에서만 **표지의 광축 깊이 Z=12 m를 정확히 안다**고 두자. 가로 초점거리 fₓ=240 px, 주점 cₓ=320 px다. 그러면 수레와 표지의 가로 간격 1 m가 영상에서 20 px에 해당한다. 공통 기록의 +3.00 m 두 개를 이제 380 px 두 개로 표현한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mover accent="true"><mi>u</mi><mo>&#x0005E;</mo></mover><mi>k</mi></msub><mo>&#x0003D;</mo><msub><mi>c</mi><mi>x</mi></msub><mo>&#x0002B;</mo><mfrac><mrow><msub><mi>f</mi><mi>x</mi></msub></mrow><mrow><mi>Z</mi></mrow></mfrac><mo stretchy="false">&#x00028;</mo><mi>m</mi><mo>&#x02212;</mo><msub><mi>x</mi><mi>k</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msubsup><mi>r</mi><mi>k</mi><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">x</mi></mrow></msubsup><mo>&#x0003D;</mo><msubsup><mi>u</mi><mi>k</mi><mrow><mi mathvariant="normal">o</mi><mi mathvariant="normal">b</mi><mi mathvariant="normal">s</mi></mrow></msubsup><mo>&#x02212;</mo><msub><mover accent="true"><mi>u</mi><mo>&#x0005E;</mo></mover><mi>k</mi></msub><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>&#x003C3;</mi><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">x</mi></mrow></msub><mo>&#x0003D;</mo><mfrac><mrow><msub><mi>f</mi><mi>x</mi></msub></mrow><mrow><mi>Z</mi></mrow></mfrac><msub><mi>&#x003C3;</mi><mi>z</mi></msub><mo>&#x0003D;</mo><mn>4</mn><mtext>&#x000A0;</mtext><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">x</mi></mrow></mrow><annotation encoding="application/x-tex">\hat u_k=c_x+\frac&#123;f_x}&#123;Z}(m-x_k),\qquad r_k^&#123;\rm px}=u_k^&#123;\rm obs}-\hat u_k,\qquad \sigma_&#123;\rm px}=\frac&#123;f_x}&#123;Z}\sigma_z=4\ &#123;\rm px}</annotation></semantics></math></div>

ûₖ는 예상 픽셀, uₖᵒᵇˢ는 검출한 모서리 픽셀이다. fₓ/Z는 20 px/m, σz는 앞의 상대 가로 눈금 표준편차 0.20 m다. 같은 센서 정보를 다른 단위로 쓰고 있으므로 표준편차도 4 px로 바꾼다. 여기의 u는 픽셀이며 공통 기록 표의 바퀴 입력 uₖ와 역할이 다르다.

바퀴만 반영한 마지막 위치는 0.40 m이고 표지 추정은 3.00 m다. 따라서 예상 픽셀은 320+20×2.60=372 px다. 실제 모서리가 380 px에 있어 혁신은 +8 px다. 필터에서는 측정 행을 [−20,20] px/m로 바꾸고 R=16 px²를 쓴다. 혁신 분산은 20²×0.16=64 px², 이득은 [−0.025,0.0125]ᵀ m/px다. 8 px를 곱하면 위치 보정은 **−0.20 m, +0.10 m**로 앞 절과 같다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msubsup><mi>u</mi><mi>k</mi><mrow><mi mathvariant="normal">o</mi><mi mathvariant="normal">b</mi><mi mathvariant="normal">s</mi></mrow></msubsup><mo>&#x02212;</mo><msub><mover accent="true"><mi>u</mi><mo>&#x0005E;</mo></mover><mi>k</mi></msub><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msubsup><mi>&#x003C3;</mi><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">x</mi></mrow><mn>2</mn></msubsup></mrow></mfrac><mo>&#x0003D;</mo><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>z</mi><mi>k</mi></msub><mo>&#x02212;</mo><mo stretchy="false">&#x00028;</mo><mi>m</mi><mo>&#x02212;</mo><msub><mi>x</mi><mi>k</mi></msub><mo stretchy="false">&#x00029;</mo><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msubsup><mi>&#x003C3;</mi><mi>z</mi><mn>2</mn></msubsup></mrow></mfrac></mrow><annotation encoding="application/x-tex">\frac&#123;(u_k^&#123;\rm obs}-\hat u_k)^2}&#123;\sigma_&#123;\rm px}^2}=\frac&#123;(z_k-(m-x_k))^2}&#123;\sigma_z^2}</annotation></semantics></math></div>

왼쪽은 픽셀 잔차를 픽셀 분산으로 나눈 비용, 오른쪽은 가로 거리 잔차를 거리 분산으로 나눈 비용이다. 분자와 분모에 같은 축척의 제곱이 들어가 약분된다. 두 픽셀을 쓰는 그래프에도 바퀴 팩터를 그대로 두면 해는 다시 [1.90, 0.20, 3.10] m다. 최종 예측은 출발 프레임 382 px, 마지막 프레임 378 px가 되어 각각 관측에서 2 px씩 어긋난다. 그것이 바퀴 눈금까지 포함한 최적의 절충점이다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/pixel-reprojection.png" aria-label="크게 보기 · 같은 표지가 첫 영상과 마지막 영상에서 모두 380 px에 잡혔다. 마지막 프레임 예측은 보정 전 372 px에서 보정 후 378 px로 이동한다."><img src="/assets/slam/pixel-reprojection.png" alt="같은 표지가 첫 영상과 마지막 영상에서 모두 380 px에 잡혔다. 마지막 프레임 예측은 보정 전 372 px에서 보정 후 378 px로 이동한다." width="1039" height="552" loading="lazy"></a><figcaption>점의 좌우는 영상의 가로 픽셀 좌표다. 재투영 잔차는 관측한 픽셀과 현재 자세·지도가 예측한 픽셀 사이의 거리이며, 깊이 오차 그 자체가 아니다.</figcaption></figure>

**깊이를 모르면 풀 수 있는 문제가 달라진다.** 단안 카메라로 회전 없이 두 위치에서 같은 점을 봤을 때 픽셀 이동량의 크기는 d=fₓB/Z다. B는 두 카메라 중심 사이 가로 이동(m), Z는 점 깊이(m)다. d=10 px, fₓ=240 px라면 (B,Z)=(0.50,12)와 (1.00,24)가 같은 두 영상을 설명할 수 있다. 실제 길이를 읽으려면 알려진 스테레오 기선, 깊이 센서, 보정된 바퀴 이동 등 추가 정보가 필요하다. 순수 회전은 픽셀을 움직여도 삼각측량에 쓸 기선을 만들지 않는다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/scale-depth.png" aria-label="크게 보기 · 단안 영상에서 10 px 시차를 똑같이 만드는 기선과 깊이의 조합이 한 직선 위에 있다. 기선 길이가 알려져야 특정 깊이를 고를 수 있다."><img src="/assets/slam/scale-depth.png" alt="단안 영상에서 10 px 시차를 똑같이 만드는 기선과 깊이의 조합이 한 직선 위에 있다. 기선 길이가 알려져야 특정 깊이를 고를 수 있다." width="1270" height="577" loading="lazy"></a><figcaption>왼쪽의 두 점은 같은 픽셀 이동량을 만든다. 오른쪽은 기선 0.50 m를 아는 경우다. 10±1 px를 깊이로 바꾸면 약 10.91~13.33 m로 비대칭 구간이 생긴다.</figcaption></figure>

실제 번들 조정에서는 깊이와 회전까지 미지수여서 투영식이 비선형이다. 여러 키프레임에 걸친 대응을 잡고, 현재 지도점과 자세에서 재투영하고, 잔차를 선형화한 뒤 둘을 함께 고친다. 점들이 적은 영상이나 시차가 아주 작은 장면에서는 픽셀을 잘 맞혀도 깊이가 크게 달라질 수 있다. **카메라 관측을 EKF로 처리한 MonoSLAM과 키프레임·지도점의 최적화를 사용하는 ORB-SLAM3는 모두 Visual SLAM이다.** [Davison 등의 MonoSLAM](https://www.doc.ic.ac.uk/~ajd/Publications/davison_etal_pami2007.pdf) · [Campos 등의 ORB-SLAM3](https://arxiv.org/abs/2007.11898)

### 깊이도 미지수라면 · 두 픽셀로 삼각측량 한 단계 풀기
{: #triangulation}

앞의 픽셀 예에서는 깊이를 고정했다. 이번에는 같은 표지를 보는 평행한 두 보정 카메라 사이의 기선 B=0.50 m만 알고 깊이는 모른다. 왼쪽 카메라 원점 기준으로 점의 좌표를 (X,Z)라 두자. 가로 픽셀 관측은 왼쪽 380, 오른쪽 370이다. 초점거리 240 px와 주점 320 px는 앞과 같다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>h</mi><mo stretchy="false">&#x00028;</mo><mi>X</mi><mo>&#x0002C;</mo><mi>Z</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msub><mi>c</mi><mi>x</mi></msub><mo>&#x0002B;</mo><msub><mi>f</mi><mi>x</mi></msub><mi>X</mi><mo>&#x0002F;</mo><mi>Z</mi></mtd></mtr><mtr><mtd><msub><mi>c</mi><mi>x</mi></msub><mo>&#x0002B;</mo><msub><mi>f</mi><mi>x</mi></msub><mo stretchy="false">&#x00028;</mo><mi>X</mi><mo>&#x02212;</mo><mi>B</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002F;</mo><mi>Z</mi></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>J</mi><mi>h</mi></msub><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msub><mi>f</mi><mi>x</mi></msub><mo>&#x0002F;</mo><mi>Z</mi></mtd><mtd><mo>&#x02212;</mo><msub><mi>f</mi><mi>x</mi></msub><mi>X</mi><mo>&#x0002F;</mo><msup><mi>Z</mi><mn>2</mn></msup></mtd></mtr><mtr><mtd><msub><mi>f</mi><mi>x</mi></msub><mo>&#x0002F;</mo><mi>Z</mi></mtd><mtd><mo>&#x02212;</mo><msub><mi>f</mi><mi>x</mi></msub><mo stretchy="false">&#x00028;</mo><mi>X</mi><mo>&#x02212;</mo><mi>B</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002F;</mo><msup><mi>Z</mi><mn>2</mn></msup></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">h(X,Z)=\begin&#123;bmatrix}c_x+f_xX/Z\\c_x+f_x(X-B)/Z\end&#123;bmatrix},\qquad J_h=\begin&#123;bmatrix}f_x/Z&amp;-f_xX/Z^2\\f_x/Z&amp;-f_x(X-B)/Z^2\end&#123;bmatrix}</annotation></semantics></math></div>

h는 두 영상의 예상 픽셀, Jₕ의 두 열은 각각 점의 가로 위치와 깊이를 1 m 바꿀 때 픽셀이 변하는 비율(px/m)이다. 초기값 (2.80,14.00) m에서는 예측이 (368.00,359.43) px, 관측−예측 잔차가 (12.00,10.57) px다. 선형식 JₕΔ≈관측−h를 풀면 ΔX=+0.233 m, ΔZ=−2.333 m다. 예상 위치가 영상에서 너무 왼쪽이었는데, 실제 보정은 점을 오른쪽으로도 움직이고 카메라에 더 가깝게도 옮긴다.

| 단계 | 점의 가로 위치 X (m) | 깊이 Z (m) | 두 픽셀 잔차 제곱합 (px²) |
|---|---:|---:|---:|
| 시작 | 2.8000 | 14.0000 | 255.76 |
| 한 번 보정 | 3.0333 | 11.6667 | 10.23 |
| 다시 선형화해 한 번 더 보정 | 3.0009 | 11.9907 | 0.0075 |

분모에 Z가 있어 한 번의 접선 보정으로 정확한 해에 닿지는 않는다. 손검산도 가능하다. 시차는 10 px여서 Z=240×0.50/10=12 m, 그 깊이를 왼쪽 영상에 넣으면 X=(380−320)×12/240=3 m다. B=0이면 야코비안 두 행이 같아져 깊이를 풀 수 없다. 이 계산은 **카메라 자세를 고정하고 점만 고치는** 번들 조정의 한 부분이다. 자세도 추정하는 실제 BA에서는 여러 점의 잔차에 같은 카메라 변수가 걸리고, 한 점을 본 여러 키프레임에는 같은 지도점 변수가 걸린다. [지도점과 자세를 함께 푸는 Barfoot 10강](/state-estimation/10/) · [ORB-SLAM3](https://arxiv.org/abs/2007.11898)

### 밝기 차를 쓰는 직접 방식

모서리에 이름표를 붙이는 대신, 한 영상의 픽셀을 깊이로 3D 복원하고 다음 영상으로 옮겨 **밝기가 얼마나 달라졌는지** 계산할 수 있다. 아래는 노출이 일정하다고 둔 기본 광도 잔차다. Dᵢ(u)는 깊이, π⁻¹은 해당 픽셀을 그 깊이의 3D 점으로 바꾸는 역투영이다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>u</mi><mi>&#x02032;</mi></msup><mo>&#x0003D;</mo><mi>&#x003C0;</mi><mo stretchy="false">&#x00028;</mo><msubsup><mi>T</mi><mi>j</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mi>T</mi><mi>i</mi></msub><mspace width="0.167em" /><msup><mi>&#x003C0;</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo>&#x0002C;</mo><msub><mi>D</mi><mi>i</mi></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mi>I</mi></msub><mo>&#x0003D;</mo><msub><mi>I</mi><mi>j</mi></msub><mo stretchy="false">&#x00028;</mo><msup><mi>u</mi><mi>&#x02032;</mi></msup><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><msub><mi>I</mi><mi>i</mi></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">u&#x27;=\pi(T_j^{-1}T_i\,\pi^{-1}(u,D_i(u))),\qquad r_I=I_j(u&#x27;)-I_i(u)</annotation></semantics></math></div>

u는 첫 프레임의 픽셀, Dᵢ(u)는 그 픽셀 광선의 깊이, u′는 다음 영상에 예상되는 픽셀이다. Iᵢ와 Iⱼ는 각 영상의 밝기다. rᴵ는 픽셀 좌표 간 거리와 달리 밝기 단위를 가지며, 정수가 아닌 u′에서는 보간한 밝기를 읽는다.

자세를 조금씩 바꿔 여러 픽셀의 광도 잔차를 줄인다. 흰 벽처럼 밝기 기울기가 작은 곳에서는 픽셀이 움직여도 값이 비슷해 이동 방향을 정하기 어렵다. 반대로 조명이 갑자기 바뀌면 움직이지 않아도 잔차가 커진다. LSD-SLAM은 기울기가 있는 영역에 반밀집 지도를 만들고 키프레임 그래프를 보정한다. DSO는 노출·광도 보정을 다루는 직접 희소 **오도메트리**의 대표 예다. 논문을 비교할 때 재방문 검출과 전역 지도 보정이 포함됐는지도 확인해야 한다. [LSD-SLAM](https://cvg.cit.tum.de/research/vslam/lsdslam) · [DSO](https://arxiv.org/abs/1607.02565)

## 세 계산을 한 표에 놓고, 재관측을 얼마나 믿을지 바꿔 보자
{: #compare}

| 공통 주행을 처리한 방법 | 마지막 눈금 | 마지막에 다시 계산한 결과 |
|---|---|---|
| 랜드마크 EKF-SLAM | 상대 가로 위치 3.00 m | 현재 x₂=0.20 m, 표지 m=3.10 m. 시각 1에 냈던 온라인 보고값은 2.00 m |
| 랜드마크를 포함한 Graph SLAM | 같은 3.00 m를 팩터로 추가 | 현재 0.20 m, 표지 3.10 m, 중간 x₁도 1.90 m로 평활화 |
| 카메라 + 키프레임 최적화 | 같은 모서리 380 px, 깊이 12 m가 알려진 실험 | 같은 두 위치와 표지. 프레임별 예상 픽셀은 382 px와 378 px |
| 카메라 + EKF | 같은 380 px를 픽셀 관측 행으로 갱신 | 현재 0.20 m, 표지 3.10 m. 가로 눈금 대신 픽셀을 써도 필터 상태의 차원은 같음 |

**마지막 눈금만 덜 믿어 보자.** 앞의 세 눈금 표준편차는 0.20 m로 고정하고 마지막 눈금의 표준편차 σ만 바꾼다. 0.20에서 0.60 m로 늘리면 보정 전 혁신은 여전히 0.40 m지만, 혁신 분산이 0.16에서 0.48 m²로 커진다. 그래프의 중간 위치는 약 1.97 m, 마지막 위치는 0.33 m, 표지는 3.03 m가 된다. 관측값이 같은데 다른 답이 나오는 이유를 각 측정의 분산에서 찾을 수 있다.

{% include slam-corridor.html %}

**옆 표지라면 어떻게 될까?** 마지막 눈금을 +5.00 m로 바꾸고 σ를 0.20 m로 되돌려 보자. 예상 2.60 m와의 차이는 +2.40 m, 혁신의 표준편차는 √0.16=0.40 m다. 정상 모델로 예상한 흔들림의 **6배**다. 이 대응을 그대로 채택하면 마지막 위치가 −0.80 m까지 끌려간다. 수치가 매끄럽게 나왔어도 대응이 맞다는 증거는 아니다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>d</mi><mn>2</mn></msup><mo>&#x0003D;</mo><msup><mi>&#x003BD;</mi><mi>T</mi></msup><msup><mi>S</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mi>&#x003BD;</mi><mo>&#x0002C;</mo><mspace width="2em" /><mspace width="1em" /><msup><mi>d</mi><mn>2</mn></msup><mo>&#x0003D;</mo><msup><mi>&#x003BD;</mi><mn>2</mn></msup><mo>&#x0002F;</mo><mi>S</mi></mrow><annotation encoding="application/x-tex">d^2=\nu^T S^&#123;-1}\nu,\qquad \quad d^2=\nu^2/S</annotation></semantics></math></div>

d²는 공분산으로 정규화한 혁신 크기의 제곱으로 단위가 없다. 올바른 대응, 보정된 가우시안 잡음, 일치하는 선형 예측이라는 조건에서 측정 차원이 1이면 d²는 자유도 1의 카이제곱 분포를 따른다. 같은 표지는 d²=1, 옆 표지는 36이다. 95% 문턱 3.84를 적용하면 둘째 후보가 탈락한다. 문턱을 통과해도 비슷한 다른 문일 수 있어 여러 점의 기하와 시간 일관성을 확인한다. σ를 매우 크게 하면 잘못된 후보도 통과할 수 있으므로 분산은 별도의 센서 교정 자료로 검증한다. [카이제곱 분포와 거리](/state-estimation/02/) · [리뷰의 반복 구조와 장소 인식 논의, pp. 461–463](https://doi.org/10.1111/phor.12497)

### 파이썬 실습 · 같은 네 측정으로 위치와 공분산을 검산한다
{: #lab}

NumPy만 있으면 실행할 수 있다. 마지막 세 검사는 픽셀과 미터 모델의 해, 필터와 그래프의 현재 상태, 두 방식의 주변 공분산을 각각 비교한다. 표준편차를 직접 바꾸고 싶으면 마지막 행의 값만 바꾼다. 독립 가우시안 측정이라는 가정은 그대로 둔다.

~~~python
import numpy as np

# 행은 바퀴 2개, 출발 표지, 재관측 표지. 열은 x1, x2, 표지 위치.
A = np.array([[1., 0., 0.], [-1., 1., 0.],
              [0., 0., 1.], [0., -1., 1.]])
b = np.array([2., -1.6, 3., 3.])
sigma = np.array([0.2, 0.2, 0.2, 0.2])

def fit(rows, readings, standard_deviation):
    white = rows / standard_deviation[:, None]
    rhs = readings / standard_deviation
    return np.linalg.lstsq(white, rhs, rcond=None)[0]

graph = fit(A, b, sigma)
# 픽셀에서 주점 320을 뺀 좌표를 사용한다. 바퀴 행은 여전히 m다.
scale = np.array([1., 1., 20., 20.])
camera = fit(scale[:, None]*A, scale*b, scale*sigma)
assert np.allclose(graph, camera)

mean = np.array([b[0]+b[1], b[2]])
prior = np.diag([sigma[0]**2+sigma[1]**2, sigma[2]**2])
H = np.array([-1., 1.])
S = H @ prior @ H + sigma[3]**2
K = prior @ H / S
updated = mean + K*(b[3] - H @ mean)
post = prior - S*np.outer(K, K)
white = A / sigma[:, None]
cov = np.linalg.solve(white.T @ white, np.eye(3))
assert np.allclose(graph[1:], updated)
assert np.allclose(cov[1:, 1:], post)
print(graph.round(3), camera.round(3))
print(post.round(3))
~~~

기본값의 첫 출력은 두 번 모두 [1.90, 0.20, 3.10]이다. 마지막 행의 표준편차만 0.60으로 바꾸면 첫 출력은 [1.967, 0.333, 3.033]에 가까워진다. 카메라에서 관측만 20배로 바꾸고 표준편차를 그대로 두면 그 행의 가중치를 미터 기준으로 **400배** 과대평가한다. 이때 첫 검사부터 실패한다. 실제 번들 조정에 픽셀 잔차와 IMU 잔차를 함께 넣을 때도 같은 단위 검사가 필요하다.

### 연습문제 · 풀이를 열기 전에 숫자를 예상해 보자
{: #practice}

**문제 1.** 표지 하나를 처음 발견했다. 로봇 위치 분산이 0.09 m², 독립인 상대 눈금 분산이 0.04 m²이면 새 지도점의 분산과 로봇–지도점 공분산은?

<details class="lecture-answer" markdown="0"><summary>문제 1 풀이 보기</summary><p>1차원에서 m=x+z다. 분산은 0.09+0.04=0.13 m², Cov(x,m)=Cov(x,x)+Cov(x,z)=0.09 m²다. 첫 관측으로 만든 지도점을 로봇과 독립이라고 저장하면 이후 상대 거리의 불확실성이 틀어진다.</p></details>

**문제 2.** 공통 주행에서 재관측 직전 표지와 수레의 차가 2.60 m다. +3.00 m 눈금은 정규화하면 몇 σ인가?

<details class="lecture-answer" markdown="0"><summary>문제 2 풀이 보기</summary><p>혁신은 0.40 m, 그 표준편차는 √(0.08+0.04+0.04)=0.40 m다. 따라서 1σ이고 d²=1이다. 센서 자체의 표준편차 0.20 m만으로 나누면 예측과 지도의 오차를 빠뜨린다.</p></details>

**문제 3.** x₀까지 미지수로 풀면서 모든 눈금을 상대 이동과 상대 위치로만 두었다. 모델이 x₀=0과 x₀=5를 구분할 수 있을까?

<details class="lecture-answer" markdown="0"><summary>문제 3 풀이 보기</summary><p>모든 자세와 표지에 5 m를 더해도 네 예측은 같다. 좌표 원점을 고정하거나 절대 위치 사전을 넣어야 전체 평행이동의 자유도가 사라진다. 단안 3D에서는 척도까지 남을 수 있다.</p></details>

**문제 4.** 출발·귀환 표지로 만든 자세 간 루프의 표준편차는 0.20 m인가, 0.40 m인가?

<details class="lecture-answer" markdown="0"><summary>문제 4 풀이 보기</summary><p>두 눈금이 독립이므로 분산이 0.04+0.04=0.08 m²다. 표준편차는 √0.08≈0.283 m다. 두 표준편차를 더하거나, 원래 표지 측정과 도출한 루프를 모두 독립 팩터로 넣으면 올바른 불확실성을 얻지 못한다.</p></details>

**문제 5.** 광축 깊이를 24 m로 바꾸고 초점거리는 240 px로 유지한다. 가로 눈금 표준편차가 여전히 0.20 m라면 픽셀 표준편차는?

<details class="lecture-answer" markdown="0"><summary>문제 5 풀이 보기</summary><p>민감도가 240/24=10 px/m이므로 σ는 2 px다. 반대로 카메라 검출 오차를 4 px로 고정한 실제 실험이라면, 깊이가 두 배인 점의 가로 거리 오차는 0.40 m로 커진다.</p></details>

**문제 6.** 스테레오 기선 0.50 m, 초점거리 240 px, 시차 10 px에서 시차 오차가 1 px일 때 깊이 오차는 어느 정도일까?

<details class="lecture-answer" markdown="0"><summary>문제 6 풀이 보기</summary><p>깊이는 240×0.5/10=12 m다. dZ/dd=−120/d²이므로 1차 표준편차는 약 1.2 m다. 실제로 9 px와 11 px를 각각 넣으면 13.33 m와 10.91 m다. 시차가 작을수록 깊이 오차는 비대칭이 되고 선형 근사가 약해진다.</p></details>

**문제 7.** 복도에서 LiDAR 정합이 측면 오차는 잘 잡지만 전진 거리는 놓친다. 어떤 측정을 더하면 좋을까?

<details class="lecture-answer" markdown="0"><summary>문제 7 풀이 보기</summary><p>평행한 벽의 점–평면 잔차는 벽 법선 쪽 움직임에만 민감하다. 복도 끝의 면, 방향이 다른 코너, 시차가 있는 시각 특징이나 독립된 바퀴 이동 제약을 추가한 뒤 가장 약한 방향이 실제로 줄었는지 확인한다. 같은 벽에서 같은 법선의 점만 더 모으면 전진 방향 정보는 생기지 않는다.</p></details>

## FastSLAM · 비슷한 문이 두 개라면 경로 가설을 나눠 들고 간다
{: #fastslam}

FastSLAM의 출발점은 **로봇이 지나온 경로를 정확히 안다고 가정하면 각 랜드마크를 훨씬 쉽게 추정할 수 있다**는 관찰이다. 독립적인 랜드마크 사전분포와 관측 잡음을 가정하고, 어떤 관측이 어느 랜드마크에 해당하는지 주어졌을 때 다음 분해가 성립한다. 간단히 쓰기 위해 이력 Dₜ에 입력·관측·대응 정보를 묶었다. [Montemerlo 등의 FastSLAM](https://robots.stanford.edu/papers/montemerlo.fastslam-tr.html)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mrow><mn>0</mn><mi>:</mi><mi>t</mi></mrow></msub><mo>&#x0002C;</mo><mi>M</mi><mo>&#x02223;</mo><msub><mi>D</mi><mi>t</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mrow><mn>0</mn><mi>:</mi><mi>t</mi></mrow></msub><mo>&#x02223;</mo><msub><mi>D</mi><mi>t</mi></msub><mo stretchy="false">&#x00029;</mo><munder><mo>&#x0220F;</mo><mi>j</mi></munder><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>m</mi><mi>j</mi></msub><mo>&#x02223;</mo><msub><mi>x</mi><mrow><mn>0</mn><mi>:</mi><mi>t</mi></mrow></msub><mo>&#x0002C;</mo><msub><mi>D</mi><mi>t</mi></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">p(x_{0:t},M\mid D_t)=p(x_{0:t}\mid D_t)\prod_j p(m_j\mid x_{0:t},D_t)</annotation></semantics></math></div>

x₀:ₜ는 입자가 저장한 경로, Dₜ는 지금까지의 자료, mⱼ는 개별 랜드마크다. 경로와 대응을 고정했을 때의 지도 분포가 작은 랜드마크 분포들의 곱이 된다.

1. **움직인다.** 각 입자는 가능한 경로 하나다. 기본 FastSLAM 1.0에서는 이동 모델에서 새 자세를 뽑는다.
2. **채점한다.** 각 입자의 지도에서 이번 눈금이 나올 우도를 구해 기존 가중치에 곱한다. 센서 모델과 랜드마크 불확실성이 예상 눈금의 폭을 정한다.
3. **지도를 고친다.** 그 입자의 자세를 조건으로 관측된 랜드마크의 작은 필터를 갱신한다. 입자마다 지도가 달라질 수 있다.
4. **재표본화한다.** 가중치를 정규화하고 필요할 때 입자를 다시 뽑는다. 소수 가설만 오래 살아남으면 실제 경로를 되찾기 어려워진다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msubsup><mover><mi>w</mi><mo stretchy="false">&#x0007E;</mo></mover><mi>t</mi><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup><mo>&#x0003D;</mo><msubsup><mi>w</mi><mrow><mi>t</mi><mo>&#x02212;</mo><mn>1</mn></mrow><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup><mi>p</mi><mo stretchy="false">&#x00028;</mo><msub><mi>z</mi><mi>t</mi></msub><mo>&#x02223;</mo><msubsup><mi>x</mi><mi>t</mi><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup><mo>&#x0002C;</mo><msubsup><mi>M</mi><mrow><mi>t</mi><mo>&#x02212;</mo><mn>1</mn></mrow><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msubsup><mi>w</mi><mi>t</mi><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup><mo>&#x0003D;</mo><mfrac><mrow><msubsup><mover><mi>w</mi><mo stretchy="false">&#x0007E;</mo></mover><mi>t</mi><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup></mrow><mrow><msub><mo>&#x02211;</mo><mi>l</mi></msub><msubsup><mover><mi>w</mi><mo stretchy="false">&#x0007E;</mo></mover><mi>t</mi><mrow><mo stretchy="false">&#x00028;</mo><mi>l</mi><mo stretchy="false">&#x00029;</mo></mrow></msubsup></mrow></mfrac></mrow><annotation encoding="application/x-tex">\tilde w_t^{(i)}=w_{t-1}^{(i)}p(z_t\mid x_t^{(i)},M_{t-1}^{(i)}),\qquad w_t^{(i)}=\frac{\tilde w_t^{(i)}}{\sum_l\tilde w_t^{(l)}}</annotation></semantics></math></div>

윗첨자 i는 입자 번호다. 물결표가 붙은 가중치는 이전 가중치에 새 눈금의 예측 우도를 곱한 값이고, 분모는 모든 입자의 가중치 합이다. 이 식은 이동 사전에서 자세를 제안하는 경우다. 우도는 해당 입자 지도의 랜드마크 불확실성까지 반영한다.

예를 들어 두 경로의 초기 가중치가 같고, 거리의 예측 표준편차가 둘 다 0.5 m라고 하자. 실제 눈금이 첫 번째 예측에 딱 맞고 두 번째 예측과는 1 m 어긋난다. 두 번째 가설의 상대 우도는 exp(−1²/(2×0.5²)) ≈ 0.135다. 정규화한 가중치는 **약 88%와 12%**다. 이 수치는 이 두 가설에 준 상대적 무게다. 입자 밖에 있는 경로까지 포함한 정답 확률로 읽으면 안 된다.

## LiDAR SLAM · 두 점군이 잘 겹쳤다는 말의 뜻
{: #lidar}

LiDAR 한 바퀴에는 서로 다른 시각에 찍힌 점들이 들어 있다. 회전 중인 로봇에서 점 전체를 같은 시각의 자세로 옮기면 곧은 벽도 휘어 보일 수 있다. 시간별 자세로 점을 공통 시각에 맞추는 **스캔 왜곡 보정(deskew)**, 대응점 찾기, 자세 갱신, 지도 삽입을 구분해서 보면 알고리즘의 차이가 선명해진다. [Zhang 등의 리뷰, §2–3](https://doi.org/10.1111/phor.12497)

### 특징 기반 · LOAM은 모서리와 평평한 면을 다르게 맞춘다

LOAM은 스캔에서 주변과 비교해 날카로운 부분과 평평한 부분을 고른다. 모서리점은 지도 속 직선에, 평면점은 평면에 가까워지도록 자세를 고친다. 빠른 오도메트리와 더 낮은 주기의 정밀 매핑을 분리한 것이 원 논문의 중요한 설계다. p가 스캔점이고 T가 스캔→지도 변환, a와 b가 지도 선 위의 서로 다른 두 점이면 점–선 거리는 다음과 같다. 분자는 평행사변형 넓이, 분모는 밑변 길이다. [Zhang과 Singh의 LOAM](https://www.roboticsproceedings.org/rss10/p07.pdf)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>d</mi><mrow><mi mathvariant="normal">l</mi><mi mathvariant="normal">i</mi><mi mathvariant="normal">n</mi><mi mathvariant="normal">e</mi></mrow></msub><mo>&#x0003D;</mo><mfrac><mrow><mo fence="false" stretchy="false">&#x02016;</mo><mo stretchy="false">&#x00028;</mo><mi>T</mi><mi>p</mi><mo>&#x02212;</mo><mi>a</mi><mo stretchy="false">&#x00029;</mo><mi>&#x000D7;</mi><mo stretchy="false">&#x00028;</mo><mi>T</mi><mi>p</mi><mo>&#x02212;</mo><mi>b</mi><mo stretchy="false">&#x00029;</mo><mo fence="false" stretchy="false">&#x02016;</mo></mrow><mrow><mo fence="false" stretchy="false">&#x02016;</mo><mi>a</mi><mo>&#x02212;</mo><mi>b</mi><mo fence="false" stretchy="false">&#x02016;</mo></mrow></mfrac><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">l</mi><mi mathvariant="normal">a</mi><mi mathvariant="normal">n</mi><mi mathvariant="normal">e</mi></mrow></msub><mo>&#x0003D;</mo><msup><mi>n</mi><mi>T</mi></msup><mo stretchy="false">&#x00028;</mo><mi>T</mi><mi>p</mi><mo>&#x02212;</mo><mi>q</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">d_{\rm line}=\frac{\|(Tp-a)\times(Tp-b)\|}{\|a-b\|},\qquad r_{\rm plane}=n^T(Tp-q)</annotation></semantics></math></div>

p는 현재 스캔점, T는 지도 좌표로 가는 변환이다. a,b는 직선을 정의하는 서로 다른 두 점, q는 면 위의 점, n은 단위 법선이다. 직선 거리는 음이 아닌 m, 평면 잔차는 법선 방향에 따라 부호가 달라지는 m다.

두 번째 식에서 q는 평면 위 한 점, n은 단위 법선이다. 점–평면 잔차는 벽의 수직 방향으로 벗어난 길이만 센다. **긴 벽을 따라 1.85 m 미끄러져도 아래 두 점의 잔차는 똑같이 0.55 m**다. 같은 방향의 평면점 수를 아무리 늘려도 그 벽만으로는 벽을 따라간 이동량을 알아내기 어렵다. 코너나 서로 다른 방향의 면이 중요한 이유다.

<figure class="lecture-figure" markdown="0"><a href="/assets/slam/wall-residual.png" aria-label="크게 보기 · 벽에서 수직으로 0.55 m 떨어진 두 점이 벽과 평행한 방향으로 1.85 m 떨어져 있다. 두 점의 점–평면 잔차는 같다."><img src="/assets/slam/wall-residual.png" alt="벽에서 수직으로 0.55 m 떨어진 두 점이 벽과 평행한 방향으로 1.85 m 떨어져 있다. 두 점의 점–평면 잔차는 같다." width="1075" height="409" loading="lazy"></a><figcaption>법선 방향 편차가 같아서 두 점의 점–평면 잔차가 같다. 벽을 따라 잘못 이동해도 이 잔차만으로는 알아낼 수 없다.</figcaption></figure>

### 벽이 100점 보여도 복도 방향 이동은 왜 모를까?
{: #wall-information}

리뷰의 스캔 정합과 복도 사례를 평면에서 계산해 보자. 회전을 알고 있다고 두고, 바닥 평면의 평행이동 t=(tₓ,tᵧ)만 추정한다. 앞의 카메라 예에서 X가 영상의 가로축이었다면 여기서는 x를 **벽을 따라가는 방향**, y를 **벽 법선 방향**으로 잡는다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mi>i</mi></msub><mo>&#x0003D;</mo><msubsup><mi>n</mi><mi>i</mi><mi>T</mi></msubsup><mo stretchy="false">&#x00028;</mo><msub><mi>p</mi><mi>i</mi></msub><mo>&#x0002B;</mo><mi>t</mi><mo>&#x02212;</mo><msub><mi>q</mi><mi>i</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>J</mi><mi>i</mi></msub><mo>&#x0003D;</mo><mo stretchy="false">[</mo><msub><mi>n</mi><mrow><mi>i</mi><mi>x</mi></mrow></msub><mo>&#x0002C;</mo><msub><mi>n</mi><mrow><mi>i</mi><mi>y</mi></mrow></msub><mo stretchy="false">]</mo><mo>&#x0002C;</mo><mspace width="2em" /><mi>&#x0039B;</mi><mo>&#x0003D;</mo><munder><mo>&#x02211;</mo><mi>i</mi></munder><msubsup><mi>J</mi><mi>i</mi><mi>T</mi></msubsup><msub><mi>J</mi><mi>i</mi></msub><mo>&#x0002F;</mo><msubsup><mi>&#x003C3;</mi><mi>i</mi><mn>2</mn></msubsup></mrow><annotation encoding="application/x-tex">r_i=n_i^T(p_i+t-q_i),\qquad J_i=[n_&#123;ix},n_&#123;iy}],\qquad \Lambda=\sum_i J_i^T J_i/\sigma_i^2</annotation></semantics></math></div>

pᵢ는 시작 자세에서 옮겨 놓은 스캔점, qᵢ는 대응하는 지도면 위의 점(둘 다 m)이다. nᵢ는 길이가 1인 면의 법선이다. 잔차 rᵢ(m)를 t로 미분하면 Jᵢ에 법선 방향만 남는다. Λ는 이 정합이 평행이동 두 성분에 주는 정보행렬(m⁻²), σᵢ는 법선 거리 잡음의 표준편차(m)다. 식은 대응이 맞고 잔차들이 독립이라는 국소 근사다.

긴 옆벽에서 법선이 모두 (0,1)이고 σ=0.10 m라면 점 100개의 Λ는 diag(0,10000)이다. y 방향 표준편차는 계산상 0.01 m지만 x 정보는 0이다. x 방향을 보는 코너에서 법선 (1,0)의 점 한 개를 같은 σ로 더하면 Λ는 diag(100,10000)이 된다. x에도 비로소 표준편차 0.10 m의 단서가 생긴다. 실제로 같은 스캔의 점들은 상관될 수 있어 이 숫자를 현장 센서 정밀도로 읽지는 않는다. 프런트엔드가 복도 전진까지 매우 정확하다는 팩터를 넘기면, 뒤의 필터나 그래프는 부족한 기하 정보를 복원할 수 없다. [리뷰 §2, 스캔 정합과 퇴화 환경](https://doi.org/10.1111/phor.12497)

### 직접 정합 · ICP는 대응과 변환을 번갈아 추정한다

기본 점–점 ICP는 현재 자세로 점들을 옮긴 다음 지도에서 가까운 점을 찾는다. 그 대응을 잠시 고정해 강체변환을 갱신하고 다시 대응을 찾는다. 아래는 이상치와 가중치를 생략한 한 번의 반복이다. T는 회전과 평행이동만 허용한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>c</mi><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><msub><mo>argmin</mo><mi>j</mi></msub><mo fence="false" stretchy="false">&#x02016;</mo><msub><mi>T</mi><mrow><mi mathvariant="normal">o</mi><mi mathvariant="normal">l</mi><mi mathvariant="normal">d</mi></mrow></msub><msub><mi>p</mi><mi>i</mi></msub><mo>&#x02212;</mo><msub><mi>q</mi><mi>j</mi></msub><mo fence="false" stretchy="false">&#x02016;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>T</mi><mrow><mi mathvariant="normal">n</mi><mi mathvariant="normal">e</mi><mi mathvariant="normal">w</mi></mrow></msub><mo>&#x0003D;</mo><msub><mo>argmin</mo><mi>T</mi></msub><munder><mo>&#x02211;</mo><mi>i</mi></munder><mo fence="false" stretchy="false">&#x02016;</mo><mi>T</mi><msub><mi>p</mi><mi>i</mi></msub><mo>&#x02212;</mo><msub><mi>q</mi><mrow><mi>c</mi><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo stretchy="false">&#x00029;</mo></mrow></msub><msup><mo fence="false" stretchy="false">&#x02016;</mo><mn>2</mn></msup></mrow><annotation encoding="application/x-tex">c(i)=\operatorname{argmin}_j\|T_{\rm old}p_i-q_j\|,\qquad T_{\rm new}=\operatorname{argmin}_T\sum_i\|Tp_i-q_{c(i)}\|^2</annotation></semantics></math></div>

pᵢ는 i번째 스캔점, qⱼ는 지도점, c(i)는 현재 변환 Tₒₗd로 고른 대응 인덱스다. 오른쪽 식에서는 대응을 고정하고 Tₙₑw를 구한다. 점–점 제곱거리의 단위는 m²다.

KISS-ICP는 이 점–점 형태에 모션 보상, 복셀 다운샘플링, 적응형 대응 거리와 강건 손실을 조합한 LiDAR 오도메트리다. 가까운 점을 찾는 과정은 초기 자세에 의존한다. 평행한 두 벽 사이에서 옆 벽을 대응시킨 채 시작하면 수치 최적화가 수렴해도 물리적으로 틀린 정합일 수 있다. [KISS-ICP 원 논문](https://arxiv.org/abs/2209.15397)

**NDT**는 지도 셀마다 점들의 평균 μ와 공분산 Σ를 저장한다. 셀 안에 옮겨진 점 y = Tp가 얼마나 자연스러운지는 아래 마할라노비스 거리로 평가할 수 있다. 가우시안 점수는 exp(−d²/2)에 비례한다. 같은 10 cm 오차도 점들이 길게 늘어선 방향과 얇게 모여 있는 방향에서 점수가 다르다. NDT는 이렇게 얻은 정합 점수를 높이는 자세를 찾는다. [Biber와 Straßer의 NDT](https://doi.org/10.1109/IROS.2003.1249285)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msubsup><mi>d</mi><mi>c</mi><mn>2</mn></msubsup><mo>&#x0003D;</mo><mo stretchy="false">&#x00028;</mo><mi>y</mi><mo>&#x02212;</mo><msub><mi>&#x003BC;</mi><mi>c</mi></msub><msup><mo stretchy="false">&#x00029;</mo><mi>T</mi></msup><msubsup><mi>&#x003A3;</mi><mi>c</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><mo stretchy="false">&#x00028;</mo><mi>y</mi><mo>&#x02212;</mo><msub><mi>&#x003BC;</mi><mi>c</mi></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">d_c^2=(y-\mu_c)^T\Sigma_c^{-1}(y-\mu_c)</annotation></semantics></math></div>

μ꜀와 Σ꜀는 셀 c의 평균 위치(m)와 공분산(m²)이다. y−μ꜀는 변환한 점의 편차다. Σ꜀⁻¹로 가중한 d²는 무차원이고 좁은 방향의 오차에 더 큰 값을 준다.

### 투영 기반 · 점군을 거리 영상으로 펼쳐 대응을 찾는다

리뷰의 세 번째 갈래는 3D 점을 원통·구면 등의 2D 표현으로 투영한다. 예를 들어 p = (x,y,z)를 방위각 α, 고도각 β, 거리 d로 바꾸고 두 각도를 센서 해상도에 맞춰 행과 열로 나누면 **거리 영상**이 된다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003B1;</mi><mo>&#x0003D;</mo><mo /><mrow><mi>a</mi><mi>t</mi><mi>a</mi><mi>n</mi><mn>2</mn></mrow><mo stretchy="false">&#x00028;</mo><mi>y</mi><mo>&#x0002C;</mo><mi>x</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>&#x003B2;</mi><mo>&#x0003D;</mo><mo /><mrow><mi>a</mi><mi>t</mi><mi>a</mi><mi>n</mi><mn>2</mn></mrow><mo stretchy="false">&#x00028;</mo><mi>z</mi><mo>&#x0002C;</mo><msqrt><mrow><msup><mi>x</mi><mn>2</mn></msup><mo>&#x0002B;</mo><msup><mi>y</mi><mn>2</mn></msup></mrow></msqrt><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="1em" /><mi>d</mi><mo>&#x0003D;</mo><mo fence="false" stretchy="false">&#x02016;</mo><mi>p</mi><mo fence="false" stretchy="false">&#x02016;</mo></mrow><annotation encoding="application/x-tex">\alpha=\operatorname{atan2}(y,x),\quad \beta=\operatorname{atan2}(z,\sqrt{x^2+y^2}),\quad d=\|p\|</annotation></semantics></math></div>

x,y,z는 센서 좌표에서의 점 p(m)다. α는 수평 방위각, β는 고도각(rad), d는 원점에서 점까지의 사거리(m)다. 카메라 투영에서 쓰는 광축 깊이 Z와는 다른 양이다.

이웃 픽셀에서 대응 후보를 찾거나 영상 특징을 추적한 뒤, 대응으로부터 3D 자세를 갱신할 수 있다. 예를 들어 가시 표면을 비교하는 거리 잔차는 ‘기준 거리 영상 D에서 변환점이 투영된 픽셀의 값’과 ‘변환점까지의 거리’의 차이다. 두 표면이 한 픽셀로 겹치는 경계에서는 가림 처리가 필요하다. 아래 식은 원리를 보여주는 한 구성이고, 리뷰의 표 3에는 서로 다른 투영과 추정기를 쓰는 방법들이 실려 있다. [리뷰 §3, 표 3](https://doi.org/10.1111/phor.12497)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mi>d</mi></msub><mo>&#x0003D;</mo><msub><mi>D</mi><mrow><mi mathvariant="normal">r</mi><mi mathvariant="normal">e</mi><mi mathvariant="normal">f</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><mi>&#x003A0;</mi><mo stretchy="false">&#x00028;</mo><mi>T</mi><mi>p</mi><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><mo fence="false" stretchy="false">&#x02016;</mo><mi>T</mi><mi>p</mi><mo fence="false" stretchy="false">&#x02016;</mo></mrow><annotation encoding="application/x-tex">r_d=D_{\rm ref}(\Pi(Tp))-\|Tp\|</annotation></semantics></math></div>

Π는 3D 점을 거리 영상의 셀로 보내고, Dᵣₑf는 그 셀에서 읽은 기준 사거리(m)다. ‖Tp‖는 자세 후보에서 예측한 사거리다. 두 값은 같은 기준 센서 좌표에서 비교한다.

### 2D 격자 SLAM · Cartographer에서 점유 지도와 포즈 그래프가 만난다

2D 주행 로봇에서는 ‘이 칸을 지나갈 수 있는가’가 중요한 출력이다. 레이저가 통과한 칸에는 빈 공간의 증거를, 끝점에는 점유 증거를 쌓는다. 셀 c의 점유 확률을 p라 하면 **로그 오즈** ℓ은 log(p/(1−p))다. 역센서 모델이 이번 관측으로 주는 로그 오즈에서 사전 로그 오즈 ℓ₀를 빼고 누적하는 것이 기본 이진 격자 갱신이다. 이 식은 주어진 자세에서 지도를 갱신하는 부분이다. [점유 격자 갱신식, ETH Zürich 강의자료](https://se.inf.ethz.ch/courses/2013b_fall/rpl/lectures/07_mapping.pdf)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>&#x02113;</mi><mi>t</mi></msub><mo stretchy="false">&#x00028;</mo><mi>c</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><msub><mi>&#x02113;</mi><mrow><mi>t</mi><mo>&#x02212;</mo><mn>1</mn></mrow></msub><mo stretchy="false">&#x00028;</mo><mi>c</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><mo>logit</mo><mi>p</mi><mo stretchy="false">&#x00028;</mo><mi>c</mi><mo>&#x02223;</mo><msub><mi>z</mi><mi>t</mi></msub><mo>&#x0002C;</mo><msub><mi>x</mi><mi>t</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><msub><mi>&#x02113;</mi><mn>0</mn></msub><mo stretchy="false">&#x00028;</mo><mi>c</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">\ell_t(c)=\ell_{t-1}(c)+\operatorname{logit}p(c\mid z_t,x_t)-\ell_0(c)</annotation></semantics></math></div>

ℓₜ(c)는 현재 셀의 로그 오즈, ℓₜ₋₁(c)는 과거 누적값이다. logit(p)=log[p/(1−p)]이고, ℓ₀는 센서 모델에 이미 들어 있는 사전을 매번 다시 세지 않도록 뺀다. 세 항은 무차원이다.

Hess 등의 **2D Cartographer**는 가까운 스캔을 서브맵에 맞춰 국소 자세를 추정하고, 과거 서브맵과의 정합 후보를 분기 한정 탐색(branch-and-bound)으로 찾는다. 격자에서 변환된 레이저 끝점들이 얼마나 점유된 칸에 올라가는지가 정합의 단서다. 검증된 스캔–서브맵 제약을 포즈 그래프에 추가하면 서브맵 사이의 상대 배치도 바뀐다. 따라서 **2D LiDAR·점유 격자·Graph SLAM** 모두 같은 시스템에 맞는 설명이다. [Hess 등의 2D LiDAR SLAM](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/)

## 센서 융합 · 같은 IMU를 붙여도 계산은 달라진다
{: #fusion}

IMU는 각속도와 비력을 빠르게 읽는다. 적분하면 짧은 구간의 회전과 이동을 예측할 수 있지만, 작은 바이어스도 누적된다. 상태에 자세 R, 위치 p, 속도 v, 자이로·가속도계 바이어스를 포함시키는 이유다. 아래 Rᵢ는 **IMU에서 세계로 보내는 회전**이고 g는 세계 좌표의 중력 가속도다.

**카메라 + IMU, VINS-Mono.** 영상 두 장 사이의 많은 IMU 눈금을 상대 회전·속도·위치 변화로 미리 묶는다. 이것이 **사전적분**이다. 키프레임 i, j의 후보 상태가 예측하는 이동을, IMU로 모은 이동 Δpᵢⱼ와 같은 좌표계에서 비교한다. 아래는 바이어스 보정이 이미 반영됐다고 둔 위치 성분이다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mrow><mi>&#x00394;</mi><mi>p</mi></mrow></msub><mo>&#x0003D;</mo><msubsup><mi>R</mi><mi>i</mi><mi>T</mi></msubsup><mspace width="negativethinmathspace" /><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><msub><mi>p</mi><mi>j</mi></msub><mo>&#x02212;</mo><msub><mi>p</mi><mi>i</mi></msub><mo>&#x02212;</mo><msub><mi>v</mi><mi>i</mi></msub><mi>&#x00394;</mi><mi>t</mi><mo>&#x02212;</mo><mstyle displaystyle="false" scriptlevel="0"><mfrac><mn>1</mn><mn>2</mn></mfrac></mstyle><mi>g</mi><mi>&#x00394;</mi><msup><mi>t</mi><mn>2</mn></msup><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow><mo>&#x02212;</mo><mi>&#x00394;</mi><msub><mi>p</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub></mrow><annotation encoding="application/x-tex">r_{\Delta p}=R_i^T\!\left(p_j-p_i-v_i\Delta t-\tfrac12g\Delta t^2\right)-\Delta p_{ij}</annotation></semantics></math></div>

pᵢ,pⱼ는 세계 위치(m), vᵢΔt는 초기 속도로 간 거리, gΔt²/2는 중력 기여다. Rᵢᵀ로 시작 IMU 좌표로 돌린 뒤 같은 좌표계의 사전적분 위치 Δpᵢⱼ를 빼므로 이 잔차는 m다.

VINS-Mono는 최근 키프레임 구간에서 이런 IMU 잔차와 영상 재투영 잔차를 함께 줄이고, 오래된 상태의 정보를 주변화해 남긴다. 재방문 때는 별도의 포즈 그래프로 전역 일관성을 보정한다. 가속과 시차가 충분한 움직임은 단안 영상에서 빠진 척도와 중력 방향을 초기화하는 데 중요하다. [VINS-Mono](https://arxiv.org/abs/1708.03852)

**LiDAR + IMU, LIO-SAM과 FAST-LIO2.** LIO-SAM은 IMU 사전적분과 LiDAR 오도메트리 등의 제약을 팩터 그래프에 결합한다. 구현에 따라 GPS와 루프 제약도 넣을 수 있다. FAST-LIO2는 IMU로 상태를 예측한 뒤 원시 LiDAR 점을 증분 지도에 직접 정합하고 반복 오차상태 칼만 필터로 보정한다. 가까운 이동을 정밀하게 추적하는 기능과 과거 루프를 찾아 전체 지도를 재배치하는 기능은 평가할 때 각각 확인해야 한다. [LIO-SAM](https://arxiv.org/abs/2007.00258) · [FAST-LIO2](https://arxiv.org/abs/2107.06829)

같은 복도에서 12 cm 벗어난 벽점을 세 방법이 어떻게 쓰는지 손으로 따라갈 수 있다. [LOAM·LIO-SAM·FAST-LIO2 비교 강의](/concepts/lidar-slam-loam-lio-sam-fast-lio2/)

필터 쪽 보정을 이해하려면 δ를 IMU 예측에서 벗어나는 작은 자세·상태 변화라고 보자. 아래는 한 번의 국소 선형화에서 **예측에서 벗어난 비용**과 **점–평면 잔차 비용**을 더한 단순형이다. 첫 항의 P⁻는 IMU 예측 공분산, Jₖ는 각 잔차의 미분이다. 반복 필터는 새 상태 근처에서 측정 모델을 다시 선형화한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msup><mi>&#x003B4;</mi><mo>&#x0002A;</mo></msup><mo>&#x0003D;</mo><msub><mo>argmin</mo><mi>&#x003B4;</mi></msub><mrow><mo stretchy="true" fence="true" form="prefix">[</mo><msup><mi>&#x003B4;</mi><mi>T</mi></msup><mo stretchy="false">&#x00028;</mo><msup><mi>P</mi><mo>&#x02212;</mo></msup><msup><mo stretchy="false">&#x00029;</mo><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mi>&#x003B4;</mi><mo>&#x0002B;</mo><msub><mo>&#x02211;</mo><mi>k</mi></msub><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>r</mi><mi>k</mi></msub><mo>&#x0002B;</mo><msub><mi>J</mi><mi>k</mi></msub><mi>&#x003B4;</mi><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msubsup><mi>&#x003C3;</mi><mi>k</mi><mn>2</mn></msubsup></mrow></mfrac><mo stretchy="true" fence="true" form="postfix">]</mo></mrow></mrow><annotation encoding="application/x-tex">\delta^*=\operatorname{argmin}_\delta\left[\delta^T(P^-)^{-1}\delta+\sum_k\frac{(r_k+J_k\delta)^2}{\sigma_k^2}\right]</annotation></semantics></math></div>

δ는 예측 상태 주변의 보정량, P⁻는 그 예측 공분산이다. rₖ와 σₖ는 k번째 점–평면 잔차와 표준편차(m)이고 Jₖδ는 보정에 따른 잔차 변화(m)다. 두 비용 항은 각자의 공분산으로 정규화된다.

**카메라 + LiDAR, LIMO.** 영상 특징이 보인 방향은 카메라가 잘 알려주고, 실제 거리에는 LiDAR가 단서를 준다. LIMO는 특징점 근방의 LiDAR 점으로 깊이를 추출해 키프레임 기반 시각 오도메트리에 사용한다. 원리를 카메라 좌표로 쓰면 광선은 X = λd, 근방 평면은 nᵀX + b = 0이다. 만나게 하는 λ가 깊이의 단서다. 광선과 평면이 거의 평행하면 분모가 작아져 깊이가 민감해지고, 물체 가장자리에서는 서로 다른 표면의 점을 섞기 쉽다. [LIMO](https://arxiv.org/abs/1807.07524)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003BB;</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><mfrac><mrow><mi>b</mi></mrow><mrow><msup><mi>n</mi><mi>T</mi></msup><mi>d</mi></mrow></mfrac></mrow><annotation encoding="application/x-tex">\lambda=-\frac{b}{n^Td}</annotation></semantics></math></div>

n은 평면 법선, b는 평면 오프셋, d는 광선의 방향이다. d의 광축 성분을 1로 두면 λ는 광축 깊이(m)이고, d를 단위벡터로 두면 λ는 광선을 따라간 거리(m)다.

**LiDAR + 카메라 + IMU, R3LIVE.** LiDAR–관성 부분은 지도 구조와 운동을 추정하고, 영상 부분은 지도점의 색과 현재 영상의 밝기·색을 비교해 자세 및 지도 색을 갱신한다. 지도점 j의 색 cⱼ와, 그 점을 투영한 실제 영상 픽셀 사이의 차이가 대표적인 광도 잔차다. 앞에서 본 직접 시각 정합이 컬러 3D 지도와 연결된다. 세 센서의 시계나 외부 보정이 어긋나면 제각기 정확한 측정도 서로 다른 순간과 장소를 가리키게 된다. [R3LIVE](https://arxiv.org/abs/2109.07982)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mrow><mrow><mi mathvariant="normal">r</mi><mi mathvariant="normal">g</mi><mi mathvariant="normal">b</mi></mrow><mo>&#x0002C;</mo><mi>j</mi></mrow></msub><mo>&#x0003D;</mo><msub><mi>I</mi><mi>t</mi></msub><mo stretchy="false">&#x00028;</mo><mi>&#x003C0;</mi><mo stretchy="false">&#x00028;</mo><msub><mi>T</mi><mrow><mi>C</mi><mi>W</mi></mrow></msub><msub><mi>m</mi><mi>j</mi></msub><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><msub><mi>c</mi><mi>j</mi></msub></mrow><annotation encoding="application/x-tex">r_{\mathrm{rgb},j}=I_t(\pi(T_{CW}m_j))-c_j</annotation></semantics></math></div>

T꜀w는 세계에서 카메라로 가는 변환, mⱼ는 지도점, π는 픽셀 투영이다. Iₜ는 현재 영상, cⱼ는 지도점에 저장된 색이다. 각 채널의 눈금이 같은 범위로 보정돼야 색 차이를 비교할 수 있다.

## 학습 기반 SLAM · 대응을 배울까, 지도를 배울까?
{: #learned}

**암시적 지도.** iMAP은 3D 좌표를 넣으면 장면의 색과 밀도를 내는 신경망으로 지도를 표현한다. 현재 자세에서 예측한 색·깊이 영상과 실제 RGB-D 영상이 맞도록 추적 단계에서 자세를, 매핑 단계에서 지도 파라미터와 키프레임 자세를 조정한다. 아래 식은 이 흐름을 단순화한 것이다. θ는 지도 파라미터, C와 D는 색과 깊이, L은 관측과 렌더링의 차이다. 같은 장면을 그럴듯하게 그리는 서로 다른 지도가 존재할 수 있어 궤적 정확도도 따로 평가한다. [iMAP, ICCV 2021](https://openaccess.thecvf.com/content/ICCV2021/html/Sucar_iMAP_Implicit_Mapping_and_Positioning_in_Real-Time_ICCV_2021_paper.html)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mo>min</mo><mrow><mi>T</mi><mo>&#x0002C;</mo><mi>&#x003B8;</mi></mrow></msub><munder><mo>&#x02211;</mo><mi>u</mi></munder><mrow><mo stretchy="true" fence="true" form="prefix">[</mo><msub><mi>L</mi><mi>C</mi></msub><mo stretchy="false">&#x00028;</mo><mi>C</mi><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><msub><mover><mi>C</mi><mo stretchy="false">&#x0005E;</mo></mover><mi>&#x003B8;</mi></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mi>;</mi><mi>T</mi><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><msub><mi>&#x003BB;</mi><mi>D</mi></msub><msub><mi>L</mi><mi>D</mi></msub><mo stretchy="false">&#x00028;</mo><mi>D</mi><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><msub><mover><mi>D</mi><mo stretchy="false">&#x0005E;</mo></mover><mi>&#x003B8;</mi></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mi>;</mi><mi>T</mi><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo stretchy="true" fence="true" form="postfix">]</mo></mrow></mrow><annotation encoding="application/x-tex">\min_{T,\theta}\sum_u\left[L_C(C(u),\hat C_\theta(u;T))+\lambda_D L_D(D(u),\hat D_\theta(u;T))\right]</annotation></semantics></math></div>

u는 픽셀, T는 자세, θ는 지도 파라미터다. 모자 없는 C,D는 측정 색·깊이, 모자 있는 값은 그 자세에서 렌더링한 예측이다. λᴅ는 단위와 규모가 다른 깊이 손실이 전체 비용에 미치는 비중이다.

**명시적 3D 가우시안 지도.** SplaTAM은 RGB-D 입력으로 위치·크기·색·불투명도를 가진 3D 가우시안을 늘려 가며 추적과 매핑을 수행한다. 한 픽셀에 여러 가우시안이 투영되면 카메라에서 가까운 순서로 색을 합성한다. αᵢ는 그 픽셀에서 i번째 가우시안의 불투명도다. 앞쪽이 이미 가렸으면 뒤쪽의 색 가중치는 작아진다. 예를 들어 앞쪽 α가 0.8, 뒤쪽 α가 0.5면 뒤쪽 색의 가중치는 **0.2 × 0.5 = 0.1**이다. [SplaTAM, CVPR 2024](https://openaccess.thecvf.com/content/CVPR2024/html/Keetha_SplaTAM_Splat_Track__Map_3D_Gaussians_for_Dense_RGB-D_SLAM_CVPR_2024_paper.html)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>w</mi><mi>i</mi></msub><mo>&#x0003D;</mo><msub><mi>&#x003B1;</mi><mi>i</mi></msub><munder><mo>&#x0220F;</mo><mrow><mi>j</mi><mo>&#x0003C;</mo><mi>i</mi></mrow></munder><mo stretchy="false">&#x00028;</mo><mn>1</mn><mo>&#x02212;</mo><msub><mi>&#x003B1;</mi><mi>j</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><mover><mi>C</mi><mo stretchy="false">&#x0005E;</mo></mover><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><munder><mo>&#x02211;</mo><mi>i</mi></munder><msub><mi>w</mi><mi>i</mi></msub><msub><mi>c</mi><mi>i</mi></msub></mrow><annotation encoding="application/x-tex">w_i=\alpha_i\prod_{j&lt;i}(1-\alpha_j),\qquad \hat C(u)=\sum_i w_i c_i</annotation></semantics></math></div>

wᵢ는 픽셀에서 i번째 가우시안의 색 cᵢ가 차지하는 가중치다. 앞쪽 j들을 통과할 비율을 곱한 뒤 αᵢ를 곱한다. Ĉ는 이 기여를 모은 색이며 여기서는 배경색 항을 생략했다.

2026년 **VarSplat**은 여기에 가우시안마다 외관의 분산을 학습한다. 여러 색 성분이 섞인 픽셀의 불확실성에는 각 성분 자체의 변동과 성분 간 평균 색 차이가 함께 기여한다. 아래 전체분산 법칙에서 G는 어떤 가우시안 성분인지 나타낸다. 논문은 렌더링한 픽셀 불확실성을 추적과 서브맵 정합에, 가우시안 단위 불확실성을 루프 후보 점수에 반영한다. [VarSplat, CVPR 2026, §3](https://openaccess.thecvf.com/content/CVPR2026/papers/Tran_VarSplat_Uncertainty-aware_3D_Gaussian_Splatting_for_Robust_RGB-D_SLAM_CVPR_2026_paper.pdf)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo>Var</mo><mo stretchy="false">&#x00028;</mo><mi>C</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mi>&#x1D53C;</mi><mo stretchy="false">[</mo><mo>Var</mo><mo stretchy="false">&#x00028;</mo><mi>C</mi><mo>&#x02223;</mo><mi>G</mi><mo stretchy="false">&#x00029;</mo><mo stretchy="false">]</mo><mo>&#x0002B;</mo><mo>Var</mo><mo stretchy="false">&#x00028;</mo><mi>&#x1D53C;</mi><mo stretchy="false">[</mo><mi>C</mi><mo>&#x02223;</mo><mi>G</mi><mo stretchy="false">]</mo><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">\operatorname{Var}(C)=\mathbb{E}[\operatorname{Var}(C\mid G)]+\operatorname{Var}(\mathbb{E}[C\mid G])</annotation></semantics></math></div>

C는 한 색 채널, G는 혼합 성분이다. 첫 항은 성분 안 색 분산의 평균, 둘째 항은 성분별 평균색의 분산이다. 전체 분산이 클 때 어느 쪽이 원인인지를 나누어 읽을 수 있다.

**학습한 대응과 기하 최적화.** MASt3R-SLAM은 두 영상에서 픽셀마다 3D 좌표가 담긴 **포인트맵**을 예측한다. 대응점을 찾는 한 단계에서는 목표 3D 점 q와 같은 방향을 가리키는 기준 영상 픽셀 u를 찾는다. ψ는 카메라 중심에서 본 광선을 단위벡터로 만드는 함수다. 이후 주변 특징 유사도로 대응을 다듬고, 키프레임 추적·지도 융합·루프 폐쇄와 전역 최적화를 수행한다. 이 식의 미지수는 카메라 자세가 아니라 **대응 픽셀 위치**라는 점에 주목하면 네트워크와 기하의 역할을 구별할 수 있다. [MASt3R-SLAM, CVPR 2025, §3.2](https://openaccess.thecvf.com/content/CVPR2025/papers/Murai_MASt3R-SLAM_Real-Time_Dense_SLAM_with_3D_Reconstruction_Priors_CVPR_2025_paper.pdf)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x003C8;</mi><mo stretchy="false">&#x00028;</mo><mi>q</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mfrac><mrow><mi>q</mi></mrow><mrow><mo fence="false" stretchy="false">&#x02016;</mo><mi>q</mi><mo fence="false" stretchy="false">&#x02016;</mo></mrow></mfrac><mo>&#x0002C;</mo><mspace width="2em" /><msup><mi>u</mi><mo>&#x0002A;</mo></msup><mo>&#x0003D;</mo><msub><mo>argmin</mo><mi>u</mi></msub><mo fence="false" stretchy="false">&#x02016;</mo><mi>&#x003C8;</mi><mo stretchy="false">&#x00028;</mo><msub><mi>X</mi><mrow><mi mathvariant="normal">r</mi><mi mathvariant="normal">e</mi><mi mathvariant="normal">f</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><mi>&#x003C8;</mi><mo stretchy="false">&#x00028;</mo><mi>q</mi><mo stretchy="false">&#x00029;</mo><msup><mo fence="false" stretchy="false">&#x02016;</mo><mn>2</mn></msup></mrow><annotation encoding="application/x-tex">\psi(q)=\frac{q}{\|q\|},\qquad u^*=\operatorname{argmin}_u\|\psi(X_{\rm ref}(u))-\psi(q)\|^2</annotation></semantics></math></div>

Xᵣₑf(u)는 기준 영상의 후보 픽셀에 대응하는 3D 점, q는 비교할 3D 점이다. ψ는 0이 아닌 벡터를 단위 방향으로 바꾼다. u*는 방향 차이의 제곱이 가장 작은 픽셀이며 그 비용은 무차원이다.

## 처음의 복도로 돌아가서 · 어떤 결과를 비교할까?
{: #evaluation}

| 관찰한 현상 | 먼저 볼 계산 | 비교 실험 |
|---|---|---|
| 직선 복도에서 벽 모양은 잘 맞는데 전진 거리가 틀린다 | 점–평면 잔차가 전진 방향에 민감한가 | 코너가 있는 구간과 직선 구간의 상대 이동 오차를 나눠 본다. |
| 문을 다시 본 순간 이전 지도가 크게 휜다 | 루프 후보의 실제 기하 검증과 가중치 | 같은 기록에서 해당 제약을 켠 경우와 끈 경우의 전체 궤적을 본다. |
| 단안 지도의 모양은 맞지만 실제 거리와 다르다 | 척도를 알려 줄 측정, 초기화 시 움직임 | 회전·이동만 정렬한 결과와 척도까지 정렬한 결과를 명시한다. |
| 컬러 지도는 선명하지만 로봇 위치가 어긋난다 | 렌더링 오차와 자세 오차 | 영상 품질, 궤적 정확도, 추적 실패 구간을 따로 기록한다. |

정답 궤적이 있다면 **ATE**는 공통 좌표계로 정렬한 뒤 전체 위치가 얼마나 벗어나는지, **RPE**는 선택한 시간·거리 간격 안의 상대 움직임이 얼마나 틀리는지 묻는다. 예를 들어 A가 추정 위치를 정답 좌표계에 맞추는 정렬 변환이면 위치 ATE의 RMSE는 아래와 같다. 척도까지 허용하는 Sim(3) 정렬은 단안 궤적의 모양을 비교할 때 유용하지만, 실제 미터 척도의 오류까지 없애므로 어떤 정렬을 썼는지 반드시 함께 읽어야 한다. KITTI의 오도메트리 평가는 여러 길이의 부분 궤적에서 이동·회전 오차를 집계한다. [기준 리뷰 §4](https://doi.org/10.1111/phor.12497) · [KITTI 공식 평가 방식](https://www.cvlibs.net/datasets/kitti/eval_odometry.php)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mrow><mi mathvariant="normal">A</mi><mi mathvariant="normal">T</mi><mi mathvariant="normal">E</mi></mrow><mrow><mi mathvariant="normal">R</mi><mi mathvariant="normal">M</mi><mi mathvariant="normal">S</mi><mi mathvariant="normal">E</mi></mrow></msub><mo>&#x0003D;</mo><msqrt><mrow><mfrac><mrow><mn>1</mn></mrow><mrow><mi>N</mi></mrow></mfrac><msubsup><mo>&#x02211;</mo><mrow><mi>k</mi><mo>&#x0003D;</mo><mn>1</mn></mrow><mrow><mi>N</mi></mrow></msubsup><mo fence="false" stretchy="false">&#x02016;</mo><msubsup><mi>p</mi><mi>k</mi><mrow><mi mathvariant="normal">g</mi><mi mathvariant="normal">t</mi></mrow></msubsup><mo>&#x02212;</mo><mi>A</mi><mo stretchy="false">&#x00028;</mo><msub><mover><mi>p</mi><mo stretchy="false">&#x0005E;</mo></mover><mi>k</mi></msub><mo stretchy="false">&#x00029;</mo><msup><mo fence="false" stretchy="false">&#x02016;</mo><mn>2</mn></msup></mrow></msqrt></mrow><annotation encoding="application/x-tex">\mathrm{ATE}_{\rm RMSE}=\sqrt{\frac{1}{N}\sum_{k=1}^{N}\|p_k^{\rm gt}-A(\hat p_k)\|^2}</annotation></semantics></math></div>

pₖᵍᵗ와 p̂ₖ는 같은 시각의 정답·추정 위치, A는 궤적 전체에 한 번 맞춘 좌표 정렬, N은 평가한 시각 수다. 제곱 위치 오차를 평균하고 제곱근을 취하므로 결과 단위는 m다.

### 같은 평균 오차여도 어느 구간에서 어긋났는지 다르다
{: #relative-error}

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>E</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mo>&#x0003D;</mo><msup><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><mo stretchy="false">&#x00028;</mo><msubsup><mi>T</mi><mi>i</mi><mrow><mi mathvariant="normal">g</mi><mi mathvariant="normal">t</mi></mrow></msubsup><msup><mo stretchy="false">&#x00029;</mo><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><msubsup><mi>T</mi><mi>j</mi><mrow><mi mathvariant="normal">g</mi><mi mathvariant="normal">t</mi></mrow></msubsup><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><msubsup><mover accent="true"><mi>T</mi><mo>&#x0005E;</mo></mover><mi>i</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mover accent="true"><mi>T</mi><mo>&#x0005E;</mo></mover><mi>j</mi></msub><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow></mrow><annotation encoding="application/x-tex">E_&#123;ij}=\left((T_i^&#123;\rm gt})^&#123;-1}T_j^&#123;\rm gt}\right)^&#123;-1}\left(\hat T_i^&#123;-1}\hat T_j\right)</annotation></semantics></math></div>

Tᵍᵗ는 정답 자세, T̂는 추정 자세이며 모두 같은 방향의 좌표 변환을 사용한다. i,j는 정해 둔 시간 또는 주행 거리만큼 떨어진 두 시각이다. 각 괄호에서 먼저 두 시각의 상대 이동을 구하고, 정답 이동을 역으로 합성해 오차 변환 Eᵢⱼ를 얻는다. 추정이 맞으면 항등변환이다. 평행이동 오차는 m, 회전 오차는 rad 또는 °로 각각 보고한다.

직선 구간의 정답 위치가 [0,1,2] m이고 추정 위치는 [0,0.8,2] m라고 하자. 같은 출발 원점을 사용해 추가 정렬은 하지 않는다. 위치 ATE의 RMSE는 √(0.2²/3)=0.115 m다. 한 칸 간격의 상대 이동은 0.8, 1.2 m라서 오차는 −0.2, +0.2 m이고 상대 이동 RMSE는 0.20 m다. 출발–마지막만 보면 상대 오차는 0이다. 왕복 종점이 일치했다는 기록만으로 중간 궤적 품질을 판단할 수 없는 이유다. [리뷰 §4, pp. 488–489](https://doi.org/10.1111/phor.12497)

다음 SLAM 논문을 읽을 때는 방법 이름 옆에 **① 관측값 하나, ② 그 관측의 잔차식, ③ 그 잔차로 고치는 변수**를 적어 보면 좋다. ‘문을 다시 봤다’는 같은 사건도 EKF에서는 교차 공분산을 통해 현재 자세와 지도점에, FastSLAM에서는 경로별 우도와 지도에, 포즈 그래프에서는 떨어진 시각들을 잇는 제약에 들어간다. 그 차이를 알면 실험 결과에서 어느 부분의 궤적이 왜 움직였는지 설명할 수 있다.
