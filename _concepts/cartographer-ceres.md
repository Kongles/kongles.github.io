---
title: "Cartographer에서 Ceres는 무엇을 세 번 푸는가?"
date: 2026-12-01
topics: [slam, fusion]
summary: "문틀을 처음 보고, 다시 찾고, 출발점으로 돌아오기까지. 2D Cartographer의 스캔 정합·제약 생성·포즈 그래프를 손으로 풀고 AMR 주행 재생의 회전 가중치 실험과 연결합니다."
---

복도 코너에서 라이다가 본 벽은 지도 속 벽보다 12 cm 바깥에 있다. 로봇 자세를 조금 고치면 두 벽이 겹친다. 한 바퀴 돌아 같은 문틀을 다시 보니, 이번에는 출발점과 귀환 위치가 40 cm나 벌어졌다. 방금 본 점만 옮겨야 할까, 지나온 경로까지 고쳐야 할까?

Cartographer 2.0.0의 2D 코드를 따라가면 Ceres가 받는 질문이 세 번 달라진다. **현재 스캔의 자세**, **한 노드와 서브맵 사이의 상대 자세**, **여러 노드와 서브맵의 전역 자세**다. 첫 두 역할은 같은 스캔 정합 함수를 서로 다른 지도·초깃값·설정으로 호출한다. 세 번째에서는 최적화 변수 자체가 달라진다. 이 세 가지는 계산의 역할을 센 것이다. 실제 주행에서 호출 횟수는 들어온 스캔, 통과한 후보, 그래프 최적화 시점에 따라 달라진다. [Cartographer 알고리즘 해설](https://google-cartographer-ros.readthedocs.io/en/latest/algo_walkthrough.html) · [Hess 등의 2D Cartographer 논문](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/)

[① 현재 자세](#local) · [Ceres 한 번 손계산](#iteration) · [② 재방문 제약](#constraint) · [③ 전역 궤적](#graph) · [AMR 실측](#replay) · [NumPy 실습](#lab)

<figure class="lecture-figure" markdown="0"><a href="/assets/cartographer-ceres/roles.png" aria-label="크게 보기 · 스캔 정합기에서는 점유 격자·병진·회전 잔차를 한 자세에 연결한다. 지역 정합과 제약 생성에서 이 정합기를 재사용하고, 전역 단계에서는 여러 자세를 함께 푼다."><img src="/assets/cartographer-ceres/roles.png" alt="스캔 정합기에서는 점유 격자·병진·회전 잔차를 한 자세에 연결한다. 지역 정합과 제약 생성에서 이 정합기를 재사용하고, 전역 단계에서는 여러 자세를 함께 푼다." width="1411" height="833" loading="lazy"></a><figcaption>그림 1. 왼쪽의 세 잔차는 한 번의 스캔 정합에 함께 들어간다. 오른쪽의 세 역할은 주행 도중 서로 다른 시점에 실행된다.</figcaption></figure>

**주행 조건.** [앞 강의의 복도](/concepts/lidar-slam-loam-lio-sam-fast-lio2/#drive)에서 출발해 2 m 전진하고, 코너에서 돌아 같은 길로 귀환한다. 여기서는 바닥과 평행한 2D 평면, 확률 격자 지도, 미터 단위 좌표, 반시계 방향이 양인 요각을 쓴다. 각도는 계산할 때 rad로 넣는다. 손계산의 지도와 관측은 직접 만든 것이고, 뒤의 회전 가중치 비교표에는 AMR에서 실제 기록한 bag의 재생 결과를 썼다.

## ① 처음 본 문틀 · 현재 스캔을 활성 서브맵에 맞추기
{: #local}

**서브맵**은 인접한 스캔들을 모아서 만든 작은 지도다. **노드**는 포즈 그래프에 남겨 둔 한 시점의 자세와 스캔 데이터를 가리킨다. 스캔 정합은 노드가 생기기 전에도 수행된다. 이동량이 작은 스캔을 모션 필터가 삽입 단계에서 걸러낼 수 있기 때문이다.

AMR의 지역 정합 코드는 먼저 자세 외삽기에서 현재 위치와 방향의 예측값을 받는다. 활성 서브맵이 하나도 없으면 그 예측값을 돌려준다. 이미 서브맵이 있으면 활성 목록의 첫 지도를 정합 대상으로 사용한다. 이 AMR 실험처럼 온라인 상관 정합을 켰을 때는 예측 근처의 여러 이동·회전 후보를 먼저 평가하고, 그중 좋은 자세에서 Ceres를 시작한다. 이때 **시작 자세와 벌점의 기준 자세가 모두 같을 것**이라고 생각하면 설정을 잘못 읽게 된다. [지역 정합 호출부](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/2d/local_trajectory_builder_2d.cc)

| Ceres에 들어가는 값 | 온라인 상관 정합을 켠 경우 |
|---|---|
| 처음 반복을 시작할 x, y, θ | 상관 정합이 찾은 후보 자세 |
| 병진 벌점의 기준 위치 | 외삽기가 예측한 x, y |
| 회전 벌점의 기준 방향 | 상관 정합 후보의 θ |

온라인 상관 정합을 끄면 예측 자세가 시작값이 되어 회전 기준도 외삽기의 방향과 일치한다. 예를 들어 외삽기가 8°, 상관 정합이 10°, Ceres가 계산 중인 자세가 11°라면 회전 잔차에 들어갈 각도 차는 **1°**다. 외삽 예측에서 얼마나 벗어났는지를 별도로 기록하는 진단값은 3°가 될 수 있다. 로그에서 두 값을 비교할 때는 무엇을 뺀 값인지부터 확인한다.

### 점 하나는 어떻게 잔차가 되는가?

스캔 점 pᵢ는 로봇에 붙은 정합용 좌표계에 놓인다. 자세 후보의 이동 t = (x, y)와 회전 R(θ)를 적용해 점 uᵢ를 격자와 같은 좌표계로 옮긴다. 예를 들어 로봇이 (2, 0)에 있고 θ = 0이면, p = (1, 2.12)는 u = (3, 2.12) m가 된다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>u</mi><mi>i</mi></msub><mo>&#x0003D;</mo><mi>R</mi><mo stretchy="false">&#x00028;</mo><mi>&#x003B8;</mi><mo stretchy="false">&#x00029;</mo><msub><mi>p</mi><mi>i</mi></msub><mo>&#x0002B;</mo><mi>t</mi><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mrow><mi>g</mi><mo>&#x0002C;</mo><mi>i</mi></mrow></msub><mo>&#x0003D;</mo><mfrac><mrow><msub><mi>w</mi><mi>g</mi></msub></mrow><mrow><msqrt><mrow><mi>N</mi></mrow></msqrt></mrow></mfrac><mspace width="0.167em" /><mi>c</mi><mo stretchy="false">&#x00028;</mo><msub><mi>u</mi><mi>i</mi></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">u_i=R(\theta)p_i+t,\qquad r_&#123;g,i}=\frac&#123;w_g}&#123;\sqrt&#123;N}}\,c(u_i)</annotation></semantics></math></div>

c는 해당 위치의 **격자 대응 비용**이다. 점유 확률이 높은 셀에서는 작고, 레이저 끝점이 놓이기 어려운 셀에서는 커진다. 소스는 셀의 대응 비용을 2차원 삼차 보간(bicubic interpolation)해서 셀과 셀 사이에서도 값과 기울기를 얻는다. w_g는 `occupied_space_weight`, N은 이번에 정합하는 점 수다. 한 점의 r_g는 가중된 격자 비용이므로 단위가 m인 점–벽 수직거리와는 다른 양이다. [점유 공간 잔차와 보간 코드](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/2d/scan_matching/occupied_space_cost_function_2d.cc)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mi>t</mi></msub><mo>&#x0003D;</mo><msub><mi>w</mi><mi>t</mi></msub><mo stretchy="false">&#x00028;</mo><mi>t</mi><mo>&#x02212;</mo><msub><mi>t</mi><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">r</mi><mi mathvariant="normal">e</mi><mi mathvariant="normal">d</mi></mrow></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mi>&#x003B8;</mi></msub><mo>&#x0003D;</mo><msub><mi>w</mi><mi>&#x003B8;</mi></msub><mo stretchy="false">&#x00028;</mo><mi>&#x003B8;</mi><mo>&#x02212;</mo><msub><mi>&#x003B8;</mi><mrow><mi mathvariant="normal">i</mi><mi mathvariant="normal">n</mi><mi mathvariant="normal">i</mi><mi mathvariant="normal">t</mi></mrow></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">r_t=w_t(t-t_&#123;\rm pred}),\qquad r_\theta=w_\theta(\theta-\theta_&#123;\rm init})</annotation></semantics></math></div>

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>F</mi><mo stretchy="false">&#x00028;</mo><mi>t</mi><mo>&#x0002C;</mo><mi>&#x003B8;</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mfrac><mn>1</mn><mn>2</mn></mfrac><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><msubsup><mo>&#x02211;</mo><mrow><mi>i</mi><mo>&#x0003D;</mo><mn>1</mn></mrow><mrow><mi>N</mi></mrow></msubsup><msubsup><mi>r</mi><mrow><mi>g</mi><mo>&#x0002C;</mo><mi>i</mi></mrow><mn>2</mn></msubsup><mo>&#x0002B;</mo><mo fence="false" stretchy="false">&#x02016;</mo><msub><mi>r</mi><mi>t</mi></msub><msup><mo fence="false" stretchy="false">&#x02016;</mo><mn>2</mn></msup><mo>&#x0002B;</mo><msubsup><mi>r</mi><mi>&#x003B8;</mi><mn>2</mn></msubsup><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow></mrow><annotation encoding="application/x-tex">F(t,\theta)=\frac12\left(\sum_&#123;i=1}^&#123;N}r_&#123;g,i}^2+\|r_t\|^2+r_\theta^2\right)</annotation></semantics></math></div>

rₜ는 x와 y 두 성분을 가진다. t_pred는 외삽기의 병진 예측, θ_init은 Ceres 시작 방향이다. wₜ와 wθ는 각각 `translation_weight`와 `rotation_weight`로, m와 rad로 표시한 편차에 곱한다. F는 세 종류 잔차의 제곱을 합한 목적함수다. N개 점의 격자 비용이 모두 c라면 첫 합은 w_g²c²가 된다. 같은 점들을 두 벌로 복제해도 격자 항이 두 배가 되지 않는 이유가 √N에 있다. 반면 한 잔차의 가중치를 두 배로 올리면 동일한 편차가 만드는 해당 비용은 네 배가 된다. [세 잔차를 등록하는 코드](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.cc)

## Ceres 한 번 손계산 · 12 cm를 전부 고쳐야 할까?
{: #iteration}

옆 벽은 y = 2.00 m이고, 방금 점 u의 y는 2.12 m였다. x와 θ를 잠시 고정하고 현재 로봇 자세를 좌우로 얼마나 옮길지 계산해 보자. 교육용 격자의 y = 2.00, 2.05, 2.10, 2.15, 2.20 m 셀 중심에서 대응 비용을 각각 0.13, 0.18, 0.23, 0.28, 0.33으로 정했다. x방향으로 값이 같고, 이번 보정이 지나가는 구간에서 보간 곡선은 기울기 1/m인 직선이다. 따라서 y = 2.12에서의 비용은 0.25다.

한 점만 써서 N = 1, w_g = 10, wₜ = 20으로 두자. 시작 병진은 예측과 같고 이동 보정량 d를 m로 쓴다. 처음의 격자 잔차는 10×0.25 = 2.5이고 병진 잔차는 0이다. +y로 1 cm 움직이면 격자 잔차는 0.10, 병진 잔차는 0.20 늘어난다. 이 변화를 한 열에 적은 것이 **자코비안 J**다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>r</mi><mo stretchy="false">&#x00028;</mo><mn>0</mn><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>2.5</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><mi>J</mi><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>10</mn></mtd></mtr><mtr><mtd><mn>20</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><mi>r</mi><mo stretchy="false">&#x00028;</mo><mi>d</mi><mo stretchy="false">&#x00029;</mo><mo>&#x02243;</mo><mi>r</mi><mo stretchy="false">&#x00028;</mo><mn>0</mn><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><mi>J</mi><mi>d</mi></mrow><annotation encoding="application/x-tex">r(0)=\begin&#123;bmatrix}2.5\\0\end&#123;bmatrix},\qquad J=\begin&#123;bmatrix}10\\20\end&#123;bmatrix},\qquad r(d)\simeq r(0)+Jd</annotation></semantics></math></div>

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo stretchy="false">&#x00028;</mo><msup><mi>J</mi><mo>&#x022A4;</mo></msup><mi>J</mi><mo stretchy="false">&#x00029;</mo><mi>d</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><msup><mi>J</mi><mo>&#x022A4;</mo></msup><mi>r</mi><mo stretchy="false">&#x00028;</mo><mn>0</mn><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><mi>d</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><mfrac><mrow><mn>10</mn><mo>&#x000B7;</mo><mn>2.5</mn><mo>&#x0002B;</mo><mn>20</mn><mo>&#x000B7;</mo><mn>0</mn></mrow><mrow><msup><mn>10</mn><mn>2</mn></msup><mo>&#x0002B;</mo><msup><mn>20</mn><mn>2</mn></msup></mrow></mfrac><mo>&#x0003D;</mo><mo>&#x02212;</mo><mn>0.050</mn><mtext>&#x000A0;</mtext><mrow><mi mathvariant="normal">m</mi></mrow></mrow><annotation encoding="application/x-tex">(J^\top J)d=-J^\top r(0),\qquad d=-\frac&#123;10\cdot2.5+20\cdot0}&#123;10^2+20^2}=-0.050\ &#123;\rm m}</annotation></semantics></math></div>

첫 식의 위 행은 격자, 아래 행은 병진이다. 둘째 식은 선형화한 제곱합을 d로 미분해 얻은 정규방정식이다. 이동 후 끝점은 y = 2.07 m이고 잔차는 (2.0, −1.0)이 된다. 비용은 **3.125에서 2.500으로 감소**한다. 벽까지 7 cm가 남아도 더 옮기면 병진 예측에서 벗어나는 비용이 커진다. 이전 라이다 강의에서 미터 단위 벽 거리와 분산으로 구한 9.6 cm와 이번 값이 다른 이유도 여기에 있다. 이번에는 격자 비용의 기울기와 두 가중치를 사용했다.

<figure class="lecture-figure" markdown="0"><a href="/assets/cartographer-ceres/iteration.png" aria-label="크게 보기 · 좌측은 벽 바깥의 격자 대응 비용과 점 위치, 우측은 y 보정에 따른 격자·병진·전체 비용이다. 전체 비용은 마이너스 5 cm에서 최소다."><img src="/assets/cartographer-ceres/iteration.png" alt="좌측은 벽 바깥의 격자 대응 비용과 점 위치, 우측은 y 보정에 따른 격자·병진·전체 비용이다. 전체 비용은 마이너스 5 cm에서 최소다." width="1411" height="654" loading="lazy"></a><figcaption>그림 2. 왼쪽의 격자값을 오른쪽의 잔차로 바꿔야 자세를 얼마나 옮길지 결정할 수 있다. 합산 비용은 시작점 3.125에서 2.500으로 내려간다.</figcaption></figure>

실제 2D 정합은 x, y, θ를 함께 움직인다. 자코비안의 각 행은 점이 놓인 곳의 격자 기울기와 자세 변화로 그 점이 움직이는 방향을 연결한다. 옆 벽을 따라 격자값이 일정하면 x를 바꿔도 잔차가 거의 변하지 않는다. 문틀 앞면처럼 x방향으로 값이 달라지는 점이 추가되면 그 열에도 정보가 생긴다.

위 계산은 감쇠 없는 Gauss–Newton 한 단계다. Cartographer는 잔차 함수에 자동미분을 사용하고 2D 정합의 선형 솔버로 `DENSE_QR`를 지정한다. Ceres의 신뢰영역 방식은 현재 선형 근사가 유효한 범위에서 후보 이동을 구하고 실제 비용 감소를 확인한 뒤 다음 반복을 진행한다. 그래서 위 숫자는 선형화와 하강 방향을 검산하는 값이다. 실제 Ceres 로그의 첫 스텝 크기는 신뢰영역 설정에도 의존한다. [Cartographer 정합기](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.cc) · [Ceres의 비선형 최소제곱과 신뢰영역](https://ceres-solver.readthedocs.io/latest/nnls_solving.html)

## ② 같은 문틀을 다시 봤다 · 서브맵과 노드 사이의 제약 만들기
{: #constraint}

귀환 중에 관측한 문틀이 과거 서브맵의 문과 닮았다. 노드 j의 스캔을 서브맵 i의 어디에 놓아야 할까? 지역 정합에서 얻은 자세는 후보를 좁히는 단서가 될 수 있지만, 복도에 모양이 비슷한 문이 여럿이라면 근처에서 잔차를 몇 번 줄이는 것만으로 올바른 문을 찾기는 어렵다.

**먼저 탐색한다.** Fast Correlative Scan Matcher는 이산적인 이동·회전 후보를 비교한다. 분기 한정 탐색은 한 후보 묶음이 얻을 수 있는 최고 점수의 상한을 이용해, 좋은 해를 이길 수 없는 영역을 건너뛴다. `Match`는 예측 주변의 창을, `MatchFullSubmap`은 서브맵 전체 범위를 대상으로 사용한다. 각각 `min_score`와 `global_localization_min_score`가 통과 기준이다. 이 단계에서 얻는 점수는 클수록 좋다. [분기 한정 탐색 원 논문](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/) · [후보 채택과 정밀 정합의 호출 순서](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/constraints/constraint_builder_2d.cc)

**통과한 후보만 Ceres로 다듬는다.** 서로 다른 두 노드–서브맵 쌍에서 최고 점수가 각각 0.58과 0.70이고, 둘 다 같은 근방 탐색 문턱 0.62를 쓴다고 하자. 첫 쌍은 그대로 종료된다. 이 구현은 최고 점수가 문턱을 엄격히 넘어야 하므로 0.62와 같은 값도 통과하지 못한다. 두 번째 쌍에서는 후보 자세를 초깃값으로 삼아 점을 격자에 다시 맞춘다. 이번에는 **병진과 회전의 벌점 기준도 모두 그 후보 자세**다. 함수는 ①과 같지만 설정은 `POSE_GRAPH.constraint_builder.ceres_scan_matcher`에서 온다. 이 단계의 Ceres 비용은 작을수록 좋다. 후보 점수 0.70을 가중치나 분산으로 바꿔 넣는 과정은 없다.

두 번째 쌍의 이산 후보가 (3.75 m, 2.00 m, 95°)이고, Ceres가 보간 격자에서 (3.80 m, 2.04 m, 93°)를 얻었다고 하자. 후보에서 (+5 cm, +4 cm), 거리로는 약 6.4 cm 이동하고 방향을 −2° 고친 것이다. 이 수치는 정밀 정합의 입출력을 읽는 예다.

**결과를 상대 좌표로 저장한다.** 계산에 쓰인 격자의 기준 좌표계를 M, 서브맵을 S, 노드를 N이라고 하자. T_AB는 B에서 표현한 좌표를 A로 옮기는 변환이다. 정합기는 M에서 본 노드 자세를 구했지만, 그래프가 보관할 측정 Z는 S에서 본 노드 자세다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>Z</mi><mrow><mi>S</mi><mi>N</mi></mrow></msub><mo>&#x0003D;</mo><msubsup><mi>T</mi><mrow><mi>M</mi><mi>S</mi></mrow><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mover><mi>T</mi><mo>&#x0005E;</mo></mover><mrow><mi>M</mi><mi>N</mi></mrow></msub><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>z</mi><mi>t</mi></msub><mo>&#x0003D;</mo><msubsup><mi>R</mi><mi>S</mi><mo>&#x022A4;</mo></msubsup><mo stretchy="false">&#x00028;</mo><msub><mover accent="true"><mi>t</mi><mo>&#x0005E;</mo></mover><mi>N</mi></msub><mo>&#x02212;</mo><msub><mi>t</mi><mi>S</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>z</mi><mi>&#x003B8;</mi></msub><mo>&#x0003D;</mo><msub><mover accent="true"><mi>&#x003B8;</mi><mo>&#x0005E;</mo></mover><mi>N</mi></msub><mo>&#x02212;</mo><msub><mi>&#x003B8;</mi><mi>S</mi></msub></mrow><annotation encoding="application/x-tex">Z_&#123;SN}=T_&#123;MS}^&#123;-1}\widehat T_&#123;MN},\qquad z_t=R_S^\top(\hat t_N-t_S),\qquad z_\theta=\hat\theta_N-\theta_S</annotation></semantics></math></div>

기호 위의 모자는 정밀 정합으로 추정한 값이다. 예를 들어 서브맵 원점이 M에서 (4.00, 1.00) m, 방향이 90°이고, 노드가 (3.80, 2.04) m, 93°라면 두 위치의 차이는 (−0.20, 1.04) m다. 이를 서브맵 축으로 −90° 돌리면 **Z = (1.04 m, 0.20 m, 3°)**가 된다. 이 상대 자세와 그래프용 병진·회전 가중치를 담은 `INTER_SUBMAP` 제약 하나가 생성된다. 예를 들어 `POSE_GRAPH.constraint_builder.loop_closure_rotation_weight`는 이렇게 만들어진 각도 측정을 전역 그래프가 얼마나 강하게 지킬지 정한다. 후보를 찾는 문턱이나 후보를 정밀화하는 회전 가중치와 따로 설정하는 이유다. [상대 자세와 제약 생성 코드](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/constraints/constraint_builder_2d.cc)

## ③ 출발점에서 40 cm 벗어났다 · 포즈 그래프 풀기
{: #graph}

오도메트리와 지역 정합을 이어 붙이면 복도의 작은 편차가 누적될 수 있다. ②에서 얻은 측정은 “이 노드에서 본 문틀이 예전 서브맵의 이 자리에 있었다”는 추가 단서다. 이제 Ceres가 움직이는 변수는 **그래프에 있는 서브맵과 노드의 전역 자세들**이다. 격자에 찍힌 개별 라이다 점을 매번 다시 입력하지 않아도, 서브맵 자체의 자세가 바뀌면 그 안에 놓인 벽 전체가 지도 위에서 이동한다.

서브맵 i와 노드 j의 전역 위치를 tᵢ, tⱼ, 방향각을 θᵢ, θⱼ라 하자. 현재 그래프가 예측하는 상대 이동은 두 위치의 차이를 i의 축으로 돌린 값이다. 아래 식의 부호는 Cartographer의 2D 구현과 같이 ‘측정에서 예측을 뺀 값’으로 썼다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>e</mi><mi>t</mi></msub><mo>&#x0003D;</mo><msub><mi>w</mi><mrow><mi>i</mi><mi>j</mi><mo>&#x0002C;</mo><mi>t</mi></mrow></msub><mrow><mo stretchy="true" fence="true" form="prefix">[</mo><msub><mi>z</mi><mi>t</mi></msub><mo>&#x02212;</mo><mi>R</mi><mo stretchy="false">&#x00028;</mo><msub><mi>&#x003B8;</mi><mi>i</mi></msub><msup><mo stretchy="false">&#x00029;</mo><mo>&#x022A4;</mo></msup><mo stretchy="false">&#x00028;</mo><msub><mi>t</mi><mi>j</mi></msub><mo>&#x02212;</mo><msub><mi>t</mi><mi>i</mi></msub><mo stretchy="false">&#x00029;</mo><mo stretchy="true" fence="true" form="postfix">]</mo></mrow><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>e</mi><mi>&#x003B8;</mi></msub><mo>&#x0003D;</mo><msub><mi>w</mi><mrow><mi>i</mi><mi>j</mi><mo>&#x0002C;</mo><mi>&#x003B8;</mi></mrow></msub><mspace width="0.167em" /><mrow><mi mathvariant="normal">w</mi><mi mathvariant="normal">r</mi><mi mathvariant="normal">a</mi><mi mathvariant="normal">p</mi></mrow><mspace width="negativethinmathspace" /><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><msub><mi>z</mi><mi>&#x003B8;</mi></msub><mo>&#x02212;</mo><mo stretchy="false">&#x00028;</mo><msub><mi>&#x003B8;</mi><mi>j</mi></msub><mo>&#x02212;</mo><msub><mi>&#x003B8;</mi><mi>i</mi></msub><mo stretchy="false">&#x00029;</mo><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow></mrow><annotation encoding="application/x-tex">e_t=w_&#123;ij,t}\left[z_t-R(\theta_i)^\top(t_j-t_i)\right],\qquad e_\theta=w_&#123;ij,\theta}\,\mathrm&#123;wrap}\!\left(z_\theta-(\theta_j-\theta_i)\right)</annotation></semantics></math></div>

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>F</mi><mi>G</mi></msub><mo>&#x0003D;</mo><mfrac><mn>1</mn><mn>2</mn></mfrac><munder><mo>&#x02211;</mo><mrow><mo stretchy="false">&#x00028;</mo><mi>i</mi><mo>&#x0002C;</mo><mi>j</mi><mo stretchy="false">&#x00029;</mo></mrow></munder><msub><mi>&#x003C1;</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><mo fence="false" stretchy="false">&#x02016;</mo><msub><mi>e</mi><mi>t</mi></msub><msup><mo fence="false" stretchy="false">&#x02016;</mo><mn>2</mn></msup><mo>&#x0002B;</mo><msubsup><mi>e</mi><mi>&#x003B8;</mi><mn>2</mn></msubsup><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow></mrow><annotation encoding="application/x-tex">F_G=\frac12\sum_&#123;(i,j)}\rho_&#123;ij}\left(\|e_t\|^2+e_\theta^2\right)</annotation></semantics></math></div>

zₜ, zθ는 저장해 둔 상대 측정이고 wᵢⱼ,ₜ와 wᵢⱼ,θ는 이 제약의 병진·회전 가중치다. wrap은 한 바퀴 차이를 접어서 동치인 각도 중 짧은 차이를 고른다. 예를 들어 179°와 −179°의 차이는 크기 2°로 처리한다. F_G는 노드–서브맵 제약 부분을 쓴 식이다. 실제 문제에는 연속 노드 사이의 지역 SLAM 상대 자세, 사용 가능한 오도메트리 등도 들어간다. `INTRA_SUBMAP`은 노드가 삽입될 때 생긴 서브맵과의 연결, `INTER_SUBMAP`은 ②처럼 별도 정합에서 얻은 연결이다. [2D 상대 자세 오차](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/optimization/cost_functions/cost_helpers_impl.h) · [그래프에 잔차를 넣는 코드](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/optimization/optimization_problem_2d.cc)

### 귀환 오차는 어느 시점에 얼마나 나뉠까?

한 축만 남겨 출발 x₀ = 0, 코너 x₁, 귀환 x₂로 줄인다. 두 이동 측정은 +2.00 m와 −1.60 m, 교육용 표준편차는 각각 0.20 m다. 출발 서브맵을 다시 맞춘 결과 x₂−x₀ = 0 ± 0.10 m라는 독립 제약을 얻었다고 하자. 이 축약 모형은 상대 이동 둘과 고정 기준점에 대한 귀환 제약 하나를 푼다. Huber 손실은 이 예제의 잔차 범위에서 제곱 구간을 사용한다고 둔다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mn>2</mn><mi>F</mi><mo>&#x0003D;</mo><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x02212;</mo><mn>2.00</mn><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msup><mn>0.20</mn><mn>2</mn></msup></mrow></mfrac><mo>&#x0002B;</mo><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>2</mn></msub><mo>&#x02212;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x0002B;</mo><mn>1.60</mn><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msup><mn>0.20</mn><mn>2</mn></msup></mrow></mfrac><mo>&#x0002B;</mo><mfrac><mrow><msubsup><mi>x</mi><mn>2</mn><mn>2</mn></msubsup></mrow><mrow><msup><mn>0.10</mn><mn>2</mn></msup></mrow></mfrac></mrow><annotation encoding="application/x-tex">2F=\frac&#123;(x_1-2.00)^2}&#123;0.20^2}+\frac&#123;(x_2-x_1+1.60)^2}&#123;0.20^2}+\frac&#123;x_2^2}&#123;0.10^2}</annotation></semantics></math></div>

귀환 제약을 빼면 (x₁, x₂) = (2.00, 0.40) m에서 두 이동 잔차가 모두 0이다. 세 항을 모두 쓰고 미분하면 2x₁−x₂ = 3.60, −x₁+5x₂ = −1.60이 된다. 풀면 **코너는 1.822 m, 귀환은 0.044 m**다. 마지막 점이 약 35.6 cm 움직일 때 이미 지나온 코너도 약 17.8 cm 움직인다. 귀환 측정에 불확실성이 있으므로 x₂를 정확히 0에 고정할 이유는 없다.

<figure class="lecture-figure" markdown="0"><a href="/assets/cartographer-ceres/graph.png" aria-label="크게 보기 · 코너와 귀환의 전후 위치를 두 행으로 표시한다. 중간 위치는 2.000 m에서 1.822 m로, 귀환은 0.400 m에서 0.044 m로 바뀐다."><img src="/assets/cartographer-ceres/graph.png" alt="코너와 귀환의 전후 위치를 두 행으로 표시한다. 중간 위치는 2.000 m에서 1.822 m로, 귀환은 0.400 m에서 0.044 m로 바뀐다." width="1258" height="620" loading="lazy"></a><figcaption>그림 3. 출발점을 고정한 1차원 그래프. 같은 루프 제약이 귀환 자세와 중간 자세를 서로 다른 양만큼 움직인다.</figcaption></figure>

**어떤 자세를 고정하나?** 상대 자세만 있으면 모든 자세를 함께 옮기거나 돌려도 상대 오차는 그대로다. 일반 매핑에서는 첫 서브맵을 고정해 전역 좌표의 기준을 잡는다. 저장된 지도를 동결해 쓰는 AMR 순수 측위에서는 동결 궤적에 속한 서브맵과 노드도 상수로 둔다. 그 지도에 연결된 새 주행의 자유 변수들이 보정된다. 그래프 풀이는 백그라운드에서 노드 수 등의 조건에 따라 실행되므로, 제약 한 개를 만든 순간과 전역 자세가 바뀌는 순간 사이에는 시차가 생길 수 있다. [그래프 스케줄링](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/2d/pose_graph_2d.cc) · [고정 변수 처리](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/optimization/optimization_problem_2d.cc)

### 다른 문을 같은 문으로 연결하면?

Cartographer는 노드–서브맵 제약 중 `INTER_SUBMAP` 잔차 블록에 Huber 손실을 붙인다. s는 병진과 회전의 가중 잔차 제곱합, a는 `huber_scale`이다. ρ(s)는 √s ≤ a일 때 s, 그보다 크면 2a√s−a²가 된다. 예를 들어 a = 1이고 가중 잔차의 길이가 4이면 보통 제곱은 16, Huber 값은 7이다. 앞의 ½까지 적용한 비용은 각각 8과 3.5다. 큰 오차가 그래프 전체를 끌어당기는 힘이 줄어든다. 여러 문이 정말 비슷해 잘못된 연결도 작은 잔차를 낸다면 Huber만으로 구별하기 어렵다. 그래서 ②의 후보 검증과 ③의 강건 손실은 각각 필요하다. [Huber 손실을 적용하는 제약](https://github.com/cartographer-project/cartographer/blob/2.0.0/cartographer/mapping/internal/optimization/optimization_problem_2d.cc)

## AMR 실측 · 회전 가중치를 높이면 정지한 로봇이 덜 흔들릴까?
{: #replay}

같은 전후방 라이다 bag, 지도, 초기 자세, 실행 파일을 사용해 1배속으로 세 번 재생했다. 설정에서 바꾼 것은 **지역 스캔 정합의 `TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight`** 하나다. 첫 15초를 제외하고, 독립적으로 정지로 판별한 두 구간에서 베이스 방향각의 최대값과 최소값 차이를 구했다. ±180°를 넘을 때 생기는 인위적인 점프는 각도를 연속으로 펼쳐 제거했다.

| 정지 구간 · 주행 시작 후 | 가중치 10 | 가중치 20 | 가중치 40 |
|---|---:|---:|---:|
| 126.5–128.5초의 방향각 폭 | 0.651° | **0.439°** | 1.184° |
| 236–238초의 방향각 폭 | 1.092° | 1.231° | **1.065°** |

첫 구간에서는 20일 때 방향각 폭이 가장 작았고, 두 번째 구간에서는 40일 때 가장 작았다. 여기서 가중치가 직접 바꾸는 양을 계산해 보자. 온라인 상관 정합이 제시한 각도에서 Ceres 자세가 정확히 1° 벗어나 있으면, 회전 비용은 ½(wθ·π/180)²다. 가중치 10, 20, 40을 대입하면 약 0.0152, 0.0609, 0.2437이 된다. **가중치를 두 배로 올리면 같은 각도 편차의 비용이 네 배가 된다.** 하지만 표에서 방향각 폭이 얼마나 달라질지는 이 식만으로 정해지지 않는다. 매 스캔마다 점군과 상관 정합 후보가 달라지고 다른 두 잔차도 함께 작용한다. 이 설정에서 회전 벌점이 붙는 기준은 상관 정합 후보의 방향이다. IMU는 그 앞단의 자세 예측에 기여할 수 있다.

*측정 근거는 AMR 프로젝트에서 같은 주행을 대상으로 작성한 회전 가중치 비교 보고서와 구간별 집계다.* 각 설정을 한 번씩 같은 호스트에서 동시에 재생했고, 0.2초 넘는 출력 공백이 재생별 37–45회 있었다. 기록 원본에서는 1회였다. 표가 측정한 것은 **정지 구간 내 흔들림**이다. 절대 방향의 참값과 얼마나 가까운지는 이 실험에서 측정하지 않았다. 이 두 구간의 순위가 바뀌는 것까지가 이 자료로 확인할 수 있는 결과다.

## NumPy 실습 · 세 단계의 입출력을 검산하기
{: #lab}

아래 코드는 복도 손계산에 사용한 숫자로 격자 정합 한 스텝, 후보 선별과 좌표 변환, 작은 그래프의 해를 재현한다. 두 후보는 서로 다른 노드–서브맵 쌍의 탐색 결과다. 두 번째의 연속 정합 결과는 좌표 변환을 확인할 수 있도록 앞 예제 값을 입력했다.

~~~python
import numpy as np

# ① δ는 로봇의 y 위치에 더하는 보정량(m)이다.
residual = np.array([2.5, 0.0])
jacobian = np.array([[10.0], [20.0]])
step, *_ = np.linalg.lstsq(jacobian, -residual, rcond=None)
updated = residual + jacobian @ step
print("y 보정 (m)", step.round(3))
print("보정 전후 비용", 0.5 * residual @ residual, 0.5 * updated @ updated)

# ② 탐색에서 통과한 후보만 후속 정밀 정합의 입력이 된다.
scores = np.array([0.58, 0.70])
print("정밀 정합에 들어갈 점수", scores[scores > 0.62])

def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])

submap_xy = np.array([4.00, 1.00])
refined_xy = np.array([3.80, 2.04])
submap_yaw, refined_yaw = np.deg2rad([90.0, 93.0])
relative_xy = rotation(submap_yaw).T @ (refined_xy - submap_xy)
relative_yaw = refined_yaw - submap_yaw
print("서브맵 기준 위치 (m), 방향 (°)", relative_xy.round(3), round(np.rad2deg(relative_yaw)))

# ③ x0 = 0. 각 행은 x1, x2-x1, x2에 대한 측정이다.
A = np.array([[1, 0], [-1, 1], [0, 1]])
z = np.array([2.0, -1.6, 0.0])
for loop_sigma in (0.10, 0.20):
    sigma = np.array([0.20, 0.20, loop_sigma])
    poses, *_ = np.linalg.lstsq(A / sigma[:, None], z / sigma, rcond=None)
    print("루프 표준편차 (m)", loop_sigma, "코너·귀환 (m)", poses.round(3))
~~~

출력에서 첫 번째 이동은 **−0.050 m**, 정밀 정합을 거쳐 저장하는 상대 자세는 **(1.04 m, 0.20 m, 3°)**, 보정한 코너와 귀환 위치는 **(1.822 m, 0.044 m)**다. 마지막 반복에서 루프 표준편차를 0.20 m로 키우면 귀환 위치가 **0.133 m**로 바뀐다. 같은 재방문 측정을 덜 믿었을 때 이동 기록이 해에 더 많이 남는 것이다.

## 로그에서 다시 찾을 세 질문
{: #check}

<details class="lecture-answer" markdown="0"><summary>지역 정합의 비용이 작아졌는데 옆 벽을 따라 전진한 거리가 틀릴 수 있을까?</summary><p>옆 벽을 따라 격자 비용이 일정하면 전진에 대한 자코비안이 거의 0이다. 가로 방향 정합이 좋아도 전진 오차는 남을 수 있다. 문틀처럼 다른 법선 방향의 점도 함께 확인한다.</p></details>

<details class="lecture-answer" markdown="0"><summary>탐색 최고 점수가 문턱에 미치지 못했다. 제약 정합의 Ceres 반복 횟수를 늘리면 될까?</summary><p>그 노드–서브맵 쌍은 Ceres를 호출하기 전에 반환된다. 먼저 어느 탐색 창과 문턱을 썼고, 왜 그 후보 점수가 낮았는지를 확인한다.</p></details>

<details class="lecture-answer" markdown="0"><summary>로봇은 정지했는데 이전 노드의 전역 자세까지 바뀌었다. 어느 결과를 확인해야 할까?</summary><p>새로 들어온 상대 제약과 포즈 그래프 최적화 시점을 확인한다. 현재 스캔 하나의 지역 정합은 이전 노드들의 전역 자세를 변수로 삼지 않는다.</p></details>
