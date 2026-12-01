---
title: "한 복도를 세 번 달리면 · LOAM, LIO-SAM, FAST-LIO2"
date: 2026-12-01
topics: [slam, fusion]
summary: "코너에서 휜 벽, 12 cm 어긋난 측정, 출발점의 문틀을 세 방법으로 해석합니다. 점–선·점–평면 정합, IMU 사전적분, 반복 칼만 갱신을 손계산과 파이썬으로 따라갑니다."
---

코너에서 로봇이 왼쪽으로 도는 0.1초 동안 라이다가 한 바퀴 돈다. 첫 번째 레이저가 찍은 문틀과 마지막 레이저가 찍은 문틀은 같은 자리에 서 있다. 그런데 점들을 그냥 한 장에 그리면 문틀이 벌어진다. 어느 점을 얼마나 돌려야 할까? 그렇게 고친 점이 여전히 지도 속 벽보다 12 cm 바깥에 있다면, 로봇 위치를 12 cm 옮겨도 될까?

LOAM, LIO-SAM, FAST-LIO2에 **동일한 실내 주행 기록**을 준다고 생각해 보자. 코너의 한 스캔에서 출발해 같은 점이 어떤 지도 요소와 짝을 이루는지, 그 오차가 현재 자세·IMU 바이어스·과거 경로 중 어디까지 전해지는지 따라간다. 아래 거리와 분산은 계산을 재현할 수 있도록 정한 교육용 수치다.

읽던 리뷰는 Zhang·Shi·Li의 *3D LiDAR SLAM: A survey*다. 459쪽 그림 1에서 라이다 단독 정합과 센서 융합의 분류를 보고, 464–465쪽에서 LOAM의 특징 추출과 정합을, 475–477쪽에서 라이다–관성 결합 방법들을 이어 읽을 수 있다. 리뷰의 분류를 뼈대로 삼고 각 알고리즘의 처리 순서와 식은 원 논문에서 확인했다. [리뷰 논문](https://doi.org/10.1111/phor.12497) · [LOAM](https://www.roboticsproceedings.org/rss10/p07.pdf) · [LIO-SAM](https://arxiv.org/abs/2007.00258) · [FAST-LIO2](https://arxiv.org/abs/2107.06829)

[공통 주행](#drive) · [스캔 왜곡 보정](#deskew) · [LOAM](#loam) · [LIO-SAM](#lio-sam) · [FAST-LIO2](#fast-lio2) · [귀환과 루프](#loop) · [파이썬 실습](#lab) · [확인 문제](#practice)

## 1. 같은 기록에서 세 장면 고르기
{: #drive}

지도 좌표는 출발점 S를 원점으로 잡는다. 처음 나아가는 쪽이 +x, 왼쪽이 +y, 위가 +z다. 로봇은 S에서 A까지 2 m 전진해 왼쪽으로 90° 돌고, B까지 1 m 이동했다가 같은 길로 돌아온다. A에서 회전하는 동안 옆 벽과 문틀, 문 너머 먼 반사점이 한 스캔에 들어온다. 돌아올 때는 출발할 때 본 표지를 다시 본다.

<figure class="lecture-figure" markdown="0"><a href="/assets/lidar-slam/route.png" aria-label="크게 보기 · S에서 A를 거쳐 B로 갔다 돌아오는 경로. A에서 옆 벽, 문틀, 전방 반사점을 본다."><img src="/assets/lidar-slam/route.png" alt="S에서 A를 거쳐 B로 갔다 돌아오는 경로. A에서 옆 벽, 문틀, 전방 반사점을 본다." width="1147" height="596" loading="lazy"></a><figcaption>그림 1. A에서 쏜 세 광선은 서로 다른 지도 요소를 만난다. 아래 계산에서는 좌우 흔들림, 전진 오차, 스캔 안의 회전을 따로 살펴본다.</figcaption></figure>

| 장면 | 세 방법에 공통인 기록 | 계산할 질문 |
|---|---|---|
| A에서 회전 | 라이다 10 Hz, 점마다 시각 기록. IMU 200 Hz. 한 스캔 동안 제자리에서 +9° 회전 | 처음 찍은 5 m 앞의 점은 스캔 끝 좌표계에서 어디인가? |
| 벽과 문틀 관측 | 기존 지도의 옆 벽은 y = 2.00 m. 예측 자세로 옮긴 벽점은 y = 2.12 m. 문틀의 앞면은 x = 4.00 m | 어느 측정이 앞뒤 오차를, 어느 측정이 좌우 오차를 줄이나? |
| S로 귀환 | x방향 이동 추정은 갈 때 +2.00 m, 올 때 −1.60 m. 같은 장소라는 독립 제약을 얻었다고 가정 | 40 cm 차이를 현재 위치와 중간 위치에 어떻게 나눌까? |

마지막 줄은 [앞 글의 복도 예제](/concepts/slam-algorithms/#shared-log)와 연결하기 위한 **축 하나로 줄인 오도메트리 요약값**이다. 세 프로그램에 휠 엔코더 값을 추가로 넣거나 실제 주행 데이터를 실행해 얻은 성능 수치는 아니다. 비교 조건은 시계를 맞춘 라이다·IMU, 알려진 센서 장착 위치, 움직이지 않는 벽, GPS 없는 실내다.

| 방법 | 이번 점을 어디에 맞추나? | IMU가 맡는 일 | 귀환 때 바뀔 수 있는 범위 |
|---|---|---|---|
| LOAM | 고른 모서리점·평면점을 직전 스윕의 선·면에 맞추고 주변 지도에 다시 정합 | 선택 사항. 원 논문의 IMU 보조 모드에서 스윕 내 운동 보상에 활용 | 원래 매핑에서는 현재 자세를 주변 지도에 정합 |
| LIO-SAM | 모서리점·평면점을 인근 키프레임으로 만든 특징 지도에 정합 | 점 시각 보정, 정합 초깃값, 키프레임 간 관성 제약과 바이어스 추정 | 검증된 루프 팩터를 추가하면 연결된 과거 키프레임도 갱신 |
| FAST-LIO2 | 샘플링한 라이다 점을 증분 지도에서 찾은 국소 평면에 직접 정합 | 스캔 끝 상태·공분산 예측, 점 시각 보정, 반복 필터의 사전분포 | 현재 상태와 국소 지도를 갱신. 원 방법에는 전역 루프 그래프가 없음 |

## 2. 한 점에는 취득 시각이 있다
{: #deskew}

라이다의 각 점은 **그 점을 쏜 순간 센서에서 본 좌표**다. 시각 τ에 찍은 점을 p라 하자. 좌표 변환 T_AB는 B에서 표시한 좌표를 A로 옮긴다. W는 지도, I는 IMU, L은 라이다다. 따라서 T_WI(t)는 시각 t에서의 IMU 자세, T_IL은 장착 후 고정된 라이다→IMU 변환이다. 회전과 이동을 함께 쓰기 위해 점의 맨 뒤에 1을 붙인 동차좌표를 쓴다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>T</mi><mrow><mi>W</mi><mi>L</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><mi>t</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><msub><mi>T</mi><mrow><mi>W</mi><mi>I</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><mi>t</mi><mo stretchy="false">&#x00029;</mo><msub><mi>T</mi><mrow><mi>I</mi><mi>L</mi></mrow></msub><mo>&#x0002C;</mo><mspace width="2em" /><msubsup><mover><mi>p</mi><mo stretchy="true">&#x000AF;</mo></mover><mi>k</mi><mrow><msub><mi>L</mi><mo>&#x0002A;</mo></msub></mrow></msubsup><mo>&#x0003D;</mo><msub><mi>T</mi><mrow><mi>W</mi><mi>L</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><msub><mi>t</mi><mo>&#x0002A;</mo></msub><msup><mo stretchy="false">&#x00029;</mo><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><msub><mi>T</mi><mrow><mi>W</mi><mi>L</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><msub><mi>&#x003C4;</mi><mi>k</mi></msub><mo stretchy="false">&#x00029;</mo><msubsup><mover><mi>p</mi><mo stretchy="true">&#x000AF;</mo></mover><mi>k</mi><mrow><msub><mi>L</mi><mrow><msub><mi>&#x003C4;</mi><mi>k</mi></msub></mrow></msub></mrow></msubsup></mrow><annotation encoding="application/x-tex">T_&#123;WL}(t)=T_&#123;WI}(t)T_&#123;IL},\qquad \bar p_k^&#123;L_*}=T_&#123;WL}(t_*)^&#123;-1}T_&#123;WL}(\tau_k)\bar p_k^&#123;L_&#123;\tau_k}}</annotation></semantics></math></div>

오른쪽부터 읽는다. τₖ는 k번째 점의 시각, t★는 점들을 모을 기준 시각이다. 오른쪽 변환으로 점을 지도에 올리고 왼쪽 역변환으로 기준 시각의 라이다에서 다시 본다. 윗줄의 막대는 동차좌표, 위첨자는 좌표계다. 여기서는 t★를 스캔 끝으로 통일했다. 스캔 시작을 기준으로 삼는 구현도 같은 식에서 t★만 바꿀 수 있다. **Deskew**는 이렇게 서로 다른 시각의 측정을 하나의 자세에서 본 점군으로 만드는 과정이다. 지도와의 정합은 그 뒤에 남아 있다.

### 5 m 앞 점이 왜 오른쪽으로 78 cm 움직일까?

첫 광선이 5 m 앞의 고정 반사점을 찍었고, 로봇은 그 자리에서 왼쪽으로 9° 돌았다. 계산 편의상 이 장면에서 라이다와 IMU 원점이 일치한다고 두자. 마지막 순간의 로봇에서 보면 같은 반사점은 오른쪽에 있어야 한다. 회전행렬 R_z(θ)는 위에서 내려다봤을 때 반시계 방향을 +로 한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>p</mi><mrow><mi mathvariant="normal">e</mi><mi mathvariant="normal">n</mi><mi mathvariant="normal">d</mi></mrow></msub><mo>&#x0003D;</mo><msub><mi>R</mi><mi>z</mi></msub><mo stretchy="false">&#x00028;</mo><mo>&#x02212;</mo><msup><mn>9</mn><mo>&#x02218;</mo></msup><mo stretchy="false">&#x00029;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>5</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>4.938</mn></mtd></mtr><mtr><mtd><mo>&#x02212;</mo><mn>0.782</mn></mtd></mtr></mtable><mo>&#x0005D;</mo><mtext>&#x000A0;</mtext><mrow><mi mathvariant="normal">m</mi></mrow><mo>&#x0002C;</mo><mspace width="2em" /><mi>d</mi><mo>&#x0003D;</mo><mn>2</mn><mi>s</mi><mi>sin</mi><mo stretchy="false">&#x00028;</mo><mo stretchy="false">&#x0007C;</mo><mi>&#x00394;</mi><mi>&#x003B8;</mi><mo stretchy="false">&#x0007C;</mo><mo>&#x0002F;</mo><mn>2</mn><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mn>0.785</mn><mtext>&#x000A0;</mtext><mrow><mi mathvariant="normal">m</mi></mrow></mrow><annotation encoding="application/x-tex">p_&#123;\rm end}=R_z(-9^\circ)\begin&#123;bmatrix}5\\0\end&#123;bmatrix}=\begin&#123;bmatrix}4.938\\-0.782\end&#123;bmatrix}\ &#123;\rm m},\qquad d=2s\sin(|\Delta\theta|/2)=0.785\ &#123;\rm m}</annotation></semantics></math></div>

s는 수평면에서 회전 중심부터 점까지의 거리 5 m, Δθ는 두 시각의 방향각 차다. d는 잘못 찍은 위치 (5, 0)과 올바른 위치 사이의 직선거리다. −0.782 m는 y성분이고 0.785 m는 두 점 사이의 거리다. 90°/s로 0.1초를 돌 때의 값이며, 전체 90° 코너 중 한 스캔만 잘라 냈다. 회전축과 라이다 원점이 떨어져 있거나 로봇이 전진하면 첫 식의 평행이동도 살아난다.

<figure class="lecture-figure" markdown="0"><a href="/assets/lidar-slam/deskew.png" aria-label="크게 보기 · 왼쪽으로 도는 로봇 기준에서 스캔 첫 점은 오른쪽으로 이동한다. 취득 시각이 끝에 가까울수록 보정 거리는 작아진다."><img src="/assets/lidar-slam/deskew.png" alt="왼쪽으로 도는 로봇 기준에서 스캔 첫 점은 오른쪽으로 이동한다. 취득 시각이 끝에 가까울수록 보정 거리는 작아진다." width="1224" height="565" loading="lazy"></a><figcaption>그림 2. 같은 5 m 반사점과 각속도로 계산한 스캔 내 시차의 효과. 왼쪽은 y 변화를 읽기 쉽게 두 축의 눈금을 다르게 잡았다. 기준 시각에 찍은 점의 보정량은 0이다.</figcaption></figure>

### IMU가 실제로 읽는 두 숫자

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>&#x003C9;</mi><mi>m</mi></msub><mo>&#x0003D;</mo><mi>&#x003C9;</mi><mo>&#x0002B;</mo><msub><mi>b</mi><mi>g</mi></msub><mo>&#x0002B;</mo><msub><mi>n</mi><mi>g</mi></msub><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>f</mi><mi>m</mi></msub><mo>&#x0003D;</mo><msup><mi>R</mi><mo>&#x022A4;</mo></msup><mo stretchy="false">&#x00028;</mo><msup><mi>a</mi><mi>W</mi></msup><mo>&#x02212;</mo><msup><mi>g</mi><mi>W</mi></msup><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><msub><mi>b</mi><mi>a</mi></msub><mo>&#x0002B;</mo><msub><mi>n</mi><mi>a</mi></msub></mrow><annotation encoding="application/x-tex">\omega_m=\omega+b_g+n_g,\qquad f_m=R^\top(a^W-g^W)+b_a+n_a</annotation></semantics></math></div>

ωₘ은 자이로 측정 각속도(rad/s), ω는 실제 각속도, b_g는 천천히 변하는 영점 오차, n_g는 측정 잡음이다. fₘ은 가속도계가 읽은 비력(m/s²), aᵂ는 지도에서 본 운동 가속도, gᵂ는 아래쪽 중력, R은 IMU→지도 회전이다. bₐ와 nₐ는 가속도계의 바이어스와 잡음이다. 수평으로 세워 둔 정지 IMU가 위쪽으로 약 +9.81 m/s²를 읽는 까닭이 두 번째 식에 있다. 지도에서의 가속도는 R(fₘ−bₐ)+gᵂ로 복원한다.

IMU 시각 간격은 0.005초다. 100 ms 스캔 하나에 20번의 적분 구간이 있어 스윕 안의 회전을 근사할 수 있다. 예를 들어 자이로 영점이 +1°/s 어긋나면 이 스캔 끝에서 0.1°가 더해진다. 5 m 점의 횡방향 차이는 약 8.7 mm다. 반면 90°/s 회전 중 센서 시계가 10 ms 어긋나면 0.9°, 같은 거리에서 약 7.9 cm다. 두 경우 모두 지도에서는 벽이 두꺼워 보일 수 있지만 고쳐야 할 값은 다르다.

## 3. LOAM · 문틀을 선으로, 벽을 면으로 읽기
{: #loam}

여기서는 예제의 회전식 라이다가 한 바퀴 모은 점들을 한 **스윕**으로 잡는다. LOAM 원 논문의 왕복식 장치에서는 한쪽 방향으로 훑는 구간이 한 스윕이다. 촘촘한 한 스캔에서 정합에 쓸 점들을 골라, 빠른 오도메트리와 느린 매핑에 나눠 쓴다. 처음부터 모든 점을 큰 지도에서 찾는 계산을 피하면서 스윕 사이의 운동을 연속으로 추적하기 위한 설계다. [Zhang·Singh, 특징 추출·오도메트리·매핑 절](https://www.roboticsproceedings.org/rss10/p07.pdf)

### ① 스캔 링 안에서 점 고르기

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>c</mi><mi>i</mi></msub><mo>&#x0003D;</mo><mfrac><mrow><mrow><mo stretchy="true" fence="true" form="prefix">&#x02016;</mo><msub><mo>&#x02211;</mo><mrow><mi>j</mi><mo>&#x02208;</mo><msub><mi>S</mi><mi>i</mi></msub></mrow></msub><mo stretchy="false">&#x00028;</mo><msub><mi>p</mi><mi>i</mi></msub><mo>&#x02212;</mo><msub><mi>p</mi><mi>j</mi></msub><mo stretchy="false">&#x00029;</mo><mo stretchy="true" fence="true" form="postfix">&#x02016;</mo></mrow></mrow><mrow><mo stretchy="false">&#x0007C;</mo><msub><mi>S</mi><mi>i</mi></msub><mo stretchy="false">&#x0007C;</mo><mspace width="0.167em" /><mo fence="false" stretchy="false">&#x02016;</mo><msub><mi>p</mi><mi>i</mi></msub><mo fence="false" stretchy="false">&#x02016;</mo></mrow></mfrac></mrow><annotation encoding="application/x-tex">c_i=\frac&#123;\left\|\sum_&#123;j\in S_i}(p_i-p_j)\right\|}&#123;|S_i|\,\|p_i\|}</annotation></semantics></math></div>

pᵢ는 라이다에서 본 후보 점의 3차원 좌표(m), Sᵢ는 같은 스캔 링에서 양옆에 있는 이웃의 인덱스 집합, |Sᵢ|는 이웃 수다. 분자에서는 각 이웃이 중심점에서 얼마나 치우쳤는지를 벡터로 더한다. 평평한 벽을 비슷한 간격으로 찍으면 양옆 차이가 대체로 상쇄된다. 분모의 거리와 이웃 수로 정규화한 cᵢ는 무차원 매끄러움 지표다. 문틀처럼 방향이 꺾인 곳에서는 값이 커질 수 있다.

수치로 보자. 같은 링에서 pᵢ = (4, 0, 0)이고 축약한 양옆 두 점이 (4, −0.1, 0), (4, +0.1, 0)이면 cᵢ = 0이다. 오른쪽 점의 x가 4.4가 되면 분자 크기가 0.4 m로 바뀌고 cᵢ = 0.4/(2×4) = 0.05다. 원 논문은 링을 구간별로 나눠 높은 값과 낮은 값을 고르고 이웃의 중복 선택을 억제한다. 가려짐 경계나 빔이 표면을 스치듯 닿는 곳은 불안정해 후보에서 배제한다. 높은 점수 하나만 보고 실제 모서리라고 확정할 수 없는 이유다.

### ② 선택한 한 점에 대응하는 선·평면 찾기

현재 자세 후보를 회전 R과 이동 t라 하고, 시간 보정이 반영된 점 p가 이 후보에서 u = Rp+t가 된다고 하자. u와 지도 요소는 같은 좌표계에서 비교한다. 직전 스윕에 맞출 때에는 그 스윕을 기준으로 삼으면 된다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>d</mi><mrow><mi>&#x02113;</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mfrac><mrow><mo fence="false" stretchy="false">&#x02016;</mo><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo>&#x02212;</mo><mi>a</mi><mo stretchy="false">&#x00029;</mo><mo>&#x000D7;</mo><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo>&#x02212;</mo><mi>b</mi><mo stretchy="false">&#x00029;</mo><mo fence="false" stretchy="false">&#x02016;</mo></mrow><mrow><mo fence="false" stretchy="false">&#x02016;</mo><mi>a</mi><mo>&#x02212;</mo><mi>b</mi><mo fence="false" stretchy="false">&#x02016;</mo></mrow></mfrac><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mi>&#x003C0;</mi></msub><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><msup><mi>n</mi><mo>&#x022A4;</mo></msup><mo stretchy="false">&#x00028;</mo><mi>u</mi><mo>&#x02212;</mo><mi>q</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">d_&#123;\ell}(u)=\frac&#123;\|(u-a)\times(u-b)\|}&#123;\|a-b\|},\qquad r_\pi(u)=n^\top(u-q)</annotation></semantics></math></div>

a, b는 같은 모서리 위 서로 다른 두 점, ×는 외적이다. 분자의 크기는 밑변 a–b와 점 u가 만드는 평행사변형 넓이(m²), 분모는 밑변 길이(m)다. 몫은 점에서 **선까지 수직거리**(m)다. 오른쪽 식에서 q는 평면 위 한 점, n은 길이가 1인 평면 법선이다. rπ는 **법선 방향의 부호 있는 거리**(m)라서 어느 쪽으로 벗어났는지도 알려 준다. 일직선에 놓이지 않은 세 점 q₁, q₂, q₃가 있으면 두 변의 외적을 정규화해 n을 구한다. n의 부호를 뒤집으면 잔차 부호도 뒤집히고 제곱 비용은 같다.

우리 문틀의 수직선은 a = (4, 2, 0), b = (4, 2, 2)다. 문틀 점의 예측 위치 uₑ = (4.20, 2.12, 1)이면 선 거리의 제곱은 0.20²+0.12², 거리는 **0.233 m**다. 높이 z를 0.3 m 잘못 올려도 이 수직선까지의 거리는 같다. 옆 벽에서는 q = (3, 2, 1), n = (0, 1, 0), u = (3, 2.12, 1)을 대입하면 **rπ = +0.12 m**다. 이제 x를 20 cm 움직여도 벽 잔차는 그대로다. 문틀 옆에 폭이 있는 앞면까지 보이면 법선 (1, 0, 0)이 앞뒤 오차 +0.20 m를 알려 준다.

<figure class="lecture-figure" markdown="0"><a href="/assets/lidar-slam/geometry.png" aria-label="크게 보기 · 위에서 본 옆 벽과 문틀. 벽점에서 수선까지 0.12 m, 문틀점에서 수직 모서리까지 약 0.233 m다."><img src="/assets/lidar-slam/geometry.png" alt="위에서 본 옆 벽과 문틀. 벽점에서 수선까지 0.12 m, 문틀점에서 수직 모서리까지 약 0.233 m다." width="1209" height="550" loading="lazy"></a><figcaption>그림 3. 평면에는 법선 방향, 수직 모서리에는 수평 두 방향의 오차가 남는다. 점–선 거리는 위에서 보았을 때 두 점 사이의 거리로 읽힌다.</figcaption></figure>

### ③ 두 번의 정합에서 무엇이 달라지나?

**빠른 오도메트리**는 현재 모서리점에 대해 직전 스윕의 서로 다른 링에서 선을 지지할 점을, 평면점에 대해서는 삼각형을 만들 수 있는 세 점을 찾는다. 스윕 안에서 각 점이 찍힌 시간 비율로 운동을 보간해 점을 옮기고, 대응 기하와 자세를 반복해서 고친다. **느린 매핑**은 누적된 주변 지도에서 이웃을 여럿 모은다. 모서리 후보에서는 이웃이 한 방향으로 길게 늘어섰는지 보고, 평면 후보에서는 한 평면으로 근사되는지 확인한다. 오도메트리로 얻은 자세에서 시작해 지도 기준 자세를 정밀화한다. 두 단계에서 같은 이름의 잔차를 써도 대응을 찾는 점 집합과 시간 범위가 다르다. [LOAM 원 논문, 오도메트리와 매핑](https://www.roboticsproceedings.org/rss10/p07.pdf)

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>E</mi><mo stretchy="false">&#x00028;</mo><mi>R</mi><mo>&#x0002C;</mo><mi>t</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><munder><mo>&#x02211;</mo><mrow><mi>i</mi><mo>&#x02208;</mo><mi mathvariant="script">E</mi></mrow></munder><msub><mi>w</mi><mi>i</mi></msub><msubsup><mi>d</mi><mrow><mi>&#x02113;</mi><mo>&#x0002C;</mo><mi>i</mi></mrow><mn>2</mn></msubsup><mo>&#x0002B;</mo><munder><mo>&#x02211;</mo><mrow><mi>j</mi><mo>&#x02208;</mo><mi mathvariant="script">P</mi></mrow></munder><msub><mi>w</mi><mi>j</mi></msub><msubsup><mi>r</mi><mrow><mi>&#x003C0;</mi><mo>&#x0002C;</mo><mi>j</mi></mrow><mn>2</mn></msubsup></mrow><annotation encoding="application/x-tex">E(R,t)=\sum_&#123;i\in\mathcal E}w_i d_&#123;\ell,i}^2+\sum_&#123;j\in\mathcal P}w_j r_&#123;\pi,j}^2</annotation></semantics></math></div>

ℰ는 대응 선을 찾은 모서리점, 𝒫는 대응 평면을 찾은 평면점이다. w는 각 대응의 영향력을 정하는 가중치다. 예를 들어 가중치가 같고 회전은 이미 알려졌으며 서로 수직인 두 평면만 보면, 비용은 (0.20+δx)²+(0.12+δy)²다. 최소점은 δx = −0.20 m, δy = −0.12 m다. 앞면이 사라지고 옆 벽만 남으면 δx가 식에서 사라진다. 반복 횟수를 늘려도 이 관측만으로 전후 이동은 결정되지 않는다. 실제 6자유도 정합은 여러 점으로 회전까지 함께 추정한다.

실제로 R과 t를 한꺼번에 구할 때는 현재 자세 근방에서 각 잔차의 변화를 직선으로 근사한다. 원 논문이 쓰는 Levenberg–Marquardt 단계를 한 가지 표기로 쓰면 다음과 같다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mo stretchy="false">&#x00028;</mo><msup><mi>J</mi><mo>&#x022A4;</mo></msup><mi>W</mi><mi>J</mi><mo>&#x0002B;</mo><mi>&#x003BB;</mi><mi>D</mi><mo stretchy="false">&#x00029;</mo><mi>&#x003B4;</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><msup><mi>J</mi><mo>&#x022A4;</mo></msup><mi>W</mi><mi>e</mi></mrow><annotation encoding="application/x-tex">(J^\top WJ+\lambda D)\delta=-J^\top W e</annotation></semantics></math></div>

e는 현재의 점–선·점–평면 잔차를 모은 벡터, J는 자세를 조금 바꿀 때 각 잔차가 변하는 비율, W는 가중치 행렬이다. D는 양의 대각 스케일 행렬이고 λ는 한 번에 지나치게 크게 움직이는 것을 막는 감쇠 계수다. δ는 작은 회전과 이동이다. 구한 δ를 현재 자세에 적용하고 다시 잔차를 읽는다. 위의 옆 벽만 있는 경우처럼 J에 전후 이동 정보가 없으면 감쇠로 계산을 안정화할 수는 있어도 새 관측 정보를 얻지는 못한다.

**IMU를 빼면?** 원래 LOAM은 라이다만으로도 작동한다. 스윕 안에서 거의 일정한 각속도와 선속도를 가정해 운동을 보간한다. 원 논문의 IMU 보조 실험에서는 고주파 자세와 가속도 정보를 이용해 스윕 중 회전과 비등속 운동의 영향을 먼저 줄인다. 그 점군에 라이다 오도메트리와 매핑을 적용해 남은 자세 오차를 줄인다. 바이어스와 그 공분산을 라이다와 함께 푸는 관성 팩터나 반복 칼만 갱신은 원래 LOAM의 구성에 들어 있지 않다. [LOAM 원 논문, IMU 보조 실험](https://www.roboticsproceedings.org/rss10/p07.pdf)

## 4. LIO-SAM · 두 키프레임 사이에 IMU가 남기는 기록
{: #lio-sam}

LIO-SAM도 옆 벽은 평면, 문틀 모서리는 선으로 정합한다. 차이는 라이다가 다음 스캔을 찍기 전부터 생긴다. IMU로 점을 시간 보정하고 정합 초깃값을 예측한다. 새 키프레임에서는 이웃 키프레임들의 특징점을 같은 지도 좌표계로 옮겨 모서리 지도와 평면 지도를 만든다. 여기에 현재 특징점을 맞춰 얻은 상대 자세와, 같은 기간 IMU가 설명하는 운동이 서로 맞아야 한다. [Shan 등, §III](https://arxiv.org/pdf/2007.00258)

### ① 200 Hz 관측을 한 구간의 ΔR, Δv, Δp로 묶기

키프레임 i에서 j 사이 경과 시간을 Δt라 하자. IMU 한 샘플의 간격은 h다. 아래는 이해를 위해 구간 안에서 한 샘플의 각속도와 비력을 고정한 적분이다. 초기값은 ΔR = I, Δv = 0, Δp = 0이다. 오른쪽 항은 모두 갱신 전의 값으로 계산한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x00394;</mi><msub><mi>R</mi><mrow><mi>k</mi><mo>&#x0002B;</mo><mn>1</mn></mrow></msub><mo>&#x0003D;</mo><mi>&#x00394;</mi><msub><mi>R</mi><mi>k</mi></msub><mspace width="0.167em" /><mrow><mi mathvariant="normal">E</mi><mi mathvariant="normal">x</mi><mi mathvariant="normal">p</mi></mrow><mo stretchy="false">&#x00028;</mo><mo stretchy="false">&#x00028;</mo><msub><mi>&#x003C9;</mi><mrow><mi>m</mi><mo>&#x0002C;</mo><mi>k</mi></mrow></msub><mo>&#x02212;</mo><msub><mi>b</mi><mi>g</mi></msub><mo stretchy="false">&#x00029;</mo><mi>h</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">\Delta R_&#123;k+1}=\Delta R_k\,\mathrm&#123;Exp}((\omega_&#123;m,k}-b_g)h)</annotation></semantics></math></div>

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>&#x00394;</mi><msub><mi>v</mi><mrow><mi>k</mi><mo>&#x0002B;</mo><mn>1</mn></mrow></msub><mo>&#x0003D;</mo><mi>&#x00394;</mi><msub><mi>v</mi><mi>k</mi></msub><mo>&#x0002B;</mo><mi>&#x00394;</mi><msub><mi>R</mi><mi>k</mi></msub><mo stretchy="false">&#x00028;</mo><msub><mi>f</mi><mrow><mi>m</mi><mo>&#x0002C;</mo><mi>k</mi></mrow></msub><mo>&#x02212;</mo><msub><mi>b</mi><mi>a</mi></msub><mo stretchy="false">&#x00029;</mo><mi>h</mi><mo>&#x0002C;</mo><mspace width="2em" /><mi>&#x00394;</mi><msub><mi>p</mi><mrow><mi>k</mi><mo>&#x0002B;</mo><mn>1</mn></mrow></msub><mo>&#x0003D;</mo><mi>&#x00394;</mi><msub><mi>p</mi><mi>k</mi></msub><mo>&#x0002B;</mo><mi>&#x00394;</mi><msub><mi>v</mi><mi>k</mi></msub><mi>h</mi><mo>&#x0002B;</mo><mfrac><mrow><mn>1</mn></mrow><mrow><mn>2</mn></mrow></mfrac><mi>&#x00394;</mi><msub><mi>R</mi><mi>k</mi></msub><mo stretchy="false">&#x00028;</mo><msub><mi>f</mi><mrow><mi>m</mi><mo>&#x0002C;</mo><mi>k</mi></mrow></msub><mo>&#x02212;</mo><msub><mi>b</mi><mi>a</mi></msub><mo stretchy="false">&#x00029;</mo><msup><mi>h</mi><mn>2</mn></msup></mrow><annotation encoding="application/x-tex">\Delta v_&#123;k+1}=\Delta v_k+\Delta R_k(f_&#123;m,k}-b_a)h,\qquad \Delta p_&#123;k+1}=\Delta p_k+\Delta v_k h+\frac&#123;1}&#123;2}\Delta R_k(f_&#123;m,k}-b_a)h^2</annotation></semantics></math></div>

Exp는 작은 회전벡터(rad)를 3차원 회전행렬로 바꾼다. ΔRₖ는 k시각 IMU 좌표에서 키프레임 i 좌표로 비력을 돌려 놓는다. Δv와 Δp는 i의 좌표축에서 누적한 비력의 1회·2회 적분(m/s, m)이다. 이 둘에는 아직 지도 좌표 중력과 출발 속도를 합치지 않았다. 키프레임 상태가 바뀌어도 구간의 관성 측정을 요약해 재사용할 수 있어 **사전적분**이라 한다. 실제 사전적분은 함께 누적한 공분산과 바이어스 민감도로 신뢰도와 작은 바이어스 변화까지 반영한다. [관성 사전적분의 유도](https://arxiv.org/abs/1512.02363)

### ② 예측 상태와 사전적분이 같은 운동을 말하는가?

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mi>R</mi></msub><mo>&#x0003D;</mo><mrow><mi mathvariant="normal">L</mi><mi mathvariant="normal">o</mi><mi mathvariant="normal">g</mi></mrow><mspace width="negativethinmathspace" /><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><mi>&#x00394;</mi><msubsup><mi>R</mi><mrow><mi>i</mi><mi>j</mi></mrow><mrow><mo>&#x022A4;</mo></mrow></msubsup><msubsup><mi>R</mi><mi>i</mi><mo>&#x022A4;</mo></msubsup><msub><mi>R</mi><mi>j</mi></msub><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mi>v</mi></msub><mo>&#x0003D;</mo><msubsup><mi>R</mi><mi>i</mi><mo>&#x022A4;</mo></msubsup><mo stretchy="false">&#x00028;</mo><msub><mi>v</mi><mi>j</mi></msub><mo>&#x02212;</mo><msub><mi>v</mi><mi>i</mi></msub><mo>&#x02212;</mo><msup><mi>g</mi><mi>W</mi></msup><mi>&#x00394;</mi><mi>t</mi><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><mi>&#x00394;</mi><msub><mi>v</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub></mrow><annotation encoding="application/x-tex">r_R=\mathrm&#123;Log}\!\left(\Delta R_&#123;ij}^&#123;\top}R_i^\top R_j\right),\qquad r_v=R_i^\top(v_j-v_i-g^W\Delta t)-\Delta v_&#123;ij}</annotation></semantics></math></div>

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mi>p</mi></msub><mo>&#x0003D;</mo><msubsup><mi>R</mi><mi>i</mi><mo>&#x022A4;</mo></msubsup><mo stretchy="false">&#x00028;</mo><msub><mi>p</mi><mi>j</mi></msub><mo>&#x02212;</mo><msub><mi>p</mi><mi>i</mi></msub><mo>&#x02212;</mo><msub><mi>v</mi><mi>i</mi></msub><mi>&#x00394;</mi><mi>t</mi><mo>&#x02212;</mo><mfrac><mrow><mn>1</mn></mrow><mrow><mn>2</mn></mrow></mfrac><msup><mi>g</mi><mi>W</mi></msup><mi>&#x00394;</mi><msup><mi>t</mi><mn>2</mn></msup><mo stretchy="false">&#x00029;</mo><mo>&#x02212;</mo><mi>&#x00394;</mi><msub><mi>p</mi><mrow><mi>i</mi><mi>j</mi></mrow></msub></mrow><annotation encoding="application/x-tex">r_p=R_i^\top(p_j-p_i-v_i\Delta t-\frac&#123;1}&#123;2}g^W\Delta t^2)-\Delta p_&#123;ij}</annotation></semantics></math></div>

Rᵢ, pᵢ, vᵢ는 지도에서 본 키프레임 i의 방향·위치·속도, j는 다음 키프레임이다. ΔRᵢⱼ, Δvᵢⱼ, Δpᵢⱼ는 해당 구간에서 바이어스를 반영한 사전적분값이다. 첫 항의 Log는 두 상대 회전의 차이를 3성분 회전벡터(rad)로 만든다. rᵥ(m/s)에서는 중력이 만든 속도 변화를 빼고, rₚ(m)에서는 출발 속도와 중력으로 설명되는 이동까지 뺀다. Rᵢᵀ가 두 비교량의 좌표축을 맞춘다. 바이어스는 시간에 따라 조금씩 변한다는 가정으로 인접 상태를 연결한다.

정지한 로봇으로 부호를 확인하자. 수평 자세로 1초 동안 서 있고 바이어스가 0이면 Δv의 z성분은 +9.81 m/s, Δp의 z성분은 +4.905 m다. 실제 위치와 속도는 전후가 같다. 위 잔차에 g_z = −9.81을 넣으면 각각 +9.81−9.81 = 0, +4.905−4.905 = 0이다. 사전적분의 Δp를 그대로 지도상 이동으로 읽으면 정지한 로봇이 공중으로 떠오른다.

### ③ 문틀에서 얻은 상대 자세를 그래프에 넣기

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>r</mi><mi>L</mi></msub><mo>&#x0003D;</mo><mrow><mi mathvariant="normal">L</mi><mi mathvariant="normal">o</mi><mi mathvariant="normal">g</mi></mrow><mspace width="negativethinmathspace" /><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><msubsup><mi>Z</mi><mrow><mi>i</mi><mi>j</mi></mrow><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msubsup><mi>T</mi><mi>i</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mi>T</mi><mi>j</mi></msub><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow><mo>&#x0002C;</mo><mspace width="2em" /><mi>E</mi><mo>&#x0003D;</mo><munder><mo>&#x02211;</mo><mi>f</mi></munder><msubsup><mi>r</mi><mi>f</mi><mo>&#x022A4;</mo></msubsup><msubsup><mi>&#x003A3;</mi><mi>f</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msubsup><msub><mi>r</mi><mi>f</mi></msub></mrow><annotation encoding="application/x-tex">r_L=\mathrm&#123;Log}\!\left(Z_&#123;ij}^&#123;-1}T_i^&#123;-1}T_j\right),\qquad E=\sum_f r_f^\top\Sigma_f^&#123;-1}r_f</annotation></semantics></math></div>

Tᵢ와 Tⱼ는 공통 몸체 기준의 지도 자세다. Tᵢ⁻¹Tⱼ는 두 자세에서 예측한 상대 변환, Zᵢⱼ는 특징 지도에 정합해 얻은 같은 방향의 상대 변환이다. 둘이 같으면 괄호 안이 항등변환이 되어 r_L은 0이다. 여기서 Log는 3차원 강체 변환을 회전과 병진을 담은 6성분 오차로 보낸다. f는 관성·라이다·루프 등 각 제약, Σ_f는 그 제약의 공분산이다. 역공분산은 정밀한 방향의 오차에 더 큰 비용을 부여하고 m와 rad 등 서로 다른 단위를 반영한다. 출발 자세에 기준을 잡고 iSAM2로 새 제약이 관련된 변수들을 갱신한다. [LIO-SAM 원 논문](https://arxiv.org/pdf/2007.00258)

A에서 왼쪽으로 도는 스캔의 양 끝을 두 상태로 잡아 한 성분만 손으로 풀어 보자. 200 Hz 자이로가 90°/s를 읽으면 샘플 구간마다 0.45°, 20구간의 상대 회전은 +9°다. 문틀과 벽의 특징 정합이 +8°를 제시했다고 하자. 두 측정이 독립이고 교육용 표준편차를 각각 2°와 1°로 두면, 상대 요각 θ에 대한 비용은 ((θ−9)/2)²+((θ−8)/1)²다. 최소점은 **+8.2°**다. 기하 관측이 약해져 두 번째 표준편차가 커지면 해는 +9° 쪽으로 움직인다. 이 예는 작은 한 축 회전만 떼어 각도를 도(°)로 일관되게 썼다. 실제 키프레임은 이동·회전 등의 기준을 충족할 때 생성된다.

우리 복도에서 벽 잔차가 +0.12 m라고 해서 그 한 점을 과거 모든 키프레임에 직접 연결하지는 않는다. 여러 특징의 정합으로 키프레임 상대 자세를 얻는다. 라이다 자세 보정은 관성 추정에도 전해져 속도와 바이어스가 다음 예측에 쓰인다. **논문의 팩터 설명과 공개 ROS 1 코드의 저장 구조를 구분하면** 코드를 읽기 쉽다. 공개 구현은 지도용 키프레임 포즈 그래프를 계속 유지하고, 별도의 IMU 사전적분 그래프에서 라이다 보정을 받아 상태·바이어스를 추정하며 주기적으로 그래프를 재설정한다. [저자 저장소의 시스템 구조](https://github.com/TixiaoShan/LIO-SAM#system-architecture)

## 5. FAST-LIO2 · 점을 직접 쓰고 한 스캔의 상태를 반복해서 고치기
{: #fast-lio2}

FAST-LIO2에서 같은 문틀 스캔이 들어왔다. 먼저 IMU로 스캔 끝의 상태와 공분산을 예측한다. 스캔 안의 운동을 되짚어 각 점을 끝 시각으로 옮긴다. 그다음 다운샘플링한 라이다 점을 지도에 투영하고 가까운 지도점들에 국소 평면이 성립하는지 검사한다. 각 점을 미리 모서리·평면 특징으로 분류할 필요가 없다. 날카로운 문틀 선에 두 면의 점이 뒤섞이면 평면 적합 검사를 통과하지 못할 수 있다. 대신 바로 옆의 평평한 문설주 앞면이 x방향 정보를 제공한다. [Xu 등, §IV와 알고리즘 1](https://arxiv.org/abs/2107.06829)

### ① IMU가 주는 것은 자세 초깃값과 그 불확실성이다

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msubsup><mi>a</mi><mi>k</mi><mi>W</mi></msubsup><mo>&#x0003D;</mo><msub><mi>R</mi><mi>k</mi></msub><mo stretchy="false">&#x00028;</mo><msub><mi>f</mi><mrow><mi>m</mi><mo>&#x0002C;</mo><mi>k</mi></mrow></msub><mo>&#x02212;</mo><msub><mi>b</mi><mi>a</mi></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><msup><mi>g</mi><mi>W</mi></msup><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>p</mi><mrow><mi>k</mi><mo>&#x0002B;</mo><mn>1</mn></mrow></msub><mo>&#x0003D;</mo><msub><mi>p</mi><mi>k</mi></msub><mo>&#x0002B;</mo><msub><mi>v</mi><mi>k</mi></msub><mi>h</mi><mo>&#x0002B;</mo><mfrac><mrow><mn>1</mn></mrow><mrow><mn>2</mn></mrow></mfrac><msubsup><mi>a</mi><mi>k</mi><mi>W</mi></msubsup><msup><mi>h</mi><mn>2</mn></msup></mrow><annotation encoding="application/x-tex">a_k^W=R_k(f_&#123;m,k}-b_a)+g^W,\qquad p_&#123;k+1}=p_k+v_k h+\frac&#123;1}&#123;2} a_k^W h^2</annotation></semantics></math></div>

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msubsup><mi>P</mi><mrow><mi>k</mi><mo>&#x0002B;</mo><mn>1</mn></mrow><mrow><mo>&#x02212;</mo></mrow></msubsup><mo>&#x0003D;</mo><msub><mi>F</mi><mi>k</mi></msub><msub><mi>P</mi><mi>k</mi></msub><msubsup><mi>F</mi><mi>k</mi><mo>&#x022A4;</mo></msubsup><mo>&#x0002B;</mo><msub><mi>G</mi><mi>k</mi></msub><msub><mi>Q</mi><mi>k</mi></msub><msubsup><mi>G</mi><mi>k</mi><mo>&#x022A4;</mo></msubsup></mrow><annotation encoding="application/x-tex">P_&#123;k+1}^&#123;-}=F_k P_k F_k^\top+G_k Q_k G_k^\top</annotation></semantics></math></div>

첫 줄은 한 IMU 간격 h 동안의 위치 예측이다. 속도에는 aᵂh를 더하고, 방향은 바이어스를 뺀 각속도로 적분한다. 두 번째 줄의 Pₖ는 자세·속도·바이어스 등 **작은 상태 오차** 사이의 공분산, Fₖ는 오차가 다음 시각에 전해지는 선형화 행렬, Gₖ는 이산 잡음을 상태에 전달하는 행렬, Qₖ는 그 잡음의 공분산이다. 위첨자 −는 새 라이다 관측을 반영하기 전이고, ⊤는 전치다. 자이로 바이어스 오차가 쌓이면 방향 예측도 흔들리므로 P에는 서로 다른 상태 성분 간의 상관이 생긴다. 원 방법의 상태에는 중력과 라이다–IMU 장착 변환도 포함될 수 있다. 이 글에서는 그 장착 변환을 아는 것으로 뒀다.

### ② 이 점을 지도에 올리면 이웃 평면 위에 있어야 한다

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msub><mi>u</mi><mi>k</mi></msub><mo>&#x0003D;</mo><msub><mi>R</mi><mrow><mi>W</mi><mi>I</mi></mrow></msub><mo stretchy="false">&#x00028;</mo><msub><mi>R</mi><mrow><mi>I</mi><mi>L</mi></mrow></msub><msubsup><mi>p</mi><mi>k</mi><mrow><msub><mi>L</mi><mo>&#x0002A;</mo></msub></mrow></msubsup><mo>&#x0002B;</mo><msub><mi>t</mi><mrow><mi>I</mi><mi>L</mi></mrow></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0002B;</mo><msub><mi>t</mi><mrow><mi>W</mi><mi>I</mi></mrow></msub><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>r</mi><mi>k</mi></msub><mo>&#x0003D;</mo><msubsup><mi>n</mi><mi>k</mi><mo>&#x022A4;</mo></msubsup><mo stretchy="false">&#x00028;</mo><msub><mi>u</mi><mi>k</mi></msub><mo>&#x02212;</mo><msub><mi>q</mi><mi>k</mi></msub><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">u_k=R_&#123;WI}(R_&#123;IL}p_k^&#123;L_*}+t_&#123;IL})+t_&#123;WI},\qquad r_k=n_k^\top(u_k-q_k)</annotation></semantics></math></div>

pₖ는 끝 시각으로 보정한 점이다. R_IL, t_IL로 IMU에 옮긴 뒤 R_WI, t_WI로 지도에 올린다. 지도에서 uₖ 주변의 최근접 이웃들을 찾아 유효한 평면을 맞춘다. qₖ는 그 위 한 점, nₖ는 단위 법선, rₖ는 부호 있는 수직거리(m)다. ikd-Tree는 지도점의 최근접 이웃 검색과 증분 삽입·삭제를 맡는 자료구조다. 트리가 자세를 추정하는 것은 아니며, 현재 상태를 고친 뒤 새 점을 지도에 넣어 다음 스캔에 쓴다. [FAST-LIO2 저자 논문](https://arxiv.org/abs/2107.06829) · [공개 구현](https://github.com/hku-mars/FAST_LIO)

벽 거리 하나가 자세의 어느 방향을 바꿀 수 있는지 식으로 볼 수 있다. sₖ = R_IL pₖ + t_IL로 두자. 지도 좌표의 작은 이동 δt와 IMU 로컬 축의 작은 회전 δθ를 써서 t′ = t+δt, R′ = R Exp(δθ)로 바꾼다. 평면 대응을 잠시 고정해 미분하면 다음 한 행이 나온다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msubsup><mi>r</mi><mi>k</mi><mi>&#x02032;</mi></msubsup><mo>&#x02243;</mo><msub><mi>r</mi><mi>k</mi></msub><mo>&#x0002B;</mo><msub><mi>H</mi><mi>k</mi></msub><mo>&#x0005B;</mo><mtable><mtr><mtd><mi>&#x003B4;</mi><mi>t</mi></mtd></mtr><mtr><mtd><mi>&#x003B4;</mi><mi>&#x003B8;</mi></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msub><mi>H</mi><mi>k</mi></msub><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><msubsup><mi>n</mi><mi>k</mi><mo>&#x022A4;</mo></msubsup></mtd><mtd><mo>&#x02212;</mo><msubsup><mi>n</mi><mi>k</mi><mo>&#x022A4;</mo></msubsup><mi>R</mi><mo stretchy="false">[</mo><msub><mi>s</mi><mi>k</mi></msub><msub><mo stretchy="false">]</mo><mo>&#x000D7;</mo></msub></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">r_k&#x27; \simeq r_k+H_k\begin&#123;bmatrix}\delta t\\\delta\theta\end&#123;bmatrix},\qquad H_k=\begin&#123;bmatrix}n_k^\top&amp;-n_k^\top R[s_k]_\times\end&#123;bmatrix}</annotation></semantics></math></div>

[s]×는 다른 벡터와 s의 외적을 계산하는 행렬이다. Hₖ의 앞 세 열은 이동 1 m가 잔차를 얼마나 바꾸는지, 뒤 세 열은 회전 1 rad가 잔차를 얼마나 바꾸는지 나타낸다. n = (0, 1, 0)이면 이동에 관한 세 값은 (0, 1, 0)이다. 같은 옆 벽도 회전에는 민감할 수 있다. 예를 들어 R = I, s = (5, 0, 0)에서 작은 양의 요 회전 δψ는 y 잔차를 약 5δψ m 늘린다. 속도나 바이어스는 이 순간의 기하식에 직접 나타나지 않아도 P의 교차공분산을 통해 보정될 수 있다.

### ③ 12 cm의 어긋남을 얼마만큼 고칠까?

한 스캔의 IMU 예측을 기준으로 한 작은 보정 벡터를 δ라고 하자. 평면 대응과 선형화 위치를 고정한 **첫 번째** 단계의 국소 문제는 다음과 같다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>E</mi><mo stretchy="false">&#x00028;</mo><mi>&#x003B4;</mi><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><msup><mi>&#x003B4;</mi><mo>&#x022A4;</mo></msup><mo stretchy="false">&#x00028;</mo><msup><mi>P</mi><mo>&#x02212;</mo></msup><msup><mo stretchy="false">&#x00029;</mo><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mi>&#x003B4;</mi><mo>&#x0002B;</mo><mo stretchy="false">&#x00028;</mo><mi>r</mi><mo>&#x0002B;</mo><mi>H</mi><mi>&#x003B4;</mi><msup><mo stretchy="false">&#x00029;</mo><mo>&#x022A4;</mo></msup><msup><mi>V</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mo stretchy="false">&#x00028;</mo><mi>r</mi><mo>&#x0002B;</mo><mi>H</mi><mi>&#x003B4;</mi><mo stretchy="false">&#x00029;</mo></mrow><annotation encoding="application/x-tex">E(\delta)=\delta^\top(P^-)^&#123;-1}\delta+(r+H\delta)^\top V^&#123;-1}(r+H\delta)</annotation></semantics></math></div>

r은 벽·문틀 앞면 등 채택한 모든 점의 잔차를 쌓은 열벡터, H는 방금 구한 행들을 쌓은 행렬, V는 관측 잡음의 공분산이다. 첫 항은 IMU 예측에서 크게 벗어나는 보정에, 둘째 항은 보정한 뒤에도 남는 기하 오차에 비용을 붙인다. 실제 반복 오차상태 필터는 회전 등 상태의 기하를 따라 현재 반복점에서 다시 선형화하고, IMU로 미리 얻은 **동일한 스캔 끝 예측 분포**를 기준으로 삼는다. 여러 번 반복했다고 같은 벽을 여러 번 독립 측정한 것처럼 공분산을 줄이지 않는다. 수렴한 뒤 이번 스캔에 대한 공분산을 갱신한다. [FAST-LIO2, 반복 상태 추정](https://arxiv.org/abs/2107.06829)

특히 첫 단계에서 위 식을 δ로 미분해 0으로 놓으면 실제로 풀어야 할 선형계가 드러난다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mrow><mo stretchy="true" fence="true" form="prefix">&#x00028;</mo><mo stretchy="false">&#x00028;</mo><msup><mi>P</mi><mo>&#x02212;</mo></msup><msup><mo stretchy="false">&#x00029;</mo><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mo>&#x0002B;</mo><msup><mi>H</mi><mo>&#x022A4;</mo></msup><msup><mi>V</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mi>H</mi><mo stretchy="true" fence="true" form="postfix">&#x00029;</mo></mrow><mi>&#x003B4;</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><msup><mi>H</mi><mo>&#x022A4;</mo></msup><msup><mi>V</mi><mrow><mo>&#x02212;</mo><mn>1</mn></mrow></msup><mi>r</mi></mrow><annotation encoding="application/x-tex">\left((P^-)^&#123;-1}+H^\top V^&#123;-1}H\right)\delta=-H^\top V^&#123;-1}r</annotation></semantics></math></div>

왼쪽 괄호 안은 예측과 기하 측정의 정보를 더한 행렬이다. 오른쪽은 관측이 원하는 보정 방향이다. 예를 들어 옆 벽만 보이면 H의 x이동 열은 0이다. x와 y의 예측 오차가 서로 독립이면 이 측정은 x를 바꾸지 않고, 두 오차가 상관되어 있으면 y정보가 x에도 전해질 수 있다. 다음 반복에서는 현재 반복점과 원래 예측 사이 차이도 포함해야 하므로 이 첫 단계 식을 그대로 여러 번 적용할 수는 없다.

옆 벽만 떼어내고 자세의 다른 성분은 고정하자. IMU 예측의 y 표준편차 σₚ = 0.10 m, 하나의 유효 벽 거리 측정의 표준편차 σ_z = 0.05 m다. r = +0.12 m이므로 라이다가 단독으로 원하는 보정은 −0.12 m, IMU 사전분포가 중심으로 삼는 보정은 0 m다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>K</mi><mo>&#x0003D;</mo><mfrac><mrow><msubsup><mi>&#x003C3;</mi><mi>p</mi><mn>2</mn></msubsup></mrow><mrow><msubsup><mi>&#x003C3;</mi><mi>p</mi><mn>2</mn></msubsup><mo>&#x0002B;</mo><msubsup><mi>&#x003C3;</mi><mi>z</mi><mn>2</mn></msubsup></mrow></mfrac><mo>&#x0003D;</mo><mn>0.8</mn><mo>&#x0002C;</mo><mspace width="1em" /><mi>&#x003B4;</mi><mi>y</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><mi>K</mi><mi>r</mi><mo>&#x0003D;</mo><mo>&#x02212;</mo><mn>0.096</mn><mtext>&#x000A0;</mtext><mrow><mi mathvariant="normal">m</mi></mrow><mo>&#x0002C;</mo><mspace width="1em" /><msub><mi>&#x003C3;</mi><mrow><mi mathvariant="normal">p</mi><mi mathvariant="normal">o</mi><mi mathvariant="normal">s</mi><mi mathvariant="normal">t</mi></mrow></msub><mo>&#x0003D;</mo><msqrt><mrow><mo stretchy="false">&#x00028;</mo><mn>1</mn><mo>&#x02212;</mo><mi>K</mi><mo stretchy="false">&#x00029;</mo><msubsup><mi>&#x003C3;</mi><mi>p</mi><mn>2</mn></msubsup></mrow></msqrt><mo>&#x0003D;</mo><mn>0.0447</mn><mtext>&#x000A0;</mtext><mrow><mi mathvariant="normal">m</mi></mrow></mrow><annotation encoding="application/x-tex">K=\frac&#123;\sigma_p^2}&#123;\sigma_p^2+\sigma_z^2}=0.8,\quad \delta y=-Kr=-0.096\ &#123;\rm m},\quad \sigma_&#123;\rm post}=\sqrt&#123;(1-K)\sigma_p^2}=0.0447\ &#123;\rm m}</annotation></semantics></math></div>

K는 이 1차원 문제의 칼만 이득이다. 9.6 cm를 벽 쪽으로 옮기면 잔차가 +2.4 cm 남는다. 이동을 조금 덜 한 쪽이 두 정보를 합친 비용에서는 유리하다. **이 9.6 cm는 필터에만 고유한 결과일까?** 같은 사전분포와 같은 벽 측정을 그래프에 넣어도 같은 해를 얻는다. LOAM 절의 12 cm와 수치가 달라진 까닭은 이 계산에 유한한 예측 분산을 추가했기 때문이다. 실제 세 시스템의 정확도 순위는 이 숫자로 매길 수 없다.

<figure class="lecture-figure" markdown="0"><a href="/assets/lidar-slam/update.png" aria-label="크게 보기 · 보정량에 따른 IMU 사전 비용과 벽 측정 비용을 더하면 최소점이 마이너스 9.6 cm에 생긴다."><img src="/assets/lidar-slam/update.png" alt="보정량에 따른 IMU 사전 비용과 벽 측정 비용을 더하면 최소점이 마이너스 9.6 cm에 생긴다." width="1069" height="604" loading="lazy"></a><figcaption>그림 4. 옆 벽의 측정값과 IMU 예측이 서로 다른 보정량을 지지한다. 두 분산을 고정하면 합산 비용이 가장 낮은 위치를 그래프나 필터 양쪽에서 구할 수 있다.</figcaption></figure>

## 6. 다시 출발점 · 문틀을 맞추면 지나온 지도도 바뀔까?
{: #loop}

S로 돌아오니 출발할 때 본 표지가 보인다. 현재 점군을 가까운 지도에 잘 맞추는 일과, 멀리 돌아서도 과거의 같은 장소를 찾아 두 시각 사이에 제약을 거는 일은 별개의 계산이다. 비슷한 문이 여럿 있는 복도라면 장소 후보를 찾은 뒤 충분한 기하가 일치하는지 검사해야 한다. 아래에서는 그 검사를 통과한 **독립적인 상대 위치 측정**이 생겼다고 가정한다.

| 같은 귀환 장면 | 실제로 일어날 수 있는 일 |
|---|---|
| LOAM | 출발 부근 지도점이 주변 지도에 남아 있으면 다시 정합해 현재 자세를 고칠 수 있다. 원래 매핑에는 예전 키프레임 전체에 오차를 나눠 주는 명시적 전역 루프 그래프가 없다. |
| LIO-SAM | 루프 처리 기능을 켜고 과거 키프레임과 현재 키프레임 사이의 상대 자세를 검증하면 루프 팩터를 추가한다. 연결된 과거 자세가 바뀌어 키프레임들을 다시 배치할 수 있다. |
| FAST-LIO2 | 남아 있는 국소 지도와의 관측으로 현재 상태를 갱신한다. 국소 지도 범위 밖의 점은 제거될 수 있다. 원래 필터만으로 과거 전체 궤적에 별도 루프 팩터를 적용하지 않는다. |

LIO-SAM의 포즈 그래프를 한 축, 세 자세로 줄여 보자. x₀ = 0을 고정하고 x₁은 중간 자세, x₂는 귀환 자세라 한다. 두 상대 이동 측정의 표준편차는 각각 0.20 m, 새 루프가 말하는 상대 위치는 x₂−x₀ = 0 ± 0.10 m다. 세 오차는 이 예에서 독립 가우시안으로 가정한다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><mi>E</mi><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x0002C;</mo><msub><mi>x</mi><mn>2</mn></msub><mo stretchy="false">&#x00029;</mo><mo>&#x0003D;</mo><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x02212;</mo><mn>2.00</mn><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msup><mn>0.20</mn><mn>2</mn></msup></mrow></mfrac><mo>&#x0002B;</mo><mfrac><mrow><mo stretchy="false">&#x00028;</mo><msub><mi>x</mi><mn>2</mn></msub><mo>&#x02212;</mo><msub><mi>x</mi><mn>1</mn></msub><mo>&#x0002B;</mo><mn>1.60</mn><msup><mo stretchy="false">&#x00029;</mo><mn>2</mn></msup></mrow><mrow><msup><mn>0.20</mn><mn>2</mn></msup></mrow></mfrac><mo>&#x0002B;</mo><mfrac><mrow><msubsup><mi>x</mi><mn>2</mn><mn>2</mn></msubsup></mrow><mrow><msup><mn>0.10</mn><mn>2</mn></msup></mrow></mfrac></mrow><annotation encoding="application/x-tex">E(x_1,x_2)=\frac&#123;(x_1-2.00)^2}&#123;0.20^2}+\frac&#123;(x_2-x_1+1.60)^2}&#123;0.20^2}+\frac&#123;x_2^2}&#123;0.10^2}</annotation></semantics></math></div>

첫 항은 갈 때의 +2.00 m, 두 번째는 올 때의 −1.60 m, 세 번째는 같은 장소에 왔다는 루프 측정에 대한 비용이다. 루프를 빼면 두 이동을 그대로 따른 (2.00, 0.40) m가 해다. 세 항을 포함하고 두 미분을 0으로 놓으면 2x₁−x₂ = 3.60, −x₁+5x₂ = −1.60이 된다. 풀면 **중간 자세는 1.822 m, 귀환 자세는 0.044 m**다. 출발점에 가까워진 거리 약 35.6 cm 중 절반 약 17.8 cm가 중간 자세의 변화로도 나타난다. 루프 표준편차가 유한하므로 마지막 위치에도 약 4.4 cm가 남는다.

이 계산은 3차원 회전과 수많은 키프레임이 있는 그래프에서 **오차가 전해지는 방향**만 떼어 본 것이다. 실제로 같은 점들을 여러 관측에 반복 사용하면 오차 사이의 상관도 고려해야 한다. 앞 절의 단일 벽 측정과 이 루프 계산은 같은 경로에 대한 서로 다른 축약 실험이다. 두 결과를 더해 최종 궤적을 만들지 않는다. [LIO-SAM의 루프와 팩터 그래프](https://arxiv.org/pdf/2007.00258)

## 7. 길게 뻗은 복도에서 결과를 읽는 법
{: #diagnose}

벽 정합 잔차는 아주 작은데 전진 거리는 틀릴 수 있다. 회전을 고정하고 수평 이동 (δx, δy)만 보면, 옆 벽 법선은 (0, 1), 문틀 앞면 법선은 (1, 0)이다. 분산이 같은 단위 가중치 관측으로 단순화하면 다음 두 정보 행렬을 얻는다.

<div class="display-equation" markdown="0"><math xmlns="http://www.w3.org/1998/Math/MathML" display="block"><semantics><mrow><msubsup><mi>H</mi><mrow><mi mathvariant="normal">w</mi><mi mathvariant="normal">a</mi><mi mathvariant="normal">l</mi><mi mathvariant="normal">l</mi></mrow><mrow><mo>&#x022A4;</mo></mrow></msubsup><msub><mi>H</mi><mrow><mi mathvariant="normal">w</mi><mi mathvariant="normal">a</mi><mi mathvariant="normal">l</mi><mi mathvariant="normal">l</mi></mrow></msub><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mn>0</mn></mtd><mtd><mn>0</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd><mtd><mi>N</mi></mtd></mtr></mtable><mo>&#x0005D;</mo><mo>&#x0002C;</mo><mspace width="2em" /><msubsup><mi>H</mi><mrow><mi mathvariant="normal">b</mi><mi mathvariant="normal">o</mi><mi mathvariant="normal">t</mi><mi mathvariant="normal">h</mi></mrow><mrow><mo>&#x022A4;</mo></mrow></msubsup><msub><mi>H</mi><mrow><mi mathvariant="normal">b</mi><mi mathvariant="normal">o</mi><mi mathvariant="normal">t</mi><mi mathvariant="normal">h</mi></mrow></msub><mo>&#x0003D;</mo><mo>&#x0005B;</mo><mtable><mtr><mtd><mi>M</mi></mtd><mtd><mn>0</mn></mtd></mtr><mtr><mtd><mn>0</mn></mtd><mtd><mi>N</mi></mtd></mtr></mtable><mo>&#x0005D;</mo></mrow><annotation encoding="application/x-tex">H_&#123;\rm wall}^&#123;\top}H_&#123;\rm wall}=\begin&#123;bmatrix}0&amp;0\\0&amp;N\end&#123;bmatrix},\qquad H_&#123;\rm both}^&#123;\top}H_&#123;\rm both}=\begin&#123;bmatrix}M&amp;0\\0&amp;N\end&#123;bmatrix}</annotation></semantics></math></div>

N은 유효한 옆 벽 측정 수, M은 앞면 측정 수다. 왼쪽 행렬은 δx방향 고윳값이 0이라, 옆 벽 점이 아무리 많아도 그 방향을 구속하지 못한다. 오른쪽은 M이 양수면 두 수평 이동에 정보가 생긴다. 실제 벽점끼리는 측정 오차가 상관될 수 있어 점 개수만큼 정밀도가 좋아진다고 가정하면 위험하다.

- **코너에서만 벽이 두껍게 겹친다.** 먼저 점별 타임스탬프·단위와 라이다–IMU 시간 오프셋을 확인한다. 5 m 표적과 각속도로 예상한 왜곡 크기가 실제와 비슷한지도 비교한다. 장착 회전·이동 오차도 회전할 때 크게 보일 수 있다.
- **옆 벽은 한 줄인데 끝 문이 전후로 밀린다.** 법선들의 방향 분포를 본다. 바닥을 더 많이 보아도 주로 z방향을 구속한다. 앞뒤를 향하는 면이나 안정된 문틀 모서리가 실제로 정합에 채택됐는지 살펴본다.
- **현재 점은 잘 겹치는데 출발·귀환 지도가 갈라진다.** 정합 대상이 국소 지도인지, 루프 후보가 검증됐는지, 과거 자세를 바꿀 백엔드가 있는지 차례로 확인한다. 궤적을 평가할 때는 같은 시각·외부 보정·좌표 기준을 쓰고, 단거리 상대 오차와 전 구간 궤적 오차를 함께 본다.

## 8. 파이썬으로 네 숫자 재현하기
{: #lab}

NumPy만 있으면 된다. 스캔의 첫 점, 문틀까지의 거리, 벽의 1차원 보정, 귀환 그래프를 순서대로 계산한다. 마지막에는 루프의 표준편차를 10 cm에서 20 cm로 바꾼다. 중간 자세까지 어떻게 달라질지 실행 전에 예상해 보자.

~~~python
import numpy as np

angle = np.deg2rad(-9)
rotation = np.array([[np.cos(angle), -np.sin(angle)],
                     [np.sin(angle),  np.cos(angle)]])
early_point = np.array([5.0, 0.0])
end_frame_point = rotation @ early_point
print("끝 시각 좌표 (m)", end_frame_point.round(3))
print("시각을 무시한 거리 오차 (m)", round(np.linalg.norm(end_frame_point - early_point), 3))

point = np.array([4.20, 2.12, 1.0])
a, b = np.array([4, 2, 0]), np.array([4, 2, 2])
line_distance = np.linalg.norm(np.cross(point - a, point - b)) / np.linalg.norm(a - b)
normal = np.array([0, 1, 0])
wall_point, wall_reference = np.array([3, 2.12, 1]), np.array([3, 2, 1])
residual = normal @ (wall_point - wall_reference)
gain = 0.10**2 / (0.10**2 + 0.05**2)
print("문틀 선 거리 / 옆 벽 잔차 (m)", round(line_distance, 3), round(residual, 3))
print("y 보정 / 남은 잔차 (m)", round(-gain * residual, 3), round((1-gain) * residual, 3))

# 세 행은 각각 x1, x2-x1, x2를 측정한다. x0는 원점에 고정했다.
A = np.array([[1, 0], [-1, 1], [0, 1]])
z = np.array([2.00, -1.60, 0.00])
for loop_sigma in [0.10, 0.20]:
    sigma = np.array([0.20, 0.20, loop_sigma])
    x, *_ = np.linalg.lstsq(A / sigma[:, None], z / sigma, rcond=None)
    print("루프 표준편차 (m)", loop_sigma, "중간·귀환 위치 (m)", x.round(3))
~~~

출력에서 끝 시각 좌표와 두 정합 거리의 쌍은 (4.938, −0.782) m와 (0.233, 0.120) m다. 벽을 반영한 y 보정은 −0.096 m다. 루프의 표준편차를 0.20 m로 키우면 중간·귀환 위치가 (1.867, 0.133) m가 된다. 같은 장소라는 측정을 덜 정밀하다고 보니 두 이동 측정에 가까운 값을 택한다. 코드에서 분산 대신 표준편차로 A와 z를 나누는 이유는 최소제곱이 그 행의 잔차를 다시 제곱하기 때문이다.

## 9. 확인 문제
{: #practice}

**문제 1.** 로봇이 오른쪽으로 돌았다면 5 m 앞의 첫 점은 끝 좌표계에서 어느 쪽에 보일까?

<details class="lecture-answer" markdown="0"><summary>문제 1 풀이 보기</summary><p>이번에는 로봇 방향 변화가 −9°여서 좌표 변환은 +9° 회전이다. 점은 (4.938, +0.782) m, 즉 왼쪽에 보인다. 점과 로봇의 움직임을 구분하면 회전 부호를 정할 수 있다.</p></details>

**문제 2.** 옆 벽의 잔차가 +12 cm일 때 지도 법선의 방향을 뒤집으면 로봇이 반대로 보정될까?

<details class="lecture-answer" markdown="0"><summary>문제 2 풀이 보기</summary><p>r이 −12 cm로 바뀌는 동시에 H의 해당 행도 부호가 바뀐다. 제곱 비용과 이를 최소로 만드는 이동은 똑같다. 이동을 계산할 때 잔차와 미분에 같은 법선을 써야 한다.</p></details>

**문제 3.** FAST-LIO2에서 날카로운 문틀 모서리점이 사라지면 x방향 측정을 전부 잃을까?

<details class="lecture-answer" markdown="0"><summary>문제 3 풀이 보기</summary><p>이웃들이 두 표면에 걸쳐 있는 점은 평면 검사에서 빠질 수 있다. 하지만 문틀의 평평한 앞면에 남은 점들의 법선이 x방향을 향하면 x 오차를 측정할 수 있다. 앞면도 없고 옆 벽만 있는 경우에는 예측의 비중이 커진다.</p></details>

**문제 4.** IMU 예측과 벽 측정의 표준편차가 모두 5 cm이면 y 보정은 얼마일까?

<details class="lecture-answer" markdown="0"><summary>문제 4 풀이 보기</summary><p>K = 0.5이므로 −6 cm다. 각 표준편차를 두 배로 늘려도 둘의 비율이 같아 보정량은 같다. 다만 보정 후 위치의 표준편차는 두 배가 된다.</p></details>

**문제 5.** 0.1초 동안 IMU 데이터를 적분했다는 점에서 deskew와 사전적분은 같은 출력일까?

<details class="lecture-answer" markdown="0"><summary>문제 5 풀이 보기</summary><p>Deskew의 출력은 기준 시각으로 옮긴 점들이다. 사전적분의 출력은 두 상태 사이에서 측정한 상대 회전·비력 적분과 그 불확실성이다. 전자는 스캔을 펴서 정합할 수 있게 하고, 후자는 키프레임 간 운동이 관성 측정과 맞는지를 묻는다.</p></details>

**문제 6.** S에서 루프가 승인된 직후 중간 키프레임 위치까지 바뀌었다. 세 방법 중 어느 처리로 설명할 수 있을까?

<details class="lecture-answer" markdown="0"><summary>문제 6 풀이 보기</summary><p>여기서 비교한 원 방법 중에는 LIO-SAM의 포즈 그래프 갱신이 해당한다. 같은 장소로 돌아왔다는 상대 자세 제약이 이동 제약과 연결되어 중간 자세도 바뀐다. LOAM이나 FAST-LIO2에 외부 루프 모듈을 추가한 시스템이라면 그 모듈까지 포함해 설명해야 한다.</p></details>

다시 A의 문틀을 보자. **LOAM**을 읽을 때는 “이 점이 어느 선이나 면에 대응했고, 직전 스윕과 주변 지도 중 어디에서 찾았나?”를 묻는다. **LIO-SAM**에서는 “이 정합이 어느 두 키프레임을 연결하고, 그 사이의 IMU 기록과 일치하나?”를 더 묻는다. **FAST-LIO2**에서는 “이 점 주변에 믿을 만한 평면이 있고, 그 잔차가 IMU로 예측한 상태의 어느 방향을 얼마나 고치나?”를 따져 보면 된다. [앞 강의에서 필터와 그래프의 차이 다시 보기](/concepts/slam-algorithms/#compare)

같은 복도 주행을 2D 점유 격자로 바꾸면, 스캔을 맞추는 계산과 지나온 궤적을 고치는 계산은 어떻게 달라질까? [Cartographer에서 Ceres는 무엇을 세 번 푸는가?](/concepts/cartographer-ceres/)
