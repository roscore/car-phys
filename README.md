# car-phys · 드리프트 샌드박스 (Drift Sandbox)

[한국어](#한국어) · [English](#english)

▶ 바로 써 보기 / Try it now: 저장소 About 링크 (repo About link)

![드리프트 중인 차 / car drifting](docs/screenshot.png)

## 한국어

브라우저에서 작은 차를 몰고, 셋업을 바꾸고, 고정해 둔 셋업 A의 고스트와 비교해 보는 **차량 역학 장난감**입니다.
Rust → WebAssembly 한 페이지 앱이며 모든 계산은 브라우저 안에서만 이루어집니다.

> **정직한 한 줄:** 단순화된 교육·놀이용 모델이며 실제 차량 세팅이나 레이싱 시뮬레이터를 대체하지 않습니다.

### 할 수 있는 것
- WebGL2 3D 화면: 하늘 그라데이션, 안개, 잔디 체커 지면, 빨강/흰 연석이 있는 닫힌 서킷, 콘, 스키드패드 원과 8자 구역,
  평면 그림자. 바퀴가 구르고 조향되며, 하중 이동에 따라 차체가 기울고(롤·피치) 제동 시 브레이크등이 켜집니다.
  WebGL2가 없으면 2D 위에서 보기로 바뀝니다.
- 카메라 4종: 추적(기본), 위에서, 궤도(드래그 회전 / 오른쪽·Shift 드래그 이동 / 휠 확대 / 더블클릭 초기화), 차내.
- 시각 피드백: 바닥에 남는 스키드 자국, 슬립이 크면 타이어 연기, 바퀴별 슬립 색상(초록 그립 → 빨강 미끄러짐),
  속도·타이어 힘 화살표.
- HUD: 속도, 기어와 RPM 막대, 스로틀/브레이크 막대, 드리프트 각(차체 슬립각 β), 드리프트 점수, 랩 타이머(현재/지난/베스트, 섹터 3개).
- 상단 판정 한 줄: 그립 주행 / 드리프트 중 / 스핀 / 언더스티어 / 오버스티어 + 이유 하나 + 셋업 제안 하나.
- 셋업 패널(데스크톱 오른쪽, 휴대폰 세로에서는 끌어올리는 하단 시트) 탭: 셋업 / 비교 / 그래프.
  - 프리셋: 경차 FF, 해치백 FF, 후륜 스포츠 FR, 드리프트 머신 FR, 사륜 랠리 AWD (모두 가상의 일반 차량).
  - **A로 고정**: 현재 셋업과 기록을 A로 얼려 두고, A의 베스트 랩을 반투명 고스트가 달립니다.
    셋업을 바꾸면 현재 기록은 새로 시작되어 공정하게 비교됩니다.
  - 비교 표: 베스트 랩, 섹터 시간, 최대 드리프트 각, 최고 드리프트 점수, 최고 속도, 최대 횡가속도와 차이(좋아짐 초록 / 나빠짐 빨강).
  - 그래프: 최근 10초 속도, β, 요 레이트, 앞/뒤 슬립각, g-g 다이어그램. 지난 랩 CSV 저장(로컬 다운로드).
- 스크린샷 저장 버튼, 첫 실행 도움말 카드, 한국어/English 전환.

### 조작
| 동작 | 키보드 | 터치 |
|---|---|---|
| 가속 | W / ↑ | 오른쪽 "가속" |
| 브레이크 (멈추면 후진) | S / ↓ | 오른쪽 "브레이크" |
| 조향 | A D / ← → | 왼쪽 패드를 좌우로 밀기 |
| 사이드브레이크 | Space | 오른쪽 "사이드" |
| 출발선으로 리셋 | R | ↺ 버튼 |
| 카메라 전환 | C | ◉ 버튼 |

조향은 속도에 따라 비율이 줄어들고(키보드 풀 조향도 고속에서 쓸 만하게), 부드럽게 다듬어진 뒤 회전 속도가 제한됩니다.
단, 카운터 스티어는 언제나 차체 슬립각 + 8°까지 허용해 미끄러짐을 잡을 수 있습니다.

### 셋업 항목
구동 방식 FF/FR/AWD (+ AWD 앞 토크 배분 %), 출력 kW, 무게 kg, 앞 무게 배분 %, 무게중심 높이, 휠베이스, 윤거,
타이어 그립 μ와 타이어 종류(스트리트/스포츠/세미슬릭/드리프트용 하드 → 매직 포뮬러 B/C/E와 기본 μ),
앞/뒤 스프링과 안티롤바(횡 하중 이동의 앞뒤 배분), LSD 오픈/1-way/2-way/완전 잠김 + 잠김 %, 브레이크 앞 배분,
최대 조향각, 노면(마른/젖은 아스팔트, 자갈, 눈 → μ 배율).

### 모델 (단순화)
- **차체**: 평면 3자유도(x, y, 요) 강체 + 바퀴 4개의 회전 동역학. 고정 시간 간격 1/240 s, 누산기로 하위 단계 진행, 프레임 dt는 0.1 s로 제한.
  비유한(NaN) 상태가 생기면 마지막 정상 상태로 되돌립니다.
  `m(v̇x − r·vy) = ΣFx`, `m(v̇y + r·vx) = ΣFy`, `Iz·ṙ = Σ(xᵢ·Fyᵢ − yᵢ·Fxᵢ)`
- **타이어**: 단순화된 Pacejka 매직 포뮬러 `F = D·sin(C·atan(B·x − E·(B·x − atan(B·x))))`.
  횡력은 tan α, 종력은 슬립률 κ의 함수. 복합 슬립은 정규화 슬립 `ρ = √((κ/κₚ)² + (tanα/αₚ)²)`로 합쳐
  마찰 타원 `(Fx/Dx)² + (Fy/Dy)² ≤ 1` 안에 머뭅니다. `D = μ·Fz·(1 − 0.12·(Fz/Fz₀ − 1))` (하중 민감도).
  저속에서는 슬립 분모를 3 m/s 아래로 내리지 않아(저속 감쇠) 정지 상태가 안정적입니다.
- **하중 이동**: 종방향 `ΔFz = m·aₓ·h / L`, 횡방향 `ΔFz = m·a_y·h / t`를 스프링+안티롤바 롤 강성 비율로 앞뒤에 나눕니다.
  가속도는 이전 단계 값을 필터링해 쓰고, 바퀴 하중은 0 이상으로 자른 뒤 합이 m·g가 되도록 맞춥니다.
- **구동계**: 출력(kW)에서 만든 엔진 토크 곡선(6500 rpm에서 최대 출력, 7500 rpm 레브 리미터)과 5단 자동 변속기
  (기어비 3.6/2.3/1.65/1.25/1.0, 최종 감속비는 공기저항 한계 속도로 정하되 최고 216 km/h). 변속은 바퀴가 아닌 차속 기준이라
  드리프트 중 휠스핀으로는 단이 올라가지 않고, 뒷바퀴는 레브 리미터까지 헛돌 수 있습니다.
  FF/FR/AWD 토크 배분, 축마다 오픈/1-way/2-way/잠김 차동(클러치 용량으로 토크 이동), 사이드브레이크는 뒷바퀴 잠금,
  브레이크 배분, 공기 저항과 구름 저항.
- **트랙**: Catmull-Rom 중심선, 노면 판정(아스팔트/연석/패드/잔디), 경기장 외곽의 부드러운 벽(속도 손실과 함께 튕김, 매 하위 단계 위치 보정으로 관통 없음).
- **점수·판정**: 20 km/h 이상에서 |β| > 10°이면 `점수 += dt·|β°|·km/h/10`, 스핀하거나 1초 넘게 코스 밖/벽에 있으면 0으로.
  판정은 β, 앞/뒤 슬립각 차이, 실제 요 레이트와 기하학적 요 레이트(`v·δ/L`)의 비율로 정합니다.

### 개인정보·네트워크
외부 요청, 분석, 추적기, CDN, 외부 글꼴이 없습니다. CSP 메타 태그가 외부 요청을 막습니다.
언어 선택과 도움말 확인 여부만 브라우저 localStorage에 저장됩니다. CSV·스크린샷은 로컬 다운로드입니다.

### 빌드
Rust stable, `wasm32-unknown-unknown` 타깃, Trunk 0.22.
```sh
cargo test                 # 물리 코어 + 수학/효과 테스트
trunk build --release      # dist/ 에 결과물
bash tools/privacy_check.sh
```

### 라이선스
MIT, © car-phys contributors. 코드와 모든 형상·색은 절차적으로 만든 원본입니다(외부 모델·텍스처·소리 없음).

## English

A **vehicle-dynamics toy** in the browser: drive a small car around a track, tune its setup, and race a ghost of a
pinned setup A. Single-page Rust → WebAssembly app; everything runs client-side.

> **Honesty line:** simplified educational toy model; not a substitute for real vehicle setup work or a racing simulator.

### Features
- WebGL2 3D view: sky gradient, fog, grass checker ground, closed circuit with red/white kerbs, cones, a skidpad
  circle and figure-8 pad, planar shadows. Wheels spin and steer, the body rolls and pitches with load transfer,
  brake lights glow when braking. Falls back to a 2D top-down canvas without WebGL2.
- Cameras: chase (default), top-down, orbit (drag rotate / right- or shift-drag pan / wheel zoom / double-click reset), in-car.
- Feedback: skid marks that stay on the ground, tyre smoke at high slip, per-wheel slip colours (green grip → red
  sliding), velocity and tyre-force arrows.
- HUD: speed, gear and RPM bar, throttle/brake bars, drift angle (body slip β), drift score, lap timer (current/last/best, 3 sectors).
- Verdict one-liner: Grip / Drifting / Spin / Understeer / Oversteer, with one plain reason and one setup suggestion.
- Setup panel (right on desktop, draggable bottom sheet on portrait phones), tabs Setup / Compare / Graphs:
  generic synthetic presets (Kei car FF, Hatchback FF, Sports FR, Drift machine FR, Rally AWD); **Pin as A** freezes
  setup and stats, and a translucent ghost replays A's best lap; changing the setup restarts current stats so the
  comparison stays fair. Compare table (best lap, sectors, max drift angle, max drift score, top speed, max lateral g,
  coloured deltas). Rolling 10 s graphs (speed, β, yaw rate, front/rear slip angles) and a g-g diagram; last-lap CSV.
- Screenshot button, first-run help card, Korean/English toggle.

### Controls
| Action | Keyboard | Touch |
|---|---|---|
| Throttle | W / ↑ | right "Gas" |
| Brake (reverse when stopped) | S / ↓ | right "Brake" |
| Steer | A D / ← → | slide the left pad |
| Handbrake | Space | right "E-brake" |
| Reset to start | R | ↺ button |
| Camera | C | ◉ button |

Steering uses a speed-sensitive ratio, is smoothed and rate-limited; counter-steer may always reach β + 8° so slides stay catchable.

### Setup parameters
Drivetrain FF/FR/AWD (+ AWD front torque %), power kW, mass kg, front weight %, CG height, wheelbase, track width,
tyre grip μ and tyre type (street / sport / semi-slick / drift hard → magic-formula B/C/E and base μ), front/rear
springs and anti-roll bars (front/rear split of lateral load transfer), LSD open / 1-way / 2-way / locked + lock %,
brake bias, max steering angle, surface (dry / wet asphalt, gravel, snow → μ scale).

### Model (simplified)
- **Body**: planar 3-DoF rigid body (x, y, yaw) plus spin dynamics of four wheels; fixed step 1/240 s with an
  accumulator, frame dt clamped to 0.1 s; any non-finite state is rolled back.
  `m(v̇x − r·vy) = ΣFx`, `m(v̇y + r·vx) = ΣFy`, `Iz·ṙ = Σ(xᵢ·Fyᵢ − yᵢ·Fxᵢ)`
- **Tyres**: simplified Pacejka magic formula `F = D·sin(C·atan(B·x − E·(B·x − atan(B·x))))`, lateral vs tan α,
  longitudinal vs slip ratio κ, combined through normalised slip `ρ = √((κ/κₚ)² + (tanα/αₚ)²)` so forces stay inside
  the friction ellipse `(Fx/Dx)² + (Fy/Dy)² ≤ 1`; `D = μ·Fz·(1 − 0.12·(Fz/Fz₀ − 1))` (load sensitivity).
  Slip denominators never drop below 3 m/s (low-speed damping), so the car rests stably. Wheel spin uses a
  linearised implicit update; brakes can stop but never reverse a wheel.
- **Load transfer**: longitudinal `ΔFz = m·aₓ·h / L`; lateral `ΔFz = m·a_y·h / t`, split front/rear by roll stiffness
  (springs + anti-roll bars); filtered previous-step accelerations; loads clamped ≥ 0 and renormalised to m·g.
- **Drivetrain**: engine torque curve from rated power (peak power at 6500 rpm, rev limiter at 7500 rpm) through a
  5-speed automatic (ratios 3.6/2.3/1.65/1.25/1.0, final drive sized from the drag-limited top speed, capped at 216 km/h). Shifts use road
  speed, not wheel speed, so wheelspin in a drift holds the gear and the rears can spin up to the limiter. FF/FR/AWD split, per-axle open / 1-way / 2-way / locked differential (clutch capacity moves torque),
  handbrake locks the rears, brake bias, aero drag and rolling resistance.
- **Track**: Catmull-Rom centreline, surface lookup (asphalt / kerb / pad / grass), soft arena barriers (bounce with
  speed loss; position corrected every sub-step, no tunnelling).
- **Score & verdict**: above 20 km/h with |β| > 10°, `score += dt·|β°|·km/h / 10`; resets on a spin or after more than
  1 s off-track / on a wall. The verdict uses β, the front-vs-rear slip-angle difference and actual vs kinematic yaw rate (`v·δ/L`).

### Test hook
`window.__carphys_probe("state")` returns JSON (speed, β, verdict, score, lap); `window.__carphys_probe("drive:<throttle>,<steer>,<brake>,<handbrake>,<seconds>")`
drives the simulation headlessly at the fixed step (≤ 120 s) and returns the final state.

### Privacy / network
No external requests, analytics, trackers, CDNs or external fonts; a CSP meta tag blocks external requests. Only the
language choice and help-dismissed flag are kept in localStorage. CSV and screenshots are local downloads.

### Build
Rust stable, `wasm32-unknown-unknown`, Trunk 0.22.
```sh
cargo test
trunk build --release      # output in dist/
bash tools/privacy_check.sh
```

### License
MIT, © car-phys contributors. Original code; all shapes and colours are procedural (no external models, textures or sounds).
