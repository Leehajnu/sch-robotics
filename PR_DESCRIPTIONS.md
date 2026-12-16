# cone_drive Pull Request 생성 목록 (PR 1 ~ PR 5)

아래 **PR 1 → PR 2 → PR 3 → PR 4 → PR 5 순서대로** `[PR 바로 만들기]` 링크를 클릭하면 **제목과 설명이 자동으로 채워진 상태**로 열립니다. `Create pull request` → `Merge pull request` → `Confirm merge`만 순서대로 눌러 주세요.

---

## PR 1 (`feat/pr1-drive` → `main`)

- **[🚀 PR 1 바로 만들기 (제목·설명 자동 입력)](https://github.com/Leehajnu/sch-robotics/compare/main...feat/pr1-drive?expand=1&title=PR+1%3A+%EC%A0%84%EB%B0%A9+180%C2%B0+%EC%BD%98+%EC%9D%B8%EC%8B%9D+%C2%B7+50cm+%EB%8F%84%EB%A1%9C+%ED%83%90%EC%83%89+%C2%B7+DWA+%EC%9E%90%EC%9C%A8%EC%A3%BC%ED%96%89+%EA%B5%AC%ED%98%84&body=%23%23+%EB%AA%A9%EC%A0%81%0A-+TurtleBot3+Burger%28LDS-01%29%EA%B0%80+%EC%A0%84%EB%B0%A9+180%C2%B0+%EB%9D%BC%EC%9D%B4%EB%8B%A4+%EB%8D%B0%EC%9D%B4%ED%84%B0%EB%A1%9C+50+cm+%ED%8F%AD+%EC%BD%98+%ED%8A%B8%EB%9E%99%EC%9D%84+%EC%9E%90%EC%9C%A8%EC%A3%BC%ED%96%89%ED%95%98%EB%8F%84%EB%A1%9D+%60cone_drive%60+ROS+2+%ED%8C%A8%ED%82%A4%EC%A7%80+%EA%B5%AC%ED%98%84%0A%0A%23%23+%EC%A3%BC%EC%9A%94+%EB%B3%80%EA%B2%BD+%EC%82%AC%ED%95%AD%0A-+%60.gitignore%60%EC%97%90+ROS+2+%EB%B9%8C%EB%93%9C+%EC%82%B0%EC%B6%9C%EB%AC%BC%28%60build%2F%60%2C+%60install%2F%60%2C+%60log%2F%60%29+%EC%A0%9C%EC%99%B8+%EC%B6%94%EA%B0%80%0A-+%EC%A0%84%EB%B0%A9+180%C2%B0+%EC%BD%98+%EA%B5%B0%EC%A7%91%ED%99%94%2C+50+cm+%EB%8F%84%EB%A1%9C+%EA%B2%8C%EC%9D%B4%ED%8A%B8+%ED%83%90%EC%83%89%2C+15%C3%9715+cm+%EC%B0%A8%EC%B2%B4+%EC%B6%A9%EB%8F%8C+%EB%AA%A8%EB%8D%B8+%EA%B8%B0%EB%B0%98+DWA+%EB%B0%8F+40+Hz+%EC%86%8D%EB%8F%84+%EB%B3%B4%EA%B0%84+%EA%B5%AC%ED%98%84)**

- **제목**: `PR 1: 전방 180° 콘 인식 · 50cm 도로 탐색 · DWA 자율주행 구현`


## 목적
- TurtleBot3 Burger(LDS-01)가 전방 180° 라이다 데이터로 50 cm 폭 콘 트랙을 자율주행하도록 `cone_drive` ROS 2 패키지 구현

## 주요 변경 사항
- `.gitignore`에 ROS 2 빌드 산출물(`build/`, `install/`, `log/`) 제외 추가
- 전방 180° 콘 군집화, 50 cm 도로 게이트 탐색, 15×15 cm 차체 충돌 모델 기반 DWA 및 40 Hz 속도 보간 구현

---

## PR 2 (`feat/pr2-stable-turn` → `main`)

- **[🚀 PR 2 바로 만들기 (제목·설명 자동 입력)](https://github.com/Leehajnu/sch-robotics/compare/main...feat/pr2-stable-turn?expand=1&title=PR+2%3A+%EB%8C%80%EA%B0%81%EC%84%A0+%EA%B0%80%EC%A7%9C+%EA%B8%B8+%EC%B0%A8%EB%8B%A8+%C2%B7+%EC%BD%94%EB%84%88+%EC%97%B4%EB%A6%B0+%EB%B0%A9%ED%96%A5+%EC%9A%B0%EC%84%A0+%ED%9A%8C%EC%A0%84+%EC%95%88%EC%A0%95%ED%99%94&body=%23%23+%EB%AA%A9%EC%A0%81%0A-+%EC%A7%81%EC%A7%84+%EC%A4%91+%EB%8C%80%EA%B0%81%EC%84%A0+%EC%BD%98+%EC%8C%8D+%EC%98%A4%EC%9D%B8%EC%8B%9D+%EB%B0%8F+%EC%BD%94%EB%84%88+%EB%B0%98%EB%8C%80+%EB%B0%A9%ED%96%A5+%ED%9A%8C%EC%A0%84%EC%9C%BC%EB%A1%9C+%EC%9D%B8%ED%95%9C+%EA%B2%BD%EB%A1%9C+%EC%9D%B4%ED%83%88+%EB%B0%A9%EC%A7%80%0A%0A%23%23+%EC%A3%BC%EC%9A%94+%EB%B3%80%EA%B2%BD+%EC%82%AC%ED%95%AD%0A-+%EB%B3%B4%EC%A1%B0+%EB%8F%84%EB%A1%9C+%ED%83%90%EC%83%89+%EC%83%81%ED%95%9C+%EC%A1%B0%EC%A0%95%EC%9C%BC%EB%A1%9C+%600.66~0.68+m%60+%EB%8C%80%EA%B0%81%EC%84%A0+%EA%B0%80%EC%A7%9C+%EA%B8%B8+%EC%B0%A8%EB%8B%A8%0A-+%EC%BD%94%EB%84%88+%EB%B9%84%EC%83%81+%ED%9A%8C%ED%94%BC%28%60Tier+3%60%29%EC%97%90%EC%84%9C+%EC%9E%91%EC%9D%80+%ED%9D%94%EB%93%A4%EB%A6%BC%EC%9D%B4+%EC%8B%A4%EC%A0%9C+%EC%97%B4%EB%A6%B0+%ED%9A%8C%EC%A0%84+%EB%B0%A9%ED%96%A5%EC%9D%84+%EB%8D%AE%EC%96%B4%EC%93%B0%EC%A7%80+%EC%95%8A%EB%8F%84%EB%A1%9D+%EB%B3%B4%EC%99%84)**

- **제목**: `PR 2: 대각선 가짜 길 차단 · 코너 열린 방향 우선 회전 안정화`


## 목적
- 직진 중 대각선 콘 쌍 오인식 및 코너 반대 방향 회전으로 인한 경로 이탈 방지

## 주요 변경 사항
- 보조 도로 탐색 상한 조정으로 `0.66~0.68 m` 대각선 가짜 길 차단
- 코너 비상 회피(`Tier 3`)에서 작은 흔들림이 실제 열린 회전 방향을 덮어쓰지 않도록 보완

---

## PR 3 (`feat/pr3-fast-centered-stop` → `main`)

- **[🚀 PR 3 바로 만들기 (제목·설명 자동 입력)](https://github.com/Leehajnu/sch-robotics/compare/main...feat/pr3-fast-centered-stop?expand=1&title=PR+3%3A+%EA%B3%A0%EC%86%8D+%EC%A3%BC%ED%96%89+%ED%94%84%EB%A1%9C%ED%8C%8C%EC%9D%BC+%C2%B7+%EC%BD%94%EB%84%88+%EC%A4%91%EC%95%99+DWA+%EB%B3%B4%EC%A0%95+%C2%B7+%EC%99%84%EC%A3%BC+%EC%A0%95%EC%A7%80+%EC%B6%94%EA%B0%80&body=%23%23+%EB%AA%A9%EC%A0%81%0A-+%EC%A3%BC%ED%96%89+%EC%86%8D%EB%8F%84%EB%A5%BC+Burger+%EC%B5%9C%EB%8C%80%EC%B9%98%EB%A1%9C+%EB%86%92%EC%9D%B4%EA%B3%A0+%EC%BD%94%EB%84%88%EC%97%90%EC%84%9C+%EC%BD%98%EA%B3%BC+%EC%BD%98+%EC%A4%91%EC%95%99%EC%9D%84+%EB%94%B0%EB%9D%BC+%EB%8F%8C%EB%A9%B0+%EC%99%84%EC%A3%BC+%ED%9B%84+%EC%9E%90%EB%8F%99+%EC%A0%95%EC%A7%80%ED%95%98%EB%8F%84%EB%A1%9D+%EA%B0%9C%EC%84%A0%0A%0A%23%23+%EC%A3%BC%EC%9A%94+%EB%B3%80%EA%B2%BD+%EC%82%AC%ED%95%AD%0A-+%EC%B5%9C%EA%B3%A0+%EC%86%8D%EB%8F%84+%ED%94%84%EB%A1%9C%ED%8C%8C%EC%9D%BC+%EC%A0%81%EC%9A%A9+%28%600.22+m%2Fs%60%2C+%602.84+rad%2Fs%60%29+%EB%B0%8F+%EC%BD%94%EB%84%88+%EC%A4%91%EC%95%99+%EC%A3%BC%ED%96%89+DWA+%EA%B7%BC%EC%A0%91+%ED%8E%98%EB%84%90%ED%8B%B0+%EC%B6%94%EA%B0%80%0A-+%ED%8A%B8%EB%9E%99+%EC%99%84%EC%A3%BC+%ED%9B%84+%EC%95%9E%EC%97%90+%EC%9E%A5%EC%95%A0%EB%AC%BC%EC%9D%B4+%EC%9E%88%EC%96%B4%EB%8F%84+%602.2%EC%B4%88%60+%EB%92%A4+%EC%A0%95%EC%A7%80%ED%95%98%EB%8A%94+%EC%95%88%EC%A0%84+%ED%83%80%EC%9D%B4%EB%A8%B8+%EC%B6%94%EA%B0%80)**

- **제목**: `PR 3: 고속 주행 프로파일 · 코너 중앙 DWA 보정 · 완주 정지 추가`


## 목적
- 주행 속도를 Burger 최대치로 높이고 코너에서 콘과 콘 중앙을 따라 돌며 완주 후 자동 정지하도록 개선

## 주요 변경 사항
- 최고 속도 프로파일 적용 (`0.22 m/s`, `2.84 rad/s`) 및 코너 중앙 주행 DWA 근접 페널티 추가
- 트랙 완주 후 앞에 장애물이 있어도 `2.2초` 뒤 정지하는 안전 타이머 추가

---

## PR 4 (`feat/pr4-uturn-guard-stop` → `main`)

- **[🚀 PR 4 바로 만들기 (제목·설명 자동 입력)](https://github.com/Leehajnu/sch-robotics/compare/main...feat/pr4-uturn-guard-stop?expand=1&title=PR+4%3A+DWA+%EC%9C%A0%ED%84%B4+%EB%B0%A9%EC%A7%80+%EA%B0%80%EB%93%9C+%C2%B7+%EC%BD%94%EB%84%88+%EC%95%88%EC%A0%84+%EC%A0%95%EC%A7%80+%EB%B3%B4%EC%99%84&body=%23%23+%EB%AA%A9%EC%A0%81%0A-+%EC%97%B0%EC%86%8D+%ED%9A%8C%EC%A0%84+%EC%A4%91+180%C2%B0+%EC%9C%A0%ED%84%B4%EC%9D%84+%EC%B0%A8%EB%8B%A8%ED%95%98%EA%B3%A0+%EC%BD%94%EB%84%88+%ED%86%B5%EA%B3%BC+%EC%A4%91+%EC%98%A4%EC%A0%95%EC%A7%80+%EC%97%86%EC%9D%B4+%EC%99%84%EC%A3%BC+%ED%9B%84+%EB%B9%A0%EB%A5%B4%EA%B2%8C+%EC%A0%95%EC%A7%80%ED%95%98%EB%8F%84%EB%A1%9D+%EA%B0%9C%EC%84%A0%0A%0A%23%23+%EC%A3%BC%EC%9A%94+%EB%B3%80%EA%B2%BD+%EC%82%AC%ED%95%AD%0A-+%60DWA_DRIVE%60+%EB%88%84%EC%A0%81+%ED%9A%8C%EC%A0%84%EA%B0%81%28%60100%C2%B0%60%29+%EC%9C%A0%ED%84%B4+%EB%B0%A9%EC%A7%80+%EA%B0%80%EB%93%9C+%EC%B6%94%EA%B0%80+%EB%B0%8F+%60road_min_width_+%3D+0.555+m%60+%EC%A1%B0%EC%A0%95%0A-+%EC%A0%84%EB%B0%A9+%EC%BD%98+0%EA%B0%9C+%600.25%EC%B4%88%60+%EC%A6%89%EC%8B%9C+%EC%A0%95%EC%A7%80+%EB%B0%8F+%EC%A7%81%EC%A7%84+%EC%A4%91+%EC%BD%98+%EA%B8%B8+%EC%97%86%EC%9D%8C+%602.00%EC%B4%88%60+%EC%95%88%EC%A0%84+%EC%A0%95%EC%A7%80%28%ED%9A%8C%EC%A0%84+%EC%A4%91+%EB%A6%AC%EC%85%8B%29+%EC%A0%81%EC%9A%A9)**

- **제목**: `PR 4: DWA 유턴 방지 가드 · 코너 안전 정지 보완`


## 목적
- 연속 회전 중 180° 유턴을 차단하고 코너 통과 중 오정지 없이 완주 후 빠르게 정지하도록 개선

## 주요 변경 사항
- `DWA_DRIVE` 누적 회전각(`100°`) 유턴 방지 가드 추가 및 `road_min_width_ = 0.555 m` 조정
- 전방 콘 0개 `0.25초` 즉시 정지 및 직진 중 콘 길 없음 `2.00초` 안전 정지(회전 중 리셋) 적용

---

## PR 5 (`feat/pr5-cone-only-drive` → `main`)

- **[🚀 PR 5 바로 만들기 (제목·설명 자동 입력)](https://github.com/Leehajnu/sch-robotics/compare/main...feat/pr5-cone-only-drive?expand=1&title=PR+5%3A+%EC%BD%98+%EC%A0%84%EC%9A%A9+%ED%81%B4%EB%9F%AC%EC%8A%A4%ED%84%B0%EB%A7%81+%C2%B7+DWA+%ED%9A%8C%ED%94%BC+%C2%B7+%EC%BD%94%EB%84%88+%EC%99%B8%EA%B3%BD+%EC%BD%98+%EA%B0%90%EC%A7%80+%EC%A0%81%EC%9A%A9&body=%23%23+%EB%AA%A9%EC%A0%81%0A-+%EC%BD%98+%EB%92%A4+%EB%B2%BD%C2%B7%EC%B1%85%EC%83%81%C2%B7%EB%8B%A8%EC%9D%BC+%EB%85%B8%EC%9D%B4%EC%A6%88+%EC%A0%90%EC%9D%98+%EC%98%81%ED%96%A5%EC%9D%84+%EC%99%84%EC%A0%84%ED%9E%88+%EC%A0%9C%EA%B1%B0%ED%95%98%EA%B3%A0+%EC%BD%98%EB%A7%8C+%EC%9D%B8%EC%8B%9D%ED%95%B4+%EC%A3%BC%ED%96%89%C2%B7%ED%9A%8C%EC%A0%84%ED%95%98%EB%8F%84%EB%A1%9D+%EA%B0%9C%EC%84%A0%0A%0A%23%23+%EC%A3%BC%EC%9A%94+%EB%B3%80%EA%B2%BD+%EC%82%AC%ED%95%AD%0A-+%60min_cluster_points_+%3D+2%60%2C+%60max_cone_width_+%3D+0.18+m%60+%EC%A0%81%EC%9A%A9+%EB%B0%8F+%EB%84%93%EC%9D%80+%EB%B2%BD+%ED%8F%B4%EB%B0%B1+%EC%A0%9C%EA%B1%B0%0A-+DWA+%EC%B6%A9%EB%8F%8C+%ED%9A%8C%ED%94%BC%EC%97%90+%EC%BD%98+%EC%A0%84%EC%9A%A9+%ED%8F%AC%EC%9D%B8%ED%8A%B8%28%60cone_points%60%29%EB%A7%8C+%EC%A0%84%EB%8B%AC%ED%95%98%EA%B3%A0+40+cm+%EC%99%B8%EA%B3%BD+%EC%BD%98+%EC%A0%84%EC%9A%A9+%EC%A0%84%EB%B0%A9+%EA%B1%B0%EB%A6%AC%28%60computeFrontConeDistance%60%29+%EA%B5%AC%ED%98%84)**

- **제목**: `PR 5: 콘 전용 클러스터링 · DWA 회피 · 코너 외곽 콘 감지 적용`


## 목적
- 콘 뒤 벽·책상·단일 노이즈 점의 영향을 완전히 제거하고 콘만 인식해 주행·회전하도록 개선

## 주요 변경 사항
- `min_cluster_points_ = 2`, `max_cone_width_ = 0.18 m` 적용 및 넓은 벽 폴백 제거
- DWA 충돌 회피에 콘 전용 포인트(`cone_points`)만 전달하고 40 cm 외곽 콘 전용 전방 거리(`computeFrontConeDistance`) 구현
