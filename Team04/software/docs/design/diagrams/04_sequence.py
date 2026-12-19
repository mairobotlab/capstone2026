"""04_sequence.png/svg: one mission step (a train motion) and a LoadBox call, as a sequence diagram (matplotlib)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

path = [f for f in font_manager.findSystemFonts() if 'NotoSansCJK' in f and 'Regular' in f]
if path:
    font_manager.fontManager.addfont(path[0])
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=path[0]).get_name()

lanes = ['mission 노드\n(HEAD Pi)', 'train_agent ×3\n(각 로봇)', 'load_server\n(HEAD)', 'robot_driver\n/ 시뮬레이터', '센서\n라이다·카메라']
X = [1.0, 3.6, 6.2, 8.6, 10.8]
steps = [
    (0, 0, '① 결정: 다음 행동 + 경로 계획 (첫 동작만 실행)', 'self'),
    (0, 1, '② TrainPlan  /train/plan  (시작 시각 = 지금 + 0.5 s, 거리 또는 각도, 속도 한계)', ''),
    (1, 1, '③ 서로 TrainStatus "ready" (모든 멤버가 계획을 들음)', 'self'),
    (1, 3, '④ cmd_vel 50 Hz: 같은 계획을 시작 시각부터, 열차 진행도 평균으로 조향', ''),
    (1, 0, '⑤ TrainStatus "done" (목표 1 mm 안, 0.2 s 정지 후)', ''),
    (4, 0, '⑥ 정지 상태 스캔 ×3 · 카메라 확인 결과(Objects)  → 위치추정·지도·지식베이스 갱신', ''),
    (0, 2, '⑦ LoadBox 액션 (단수, 서 있음, 대략 위치)', ''),
    (4, 2, '⑧ 카메라로 상자 확인 (3회 이상 관측)', ''),
    (2, 1, '⑨ TrainPlan들: 정렬 → 밀어 넘어뜨림 → 다시 정렬 → 넘어가며 싣기', ''),
    (2, 3, '⑩ gate/command: 앞 게이트 닫기 (어떻게 끝나든)', ''),
    (2, 0, '⑪ 결과: loaded · SkillCode · 못 실었으면 상자 위치', ''),
]
ROW = 0.72
H = 1.0 + ROW * len(steps)
fig, ax = plt.subplots(figsize=(13.5, 0.62 * H + 1.0))
ax.set_xlim(0, 12); ax.set_ylim(-H, 1.0); ax.axis('off')
for x, name in zip(X, lanes):
    ax.text(x, 0.45, name, ha='center', va='center', fontsize=10.5,
            bbox=dict(boxstyle='round,pad=0.4', fc='#eaf2fb' if x < 2 else '#eef7ea' if x < 7 else '#fff4e0' if x < 9.7 else '#f3f3f3', ec='#666666'))
    ax.plot([x, x], [0.0, -H + 0.3], color='#999999', lw=1, ls=(0, (4, 3)), zorder=0)
for i, (a, b, text, kind) in enumerate(steps):
    y = -0.55 - ROW * i
    if kind == 'self':                                   # a square loop on the lifeline, the text beside it
        x0, w, h = X[a], 0.35, 0.22
        ax.plot([x0, x0 + w, x0 + w], [y + h / 2, y + h / 2, y - h / 2], color='#444444', lw=1.1)
        ax.annotate('', xy=(x0 + 0.02, y - h / 2), xytext=(x0 + w, y - h / 2), arrowprops=dict(arrowstyle='->', color='#444444', lw=1.1))
        ax.text(x0 + w + 0.12, y, text, fontsize=9.5, va='center', ha='left')
    else:
        ax.annotate('', xy=(X[b], y - 0.1), xytext=(X[a], y - 0.1), arrowprops=dict(arrowstyle='->', color='#444444', lw=1.2))
        ax.text(min(X[a], X[b]) + 0.12, y + 0.02, text, fontsize=9.5, ha='left', va='bottom')
ax.text(0.05, -H + 0.05, '①–⑥: 임무 한 단계 (매 동작 뒤 다시 계획)    ⑦–⑪: 스킬 호출 (LoadBox; Unload·Dock도 같은 구조)', fontsize=9, color='#555555')
plt.tight_layout()
plt.savefig('04_sequence.png', dpi=160)
plt.savefig('04_sequence.svg')
