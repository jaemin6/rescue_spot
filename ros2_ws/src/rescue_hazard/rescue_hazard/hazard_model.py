
import math
import heapq

# ==========================================
# 1. 건물 및 격자 설정
# ==========================================

# build_collapsed_building.py에서 가져온 1층 좌표 범위
X0 = 4.0
X1 = 22.0
Y0 = -6.0
Y1 = 6.0

# 격자 한 칸의 크기 (m)
GRID_SIZE = 0.1

# X, Y 방향 격자 개수
GRID_WIDTH = round((X1 - X0) / GRID_SIZE)
GRID_HEIGHT = round((Y1 - Y0) / GRID_SIZE)


# ==========================================
# 2. 가스 농도 계산
# ==========================================

def gas_ppm(distance, ppm_at_1m, spread):
    """
    거리에 따른 가스 농도(PPM) 계산
    """

    distance = max(distance, 0.5)

    ppm = ppm_at_1m * math.exp(
        -(distance - 1) / spread
    ) / distance

    return ppm


# ==========================================
# 3. 화재 온도 계산
# ==========================================

def fire_temperature(distance, rise_at_1m, ambient=20.0):
    """
    거리에 따른 화재 온도 계산
    """

    distance = max(distance, 0.5)

    temperature = ambient + rise_at_1m / (distance ** 2)

    return temperature


# ==========================================
# 4. 실제 좌표 -> 격자 좌표
# ==========================================

def world_to_grid(x, y):
    """
    실제 건물 좌표 (x, y)를 격자 번호 (gx, gy)로 변환

    실제 좌표 단위: m
    격자 좌표: 0부터 시작
    """

    # 건물 범위 확인
    if not (X0 <= x < X1 and Y0 <= y < Y1):
        raise ValueError("건물 좌표 범위를 벗어났습니다.")

    # 실제 좌표를 격자 번호로 변환
    gx = math.floor((x - X0) / GRID_SIZE)
    gy = math.floor((y - Y0) / GRID_SIZE)

    return gx, gy


# ==========================================
# 5. 격자 좌표 -> 실제 좌표
# ==========================================

def grid_to_world(gx, gy):
    """
    격자 번호 (gx, gy)를 실제 좌표 (x, y)로 변환

    격자 칸의 중심 좌표를 반환
    """

    # 격자 범위 확인
    if not (0 <= gx < GRID_WIDTH and
            0 <= gy < GRID_HEIGHT):
        raise ValueError("격자 좌표 범위를 벗어났습니다.")

    # 격자 중심의 실제 좌표 계산
    x = X0 + (gx + 0.5) * GRID_SIZE
    y = Y0 + (gy + 0.5) * GRID_SIZE

    return x, y


# ==========================================
# 6. 벽 판별
# ==========================================

# 벽 두께 (m)
WALL_THICKNESS = 0.15


def is_wall(x, y):
    """
    실제 좌표 (x, y)가 가스를 막는 벽 안에 있으면 True 반환

    윗부분이 무너져 가스가 넘어가는 벽은 is_low_wall에서 다룬다
    """

    # 가로벽: y = 1.5
    if abs(y - 1.5) <= WALL_THICKNESS / 2:

        # 문 위치 확인
        door1 = 5.9 <= x <= 7.5
        door2 = 16.9 <= x <= 18.5

        # 무너져서 뚫린 구멍
        hole = 11.5 <= x <= 13.0

        # 문도 구멍도 아닌 구간은 벽
        if not door1 and not door2 and not hole:
            return True

    # 세로벽: x = 14.0, y가 1.5 이상인 구간
    if (abs(x - 14.0) <= WALL_THICKNESS / 2
            and y >= 1.5):

        # 윗부분이 무너진 구간. 낮게 남은 벽은 가스가 넘어간다
        hole = 3.0 <= y <= 4.2

        if not hole:
            return True

    # 가로벽: y = -1.5의 동쪽 끝. 내려앉은 2층 바닥에 눌려 막혔다
    if abs(y + 1.5) <= WALL_THICKNESS / 2 and x >= 17.6:
        return True

    return False


def is_low_wall(x, y):
    """
    실제 좌표 (x, y)가 윗부분만 무너진 벽 안에 있으면 True 반환

    남은 높이가 0.7m 이상이라 가스는 넘어가지만,
    Spot 높이에서는 불을 가린다
    """

    # 가로벽: y = -1.5. 서쪽 입구와 x 14.8 ~ 17.2는 뚫려 있다
    return (abs(y + 1.5) <= WALL_THICKNESS / 2
            and (7.6 <= x <= 14.8 or x >= 17.2))

# ==========================================
# 7. 벽 격자 생성
# ==========================================

def build_blocked():
    """
    건물 전체를 격자로 나누고,
    벽에 해당하는 칸을 True로 표시
    """

    blocked = []

    # Y 방향으로 한 줄씩 순회
    for gy in range(GRID_HEIGHT):

        row = []

        # X 방향으로 한 칸씩 순회
        for gx in range(GRID_WIDTH):

            # 격자 중심의 실제 좌표 계산
            x, y = grid_to_world(gx, gy)

            # 벽인지 확인하고 결과 저장
            row.append(is_wall(x, y))

        # 완성된 한 줄을 전체 배열에 추가
        blocked.append(row)

    return blocked

# ==========================================
# 8. 출발점 기준 최단 거리 계산
# ==========================================

def distance_map(start):
    """
    출발점에서 건물 내 모든 격자까지의 최단 거리를 계산
    """

    # 벽 정보 생성
    blocked = build_blocked()

    # 모든 격자의 거리를 무한대로 초기화
    dist = [
        [math.inf for _ in range(GRID_WIDTH)]
        for _ in range(GRID_HEIGHT)
    ]

    # 출발점의 실제 좌표를 격자 좌표로 변환
    sx, sy = world_to_grid(start[0], start[1])

    # 출발점까지의 거리는 0
    dist[sy][sx] = 0.0

    # 우선순위 큐 초기화
    heap = [(0.0, sx, sy)]

    # 상하좌우 및 대각선 8방향
    directions = [
        (-1, -1), (0, -1), (1, -1),
        (-1,  0),          (1,  0),
        (-1,  1), (0,  1), (1,  1)
    ]

    # 큐가 빌 때까지 반복
    while heap:

        # 현재 가장 가까운 격자 꺼내기
        current_dist, gx, gy = heapq.heappop(heap)

        # 이미 더 짧은 거리를 찾은 격자라면 건너뛰기
        if current_dist > dist[gy][gx]:
            continue

        # 주변 8개 격자 확인
        for dx, dy in directions:

            nx = gx + dx
            ny = gy + dy

            # 격자 범위 확인
            if not (0 <= nx < GRID_WIDTH and
                    0 <= ny < GRID_HEIGHT):
                continue

            # 벽이면 이동 불가
            if blocked[ny][nx]:
                continue

            # 이동 방향에 따른 거리 계산
            if dx != 0 and dy != 0:
                move_cost = GRID_SIZE * math.sqrt(2)
            else:
                move_cost = GRID_SIZE

            new_dist = current_dist + move_cost

            # 기존 거리보다 짧으면 갱신
            if new_dist < dist[ny][nx]:

                dist[ny][nx] = new_dist

                heapq.heappush(
                    heap,
                    (new_dist, nx, ny)
                )

    return dist

# ==========================================
# 9. 두 지점 사이의 최단 거리
# ==========================================

def path_distance(a, b):
    """
    벽을 피해 a에서 b까지 가는 최단 거리(m)를 계산

    a, b: 1층의 실제 좌표 (x, y)
    """

    # a에서 모든 격자까지의 거리 계산
    dist = distance_map(a)

    # b의 실제 좌표를 격자 좌표로 변환
    gx, gy = world_to_grid(b[0], b[1])

    return dist[gy][gx]

# ==========================================
# 10. 센서 반응 지연
# ==========================================

class SensorLag:
    """
    참값을 천천히 따라가는 센서

    tau초가 지나면 참값과의 차이를 63% 따라잡는다.
    """

    def __init__(self, tau, initial=0.0):
        """
        tau: 반응 시간 (초)
        initial: 센서의 처음 값
        """

        self.tau = tau
        self.value = initial

    def update(self, true_value, dt):
        """
        dt초가 지난 뒤 센서가 보여주는 값을 계산
        """

        # dt 동안 따라잡는 비율 (0 ~ 1)
        ratio = 1 - math.exp(-dt / self.tau)

        # 이전 값에서 참값 쪽으로 이동
        self.value += (true_value - self.value) * ratio

        return self.value

# ==========================================
# 11. 벽에 가리는지 확인
# ==========================================

def is_visible(a, b):
    """
    a와 b를 잇는 직선이 벽에 막히지 않으면 True 반환

    a, b: 1층의 실제 좌표 (x, y)
    """

    # 직선을 5cm 이하 간격으로 나누기 (벽 두께 15cm보다 촘촘하게)
    steps = max(1, math.ceil(math.dist(a, b) / 0.05))

    for i in range(steps + 1):

        # a에서 b로 가는 도중의 한 점
        t = i / steps
        x = a[0] + (b[0] - a[0]) * t
        y = a[1] + (b[1] - a[1]) * t

        if is_wall(x, y) or is_low_wall(x, y):
            return False

    return True

if __name__ == "__main__":

    print("===== 건물 격자 정보 =====")
    print(f"X 범위: {X0} ~ {X1}m")
    print(f"Y 범위: {Y0} ~ {Y1}m")
    print(f"격자 크기: {GRID_SIZE}m")
    print(f"격자 개수: {GRID_WIDTH} x {GRID_HEIGHT}")
    print(f"전체 격자: {GRID_WIDTH * GRID_HEIGHT}개")

    print("\n===== 좌표 변환 테스트 =====")

    # 실제 좌표를 격자로 변환
    x, y = 10.0, 2.0

    gx, gy = world_to_grid(x, y)

    print(f"실제 좌표: ({x}, {y})")
    print(f"격자 좌표: ({gx}, {gy})")

    # 격자 중심을 실제 좌표로 변환
    wx, wy = grid_to_world(gx, gy)

    print(f"격자 중심 실제 좌표: ({wx:.2f}, {wy:.2f})")

    print("\n===== 기존 함수 테스트 =====")

    print(f"가스 농도: {gas_ppm(3, 8000, 4):.2f} PPM")
    print(f"화재 온도: {fire_temperature(2, 60):.2f} °C")
