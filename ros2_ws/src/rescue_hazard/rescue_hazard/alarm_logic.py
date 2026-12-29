class AlarmLogic:
    """
    가스 센서 값으로 경보를 판단한다 (멈춰서 재기)

    NORMAL: 걷는 중
    CHECKING: 멈춰서 재는 중
    ALARM: 경보. 한 번 울리면 유지
    """

    def __init__(self, suspect=1000.0, alarm=2500.0, wait=30.0):
        """
        suspect: 의심 기준 (PPM). 넘으면 멈춘다
        alarm: 경보 기준 (PPM)
        wait: 멈춰서 기다리는 시간 (초)
        """

        self.suspect = suspect
        self.alarm = alarm
        self.wait = wait

        self.state = "NORMAL"
        self.next_check = suspect   # 이 값을 넘으면 멈춘다
        self.check_start = None     # 멈춘 시각 (초)

    def update(self, ppm, now):
        """
        센서 값 ppm과 현재 시각 now(초)로 상태를 갱신
        """

        # 경보는 어떤 상태에서든 가장 먼저 판단하고, 울리면 유지한다
        if self.state == "ALARM" or ppm >= self.alarm:
            self.state = "ALARM"

        elif self.state == "NORMAL":

            # 가스가 옅어졌으면 의심 기준을 처음으로 되돌린다
            if ppm < self.suspect:
                self.next_check = self.suspect

            # 기준을 넘으면 멈춰서 재기 시작
            elif ppm >= self.next_check:
                self.state = "CHECKING"
                self.check_start = now

        elif now - self.check_start >= self.wait:

            # 기다려도 경보 기준에 못 미쳤으니 다시 걷는다.
            # 바로 또 멈추지 않도록 다음 기준을 올린다
            self.state = "NORMAL"
            self.next_check = ppm * 1.5

        return self.state
