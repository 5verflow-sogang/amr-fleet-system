"""로봇 한 대마다 띄울 launch 목록. ROS 없이 돈다.

system.launch.py가 이 목록을 launch 동작(include)으로 바꾼다. "무엇을 어떤 인자로 띄우는가"를 여기에 모아
launch 라이브러리 객체를 뜯어보지 않고도 테스트할 수 있게 한다.
"""

import os
from dataclasses import dataclass
from typing import List, NamedTuple, Optional

from amr_bringup.robots import cmd_vel_chain, encoder_seed

# 몸체(spawn_robot body) → Nav2 프로필(nav2.launch.py nav2_profile)·안전·인식 프로필(safety·detection.launch.py profile).
# serving이면 footprint가 서빙 로봇 크기, 순항 속도·안전 노드 근접 저속이 식당 값, 인식 모델이 COCO 원본(사람만)이 된다
NAV2_PROFILE = {'amr': 'warehouse', 'serving': 'restaurant'}
# 이 대수부터 식당 Nav2는 컴포지션이 필수 (Options.validate)
RESTAURANT_COMPOSITION_MIN_ROBOTS = 4

# off: DiffDrive odom TF를 그대로 씀 (지도 매핑 등 위치추정 자체가 필요 없을 때)
# amcl: AMCL + EKF 두 개 (기본, 물류센터 KPI에 쓰는 것)
# ground_truth: 시뮬레이터 정답 위치로 대신함 - 식당 시연 녹화 전용, 물류센터 KPI에는 안 씀
#   (amr_localization README "정답 위치로 대신하기")
LOCALIZATION_MODES = ('off', 'amcl', 'ground_truth')
# 예전 불리언 값(localization:=true/false)도 계속 받는다. 아직 머지 안 된 브랜치·하네스 시나리오가 쓸 수 있다.
# true는 예전 그대로 AMCL + EKF, false는 DiffDrive odom TF (대소문자 무관, 예전 flag()와 같이)
LOCALIZATION_ALIASES = {'true': 'amcl', 'false': 'off'}
# system.launch.py choices에 넣는 값 (launch choices는 대소문자를 가른다)
LOCALIZATION_CHOICES = LOCALIZATION_MODES + tuple(v for a in LOCALIZATION_ALIASES for v in (a, a.capitalize()))


def localization_map(loc_map: str, map_path: str) -> str:
    """AMCL이 볼 위치추정 지도. auto면 경로 지도 옆 같은 이름의 _loc 지도(restaurant_gt → restaurant_loc)가 있을 때 그것,
    없으면 ''(경로 지도를 그대로 씀). 경로 지도(충돌 상자를 바닥~상판 통째로 칠함)와 LiDAR가 보는 모양이 다른 월드에서
    AMCL만 보이는 단면 지도를 쓰게 한다 (amr_mapping tools/restaurant_loc_map.py, docs/algorithms/driving-budget.md)."""
    value = (loc_map or '').strip()
    if value.lower() in ('', 'none', 'off'):
        return ''
    if value.lower() != 'auto':
        return value
    stem, ext = os.path.splitext(map_path or '')
    if not stem.endswith('_gt'):
        return ''
    candidate = stem[:-len('_gt')] + '_loc' + ext
    return candidate if os.path.isfile(candidate) else ''


def localization_mode(value) -> str:
    """localization 인자 → off / amcl / ground_truth. 예전 불리언(True/False, 'true'/'false')은 amcl / off로 바꾼다."""
    if isinstance(value, bool):
        return 'amcl' if value else 'off'
    text = str(value).strip()
    return LOCALIZATION_ALIASES.get(text.lower(), text)


class Include(NamedTuple):
    """다른 패키지의 launch 하나와 넘길 인자."""
    package: str
    launch: str
    arguments: dict


@dataclass
class Options:
    """system.launch.py 인자 중 로봇 스택을 정하는 것."""
    localization: str = 'amcl'
    bt: bool = True
    fleet: bool = True
    nav2: bool = False
    zone_client: bool = False
    tracking: bool = False
    safety: bool = False
    detection: bool = False
    docking: bool = False
    # true / false / 카메라를 켤 로봇 이름 목록 'amr_01,amr_03' (시연 로봇 시점: CPU로 5대를 다 그리면 RTF 0.37)
    enable_camera: object = False
    congestion_filter: str = 'none'
    # Nav2 서버 5개를 컨테이너 하나로 (DDS 참가자를 줄인다. 식당 시연 5대 + 추적)
    nav2_composition: bool = False
    payload_mass: str = '0.0'
    seed: int = 0
    map: str = ''
    # AMCL만 볼 위치추정 지도 (auto / 경로 / 빈 값). localization_map()이 정한다
    loc_map: str = ''
    map_origin_in_world: str = '[0, 0, 0]'
    use_imu: str = 'true'
    zones_file: str = ''
    # 허가 없이 서는 자리 (구역 경계 앞 m). 식당은 1.0: 0.5면 기다리는 로봇이 출구 길목을 막는다 (zone_client.launch.py).
    # 12/3까지 system.launch가 이 인자를 선언·전달하지 않아 하네스가 1.0을 넘겨도 늘 0.5로 돌았다 (설계 M)
    zone_stop_margin_m: str = '0.5'
    # 식당 좌석 띠 속도 (amr_zone_client seat_speed.py, 12/5 시연 스위치). 좌석 옆을 앉은 손님 손발이 닿기 전에 설 속도로.
    # zone_client가 Nav2 speed_limit으로 낸다 - 혼잡도 SpeedFilter(congestion_filter:=speed)와 같은 토픽이라 같이 못 켠다
    seat_speed: bool = False
    # 식당 전역 costmap 다른 로봇 (nav2_profile FLEET_PEER_MODES): wall = 모두 곧바로 벽(기본), state = 머무는 상태만 벽(비교용)
    fleet_peer_mode: str = 'wall'
    # RViz E-Stop 버튼 노드 (로봇마다 프로세스 하나 = DDS 참가자 하나). 화면 없는 실행에서는 끈다 (설계 L, 5대 참가자 약 111/112)
    estop_button: bool = True
    body: str = 'amr'
    # 겉모습 (시각만, amr_description look:=). classic = 지금 모양
    look: str = 'classic'
    # amr_bt.yaml 위에 얹을 파일 (배터리 실험). 비우면 없음
    bt_params_file: str = ''

    def __post_init__(self) -> None:
        self.localization = localization_mode(self.localization)

    def camera_names(self) -> List[str]:
        """enable_camera가 로봇 이름 목록이면 그 이름들, true/false면 빈 목록."""
        value = str(self.enable_camera).replace(' ', '')
        return [] if value.lower() in ('true', 'false') else [n for n in value.split(',') if n]

    def has_camera(self, name: str) -> bool:
        return str(self.enable_camera).strip().lower() == 'true' or name in self.camera_names()

    def validate(self, robot_names: Optional[List[str]] = None) -> None:
        if robot_names is not None:
            unknown = sorted(set(self.camera_names()) - set(robot_names))
            if unknown:
                raise RuntimeError(f'enable_camera에 없는 로봇: {", ".join(unknown)} (로봇: {", ".join(robot_names)})')
        if self.body not in NAV2_PROFILE:
            raise RuntimeError(f'body는 {", ".join(NAV2_PROFILE)} 중 하나: {self.body!r}')
        if self.look not in ('classic', 'realistic'):
            raise RuntimeError(f'look은 classic 또는 realistic: {self.look!r}')
        if self.localization not in LOCALIZATION_MODES:
            raise RuntimeError(f'localization은 {", ".join(LOCALIZATION_MODES)} 중 하나: {self.localization!r}')
        if self.nav2 and self.localization == 'off':
            raise RuntimeError(
                'nav2:=true는 map → odom TF를 내는 위치추정이 필요하다 (localization:=amcl 또는 ground_truth)')
        if self.seat_speed and not self.zone_client:
            raise RuntimeError('seat_speed:=true는 zone_client가 낸다 (zone_client:=true)')
        if self.seat_speed and self.congestion_filter == 'speed':
            # 둘 다 <ns>/speed_limit에 내서 서로 덮어쓴다
            raise RuntimeError('seat_speed:=true와 congestion_filter:=speed는 같은 speed_limit 토픽이라 같이 못 켠다')
        if self.docking and not self.nav2:
            # nav2:=false면 BT 이동이 자리채움이라 로봇이 스테이션에 가지 않고 제자리에서 도킹을 시도한다 (마커판이 안 보여 904)
            raise RuntimeError('docking:=true는 로봇이 스테이션까지 가야 해서 Nav2가 필요하다 (nav2:=true)')
        all_cameras = str(self.enable_camera).strip().lower() == 'true'
        if self.detection and not (all_cameras or self.camera_names()):
            raise RuntimeError('detection:=true는 카메라가 필요하다 (enable_camera:=true 또는 로봇 이름)')
        if (robot_names is not None and len(robot_names) >= RESTAURANT_COMPOSITION_MIN_ROBOTS and self.nav2
                and NAV2_PROFILE.get(self.body) == 'restaurant' and not self.nav2_composition):
            # 식당 4대 이상 + Nav2를 서버마다 프로세스로 띄우면 DDS 참가자 한도(약 111/112)를 넘어 탐색이 깨진다 (12/3 실측)
            raise RuntimeError(
                f'식당 로봇 {len(robot_names)}대 Nav2는 nav2_composition:=true가 필요하다 (DDS 참가자 한도, 설계 U15)')
        if self.docking and not all_cameras:
            # BT가 모든 로봇에서 도킹 서버를 부르므로 일부만 켜면 카메라 없는 로봇의 작업이 실패한다
            raise RuntimeError('docking:=true는 모든 로봇에 카메라가 필요하다 (enable_camera:=true)')


def robot_stack(opt: Options, index: int, name: str, pose, map_pose) -> List[Include]:
    """index번째 로봇(name)의 launch 목록. 순서대로 띄운다.

    pose: 스폰 자세 (x, y, yaw) world, map_pose: 같은 자세를 map 좌표로 바꾼 값 (AMCL 초기 위치).
    """
    opt.validate()
    x, y, yaw = pose
    mx, my, myaw = map_pose
    chain = cmd_vel_chain(opt.zone_client, opt.safety)
    stack = [
        Include('amr_gazebo', 'spawn_robot.launch.py', dict(
            namespace=name, x=x, y=y, yaw=yaw,
            # EKF(ekf_local) 또는 ground_truth_localization이 odom → base_footprint를 내므로
            # DiffDrive TF는 끈다 (docs/api.md 2-1절). off일 때만 DiffDrive가 낸다
            publish_odom_tf='true' if opt.localization == 'off' else 'false',
            enable_camera=str(opt.has_camera(name)).lower(), payload_mass=opt.payload_mass, body=opt.body,
            look=opt.look, use_sim_time='true')),
        Include('amr_odometry', 'odometry.launch.py', dict(
            namespace=name, encoder_seed=encoder_seed(opt.seed, index), use_sim_time='true')),
        Include('amr_odometry', 'sensor_filters.launch.py', dict(namespace=name, use_sim_time='true')),
    ]
    if opt.localization == 'amcl':
        # 위치추정 건강 감시(kidnap_recovery): 식당(serving)만 켠다. 모든 주행 여유가 위치 오차 5 cm를 전제로 하므로 amcl이
        # 튀면 로봇을 세우고 다시 잡는다. 물류센터는 하네스 kidnap 시나리오가 따로 띄우므로 그대로 끈다.
        # 식당 임계값·회전 끔 근거: amr_localization config/kidnap_recovery_restaurant.yaml
        stack.append(Include('amr_localization', 'localization.launch.py', dict(
            namespace=name, map=opt.map, loc_map=localization_map(opt.loc_map, opt.map), profile=NAV2_PROFILE[opt.body],
            start_map_server='true' if index == 0 else 'false', use_imu=opt.use_imu,
            initial_x=mx, initial_y=my, initial_yaw=myaw,
            kidnap_recovery='true' if opt.body == 'serving' else 'false', use_sim_time='true')))
    elif opt.localization == 'ground_truth':
        # 식당 시연 녹화 전용 (물류센터 KPI에는 안 씀) - amr_localization README "정답 위치로 대신하기"
        stack.append(Include('amr_localization', 'ground_truth_localization.launch.py', dict(
            namespace=name, map_origin_in_world=opt.map_origin_in_world, map=opt.map,
            start_map_server='true' if index == 0 else 'false', use_sim_time='true')))
    if opt.bt:
        stack.append(Include('amr_bt', 'amr_bt.launch.py', dict(
            namespace=name, relayed='true' if opt.fleet else 'false', use_sim_time='true',
            use_nav2='true' if opt.nav2 else 'false', use_docking='true' if opt.docking else 'false',
            params_file=opt.bt_params_file)))
    if opt.nav2:
        # keepout은 로봇별 필터 정보 (system.launch가 혼잡도 노드에 로봇 이름을 넘긴다): 그 로봇이 이미 들어가 있는 구역과
        # 목적지 구역은 그 로봇에게만 풀린다 (금지 구역 안에서 출발해 테이블에 붙어 갇히던 것, 11/30 1-2 켬)
        keepout_info = f'/{name}/congestion_keepout_info' if opt.congestion_filter == 'keepout' else ''
        stack.append(Include('amr_bringup', 'nav2.launch.py', dict(
            namespace=name, cmd_vel_topic=chain['nav_out'], nav2_profile=NAV2_PROFILE[opt.body],
            congestion_filter=opt.congestion_filter, keepout_info_topic=keepout_info,
            use_composition=str(opt.nav2_composition).lower(), fleet_peer_mode=opt.fleet_peer_mode,
            use_sim_time='true')))
    if opt.zone_client:
        # 서버와 같은 구역 목록. zones.yaml은 world 좌표라 TF map ← world(system.launch가 발행)로
        # 바꿔 쓰게 한다 (구역 1.5 m 어긋남 수정). 로봇 위치는 네임스페이스 안 상대 토픽
        # (robot_pose_topic 기본값)이라 접두어를 따로 넘길 게 없다 (perf/zone-client-pose-topic)
        stack.append(Include('amr_zone_client', 'zone_client.launch.py', dict(
            namespace=name, robot_id=name, zones_file=opt.zones_file, zones_frame='world',
            stop_margin_m=opt.zone_stop_margin_m, cmd_vel_out_topic=chain['zone_out'],
            profile=NAV2_PROFILE[opt.body], seat_speed=str(opt.seat_speed).lower(), use_sim_time='true')))
    if opt.docking:
        # 도킹 서버는 Nav2 컨트롤러 자리로 속도를 낸다 (같은 cmd_vel 체인)
        stack.append(Include('amr_docking', 'docking.launch.py', dict(
            namespace=name, cmd_vel_topic=chain['nav_out'], use_sim_time='true')))
    if opt.tracking:
        stack.append(Include('amr_tracking', 'tracking.launch.py', dict(
            namespace=name, profile=NAV2_PROFILE[opt.body], use_sim_time='true')))
    if opt.detection and opt.has_camera(name):
        stack.append(Include('amr_detection', 'detection.launch.py', dict(
            namespace=name, profile=NAV2_PROFILE[opt.body], use_sim_time='true')))
    if opt.safety:
        stack.append(Include('amr_safety', 'safety.launch.py', dict(
            namespace=name, cmd_vel_in_topic=chain['safety_in'], profile=NAV2_PROFILE[opt.body],
            estop_button=str(opt.estop_button).lower(), use_sim_time='true')))
    return stack
