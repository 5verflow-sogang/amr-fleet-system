"""로봇 한 대의 launch 목록 (amr_bringup.stack). ROS 없이 돈다."""

import pytest

from amr_bringup.stack import LOCALIZATION_CHOICES, Options, localization_map, localization_mode, robot_stack

POSE = (21.0, -19.0, 1.57)
MAP_POSE = (21.0, -20.5, 1.57)


def stack(index=0, **flags):
    return robot_stack(Options(**flags), index, 'amr_02', POSE, MAP_POSE)


def launches(items):
    return [i.launch for i in items]


def args(items, launch):
    found = [i.arguments for i in items if i.launch == launch]
    assert len(found) == 1, (launch, launches(items))
    return found[0]


def test_default_is_stage_one():
    assert launches(stack()) == ['spawn_robot.launch.py', 'odometry.launch.py', 'sensor_filters.launch.py',
                                 'localization.launch.py', 'amr_bt.launch.py']


def test_stage_two():
    assert launches(stack(nav2=True, zone_client=True))[-2:] == ['nav2.launch.py', 'zone_client.launch.py']


def test_stage_three_safety_is_last():
    items = stack(nav2=True, zone_client=True, tracking=True, safety=True)
    assert launches(items)[-4:] == ['nav2.launch.py', 'zone_client.launch.py', 'tracking.launch.py',
                                    'safety.launch.py']


def test_every_include_gets_namespace_and_sim_time():
    items = stack(nav2=True, zone_client=True, tracking=True, safety=True,
                  detection=True, docking=True, enable_camera=True)
    for item in items:
        assert item.arguments['namespace'] == 'amr_02', item
        assert item.arguments['use_sim_time'] == 'true', item


@pytest.mark.parametrize('zone_client, safety, nav_out, zone_out, safety_in', [
    (False, False, 'cmd_vel', None, None),
    (True, False, 'cmd_vel_nav', 'cmd_vel', None),
    (False, True, 'cmd_vel_nav', None, 'cmd_vel_nav'),
    (True, True, 'cmd_vel_nav', 'cmd_vel_zone_limited', 'cmd_vel_zone_limited'),
])
def test_cmd_vel_topics_follow_chain(zone_client, safety, nav_out, zone_out, safety_in):
    items = stack(nav2=True, zone_client=zone_client, safety=safety)
    assert args(items, 'nav2.launch.py')['cmd_vel_topic'] == nav_out
    if zone_out:
        assert args(items, 'zone_client.launch.py')['cmd_vel_out_topic'] == zone_out
    if safety_in:
        assert args(items, 'safety.launch.py')['cmd_vel_in_topic'] == safety_in


def test_zone_client_uses_server_zones():
    items = robot_stack(Options(nav2=True, zone_client=True, zones_file='/z.yaml'), 0, 'amr_02', POSE, MAP_POSE)
    zone = args(items, 'zone_client.launch.py')
    assert (zone['robot_id'], zone['zones_file']) == ('amr_02', '/z.yaml')
    assert zone['stop_margin_m'] == '0.5'
    # zones.yaml은 world 좌표라 TF map ← world로 바꿔 쓴다. 로봇 위치는 네임스페이스 안 상대
    # 토픽(robot_pose_topic 기본값)이라 접두어를 따로 넘기지 않는다 (perf/zone-client-pose-topic)
    assert zone['zones_frame'] == 'world'


def test_fleet_peer_mode_defaults_to_wall_and_passed_to_nav2():
    items = robot_stack(Options(nav2=True), 0, 'amr_01', POSE, MAP_POSE)
    assert args(items, 'nav2.launch.py')['fleet_peer_mode'] == 'wall'
    items = robot_stack(Options(nav2=True, fleet_peer_mode='state'), 0, 'amr_01', POSE, MAP_POSE)
    assert args(items, 'nav2.launch.py')['fleet_peer_mode'] == 'state'


def test_seat_speed_is_off_by_default_and_passed_to_zone_client():
    items = robot_stack(Options(nav2=True, zone_client=True), 0, 'amr_02', POSE, MAP_POSE)
    assert args(items, 'zone_client.launch.py')['seat_speed'] == 'false'
    items = robot_stack(Options(nav2=True, zone_client=True, seat_speed=True), 0, 'amr_02', POSE, MAP_POSE)
    assert args(items, 'zone_client.launch.py')['seat_speed'] == 'true'


@pytest.mark.parametrize('opt', [dict(zone_client=False), dict(zone_client=True, congestion_filter='speed')])
def test_seat_speed_rejects_missing_zone_client_or_speed_filter(opt):
    with pytest.raises(RuntimeError):
        Options(nav2=True, seat_speed=True, **opt).validate()


def test_zone_client_stop_margin_is_overridable_for_the_restaurant():
    items = robot_stack(Options(nav2=True, zone_client=True, zone_stop_margin_m='1.0'), 0, 'amr_02', POSE, MAP_POSE)
    assert args(items, 'zone_client.launch.py')['stop_margin_m'] == '1.0'


def test_bt_follows_nav2_and_docking():
    assert (args(stack(), 'amr_bt.launch.py')['use_nav2'], args(stack(), 'amr_bt.launch.py')['use_docking']) \
        == ('false', 'false')
    bt = args(stack(nav2=True, docking=True, enable_camera=True), 'amr_bt.launch.py')
    assert (bt['use_nav2'], bt['use_docking']) == ('true', 'true')


def test_docking_server_drives_through_same_chain():
    items = stack(nav2=True, zone_client=True, safety=True, docking=True, enable_camera=True)
    assert args(items, 'docking.launch.py')['cmd_vel_topic'] == args(items, 'nav2.launch.py')['cmd_vel_topic']


def test_body_picks_spawn_body_and_nav2_profile():
    items = stack(nav2=True)
    assert (args(items, 'spawn_robot.launch.py')['body'], args(items, 'nav2.launch.py')['nav2_profile']) \
        == ('amr', 'warehouse')
    items = stack(nav2=True, body='serving')
    assert (args(items, 'spawn_robot.launch.py')['body'], args(items, 'nav2.launch.py')['nav2_profile']) \
        == ('serving', 'restaurant')


def test_look_goes_to_spawn():
    # 겉모습은 시각만 (amr_description look:=). 기본은 지금 모양
    assert args(stack(), 'spawn_robot.launch.py')['look'] == 'classic'
    assert args(stack(body='serving', look='realistic'), 'spawn_robot.launch.py')['look'] == 'realistic'
    with pytest.raises(RuntimeError):
        stack(look='pretty')


@pytest.mark.parametrize('body, profile', [('amr', 'warehouse'), ('serving', 'restaurant')])
def test_body_picks_safety_profile(body, profile):
    # 식당(serving)은 안전 노드도 식당 값(서빙 로봇 몸체, 근접 저속)을 쓴다
    assert args(stack(nav2=True, safety=True, body=body), 'safety.launch.py')['profile'] == profile


@pytest.mark.parametrize('body, profile', [('amr', 'warehouse'), ('serving', 'restaurant')])
def test_body_picks_detection_profile(body, profile):
    # 식당(serving)은 인식도 식당 값(COCO 원본 모델, 사람만)을 쓴다. v1은 식당 의자·바닥을 사람·화물로 잡았다
    items = stack(detection=True, enable_camera=True, body=body)
    assert args(items, 'detection.launch.py')['profile'] == profile


def test_map_server_only_on_first_robot():
    assert args(stack(index=0), 'localization.launch.py')['start_map_server'] == 'true'
    assert args(stack(index=1), 'localization.launch.py')['start_map_server'] == 'false'


def test_loc_map_auto_picks_sibling_loc_map(tmp_path):
    # 식당: 경로 지도 restaurant_gt 옆에 restaurant_loc이 있으면 AMCL은 그것을 본다 (경로 지도는 그대로)
    gt = tmp_path / 'restaurant_gt.yaml'
    loc = tmp_path / 'restaurant_loc.yaml'
    gt.write_text('image: x.pgm\n')
    loc.write_text('image: y.pgm\n')
    items = stack(map=str(gt), loc_map='auto')
    assert args(items, 'localization.launch.py')['map'] == str(gt)
    assert args(items, 'localization.launch.py')['loc_map'] == str(loc)


def test_loc_map_auto_without_sibling_keeps_route_map(tmp_path):
    # 물류센터 지도처럼 _loc 짝이 없으면 AMCL도 경로 지도를 그대로 본다 (지금 동작과 같다)
    gt = tmp_path / 'warehouse_gt.yaml'
    gt.write_text('image: x.pgm\n')
    assert localization_map('auto', str(gt)) == ''
    assert localization_map('auto', str(tmp_path / 'warehouse_v2_0025.yaml')) == ''
    assert args(stack(map=str(gt), loc_map='auto'), 'localization.launch.py')['loc_map'] == ''


@pytest.mark.parametrize('value', ['', 'none', 'off', 'None'])
def test_loc_map_off_values(tmp_path, value):
    (tmp_path / 'restaurant_loc.yaml').write_text('image: y.pgm\n')
    assert localization_map(value, str(tmp_path / 'restaurant_gt.yaml')) == ''


@pytest.mark.parametrize('body, profile', [('amr', 'warehouse'), ('serving', 'restaurant')])
def test_body_picks_amcl_profile(body, profile):
    # 식당(serving)은 AMCL에 빔 건너뛰기 덧씌움(amcl_restaurant.yaml)을 얹는다. 물류센터는 amcl.yaml 그대로
    assert args(stack(body=body), 'localization.launch.py')['profile'] == profile


@pytest.mark.parametrize('body, on', [('amr', 'false'), ('serving', 'true')])
def test_kidnap_recovery_only_for_restaurant(body, on):
    # 위치추정 건강 감시는 식당(serving)만 켠다. 물류센터는 그대로
    assert args(stack(body=body), 'localization.launch.py')['kidnap_recovery'] == on


def test_loc_map_explicit_path_is_used_as_is():
    assert localization_map('/maps/custom.yaml', '/maps/restaurant_gt.yaml') == '/maps/custom.yaml'


def test_localization_off_uses_diffdrive_tf():
    items = stack(localization='off')
    assert 'localization.launch.py' not in launches(items)
    assert 'ground_truth_localization.launch.py' not in launches(items)
    assert args(items, 'spawn_robot.launch.py')['publish_odom_tf'] == 'true'


def test_localization_ground_truth_uses_gt_launch_and_no_diffdrive_tf():
    items = stack(localization='ground_truth')
    assert 'localization.launch.py' not in launches(items)
    gt = args(items, 'ground_truth_localization.launch.py')
    assert args(items, 'spawn_robot.launch.py')['publish_odom_tf'] == 'false'
    assert gt['map_origin_in_world'] == '[0, 0, 0]'  # Options 기본값


def test_ground_truth_starts_map_server_only_on_first_robot():
    # Nav2 전역 costmap이 /map을 구독한다. amcl처럼 첫 로봇에서만 지도 서버를 띄운다
    first = args(robot_stack(Options(localization='ground_truth', map='m.yaml'), 0, 'amr_01', POSE, MAP_POSE),
                 'ground_truth_localization.launch.py')
    second = args(robot_stack(Options(localization='ground_truth', map='m.yaml'), 1, 'amr_02', POSE, MAP_POSE),
                  'ground_truth_localization.launch.py')
    assert (first['start_map_server'], first['map']) == ('true', 'm.yaml')
    assert second['start_map_server'] == 'false'



@pytest.mark.parametrize('old, mode', [
    ('true', 'amcl'), ('True', 'amcl'), (True, 'amcl'), (' TRUE ', 'amcl'),
    ('false', 'off'), ('False', 'off'), (False, 'off'),
    ('amcl', 'amcl'), ('ground_truth', 'ground_truth'), ('off', 'off')])
def test_old_boolean_localization_values_still_work(old, mode):
    # 아직 머지 안 된 브랜치·하네스 시나리오가 localization:=true/false를 쓸 수 있다
    assert localization_mode(old) == mode
    assert Options(localization=old).localization == mode


def test_localization_true_is_the_old_amcl_stack():
    assert launches(stack(localization='true')) == launches(stack(localization='amcl'))
    assert args(stack(localization='true'), 'spawn_robot.launch.py')['publish_odom_tf'] == 'false'


def test_localization_false_is_the_old_diffdrive_tf():
    items = stack(localization='false')
    assert launches(items) == launches(stack(localization='off'))
    assert args(items, 'spawn_robot.launch.py')['publish_odom_tf'] == 'true'


def test_nav2_with_localization_false_still_rejected():
    with pytest.raises(RuntimeError, match='localization'):
        Options(nav2=True, localization='false').validate()


def test_launch_choices_accept_old_values():
    for value in ('amcl', 'ground_truth', 'off', 'true', 'false', 'True', 'False'):
        assert value in LOCALIZATION_CHOICES

@pytest.mark.parametrize('flags, message', [
    ({'nav2': True, 'localization': 'off'}, 'localization'),
    ({'localization': 'warehouse'}, 'localization'),
    ({'detection': True}, 'enable_camera'),
    ({'docking': True, 'enable_camera': True}, 'nav2'),
    ({'docking': True, 'nav2': True}, 'enable_camera'),
    # 도킹은 BT가 모든 로봇에서 부르므로 일부 로봇만 카메라를 켜면 안 된다
    ({'docking': True, 'nav2': True, 'enable_camera': 'amr_02'}, 'enable_camera'),
    ({'body': 'forklift'}, 'body'),
])
def test_invalid_options(flags, message):
    with pytest.raises(RuntimeError, match=message):
        stack(**flags)


@pytest.mark.parametrize('value, cameras', [
    (False, {}), (True, {'amr_01', 'amr_02'}), ('false', {}), ('True', {'amr_01', 'amr_02'}),
    ('amr_01', {'amr_01'}), ('amr_02, amr_05', {'amr_02'}),
])
def test_camera_per_robot(value, cameras):
    # 시연 로봇 시점: 이름을 준 로봇만 카메라를 켜고, 인식(detection)도 그 로봇에서만 띄운다
    for name in ('amr_01', 'amr_02'):
        items = robot_stack(Options(enable_camera=value, detection=bool(cameras)), 0, name, POSE, MAP_POSE)
        on = name in cameras
        assert args(items, 'spawn_robot.launch.py')['enable_camera'] == str(on).lower(), (value, name)
        assert ('detection.launch.py' in launches(items)) == on, (value, name)


def test_camera_names_must_be_robots():
    Options(enable_camera='amr_01,amr_03').validate(['amr_01', 'amr_02', 'amr_03'])
    with pytest.raises(RuntimeError, match='amr_07'):
        Options(enable_camera='amr_01,amr_07').validate(['amr_01', 'amr_02'])


def test_congestion_filter_reaches_nav2():
    assert args(stack(nav2=True), 'nav2.launch.py')['congestion_filter'] == 'none'
    assert args(stack(nav2=True, congestion_filter='keepout'), 'nav2.launch.py')['congestion_filter'] == 'keepout'


def test_keepout_uses_per_robot_info_topic():
    # keepout이면 로봇별 필터 정보 (그 로봇이 들어가 있는 구역·목적지 구역은 그 로봇에게만 풀린다)
    nav2 = args(stack(nav2=True, congestion_filter='keepout'), 'nav2.launch.py')
    assert nav2['keepout_info_topic'] == f"/{nav2['namespace']}/congestion_keepout_info"
    for choice in ('none', 'speed'):
        assert args(stack(nav2=True, congestion_filter=choice), 'nav2.launch.py')['keepout_info_topic'] == ''


def test_nav2_composition_reaches_nav2():
    assert args(stack(nav2=True), 'nav2.launch.py')['use_composition'] == 'false'
    assert args(stack(nav2=True, nav2_composition=True), 'nav2.launch.py')['use_composition'] == 'true'


def test_estop_button_reaches_safety_launch():
    on = args(stack(nav2=True, safety=True), 'safety.launch.py')
    off = args(stack(nav2=True, safety=True, estop_button=False), 'safety.launch.py')
    assert on['estop_button'] == 'true' and off['estop_button'] == 'false'


def test_restaurant_four_robots_need_composition():
    names = [f'amr_0{i}' for i in range(1, 6)]
    with pytest.raises(RuntimeError, match='nav2_composition'):
        Options(nav2=True, body='serving').validate(names)
    Options(nav2=True, body='serving', nav2_composition=True).validate(names)
    Options(nav2=True, body='serving').validate(names[:3])   # 3대까지는 디버그로 띄울 수 있다
    Options(nav2=True, body='amr').validate(names)           # 물류센터는 그대로


def test_restaurant_body_reaches_zone_client_and_tracking():
    # 양보 후진 뒤 확인 몸·추적 TTC 몸이 식당 몸을 쓴다 (전에는 둘 다 물류 0.6 x 0.4)
    items = stack(nav2=True, zone_client=True, tracking=True, safety=True, body='serving')
    assert args(items, 'zone_client.launch.py')['profile'] == 'restaurant'
    assert args(items, 'tracking.launch.py')['profile'] == 'restaurant'
    items = stack(nav2=True, zone_client=True, tracking=True)
    assert args(items, 'zone_client.launch.py')['profile'] == 'warehouse'
    assert args(items, 'tracking.launch.py')['profile'] == 'warehouse'
