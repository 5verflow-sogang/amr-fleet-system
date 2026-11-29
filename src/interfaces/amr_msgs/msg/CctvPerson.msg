# 고정 카메라(CCTV) 한 대가 한 프레임에서 본 사람 1명. 좌표는 CctvPeople.header.frame_id(map) 기준.
# 얼굴·신원은 담지 않는다 (사람 수·위치만, 기능 개선 명세 B.1).

# 카메라 이름 (CctvPeople.camera_id와 같다)
string camera_id

# 이 카메라·이 실행 안에서만 이어지는 임시 추적 번호 (카메라끼리, 노드 재시작 뒤에는 같은 사람이라는 뜻이 아니다)
int32 track_id

# 바닥 위치 (m). z는 0
geometry_msgs/Point position

# 검출 확신도 0~1 (마지막 실제 관측의 검출기 점수)
float32 confidence

# 마지막 실제 관측 뒤 지난 시간 [s]. 0이면 이 프레임에서 실제로 보였다. 0보다 크면 잠깐 놓친(가려진) 사람을
# 마지막 관측 위치로 잠시 유지한 것이다 (추적기 예측 위치가 아니다, amr_cctv_perception tracker.hold_s). 소비자가 기준을 정한다
float32 age_s
