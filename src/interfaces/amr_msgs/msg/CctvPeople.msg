# 고정 카메라(CCTV) 한 대의 한 프레임 사람 관측 묶음. 카메라마다 따로 발행한다.
# 토픽: /fleet/cctv_people (발행: amr_cctv_perception cctv_node, 구독: amr_fleet_manager congestion_node source:=cctv)
#
# valid=true, people=[]  : 정상 영상·추론·보정에서 실제로 사람 0명
# valid=false            : 영상 끊김·추론 실패·보정 없음 등으로 이번 관측을 믿을 수 없다 (0명으로 세지 않는다, 혼잡도는 unknown)
# 일정 시간 아무 묶음도 안 오면 소비자가 stale(unknown)로 본다

# stamp: 원본 영상 프레임 시각 (sensor_msgs/Image.header.stamp, 시뮬레이션 시간). valid=false면 판정 시각
# frame_id: 사람 좌표계 ("map")
std_msgs/Header header

# 카메라 이름 (예: "top")
string camera_id

bool valid

# 이번 프레임에 관측된 사람 (+ 잠깐 놓친 사람을 마지막 관측 위치로 hold_s까지, age_s > 0으로 구분).
# 추적기가 예측만 한 위치는 넣지 않는다
CctvPerson[] people
