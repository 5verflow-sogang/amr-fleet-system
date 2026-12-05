# 손님 몸 원본 (scripts/gen_guest_actor.py가 읽는다)

Gazebo는 이 폴더에서 Handbag.png만 읽는다(여자 몸 손가방, 원본 그대로). 생성기가 이 원본에서 `meshes/guest_<몸><k>.dae`·`meshes/anim_<몸>_<동작>.dae`·
`materials/textures/guest_<몸><k>.png`를 만든다. 원본은 고치지 않는다 (옷 색·자세는 생성기가 바꾼다).

| 파일 | 몸 (생성기 이름) | 원본 (Gazebo Fuel) | 만든 사람 | 라이선스 |
|---|---|---|---|---|
| FemaleVisitorWalk.dae, FemaleVisitor.png, Handbag.png | 여자 `f` | https://app.gazebosim.org/Luca/fuel/models/FemaleVisitorWalk | Wan Yi Seow (Open Robotics) | CC-BY 4.0 |
| VisitorKidWalk.dae, VisitorKid.png | 어린이 `k` (키 1.14 m) | https://app.gazebosim.org/Luca/fuel/models/VisitorKidWalk | Wan Yi Seow (Open Robotics) | CC-BY 4.0 |
| PatientWalkingCane.dae, PatientWalkingCane_Diffuse.png | 지팡이 짚은 할머니 `ef` | https://app.gazebosim.org/Luca/fuel/models/PatientWalkingCane | Wan Yi Seow (Open Robotics) | CC-BY 4.0 |
| MaleVisitor.png | 남자 `m`·할아버지 `em` 그림 | https://app.gazebosim.org/OpenRobotics/fuel/models/Male%20visitor | Open Robotics | CC0 1.0 |

남자 뼈대·걷기(`models/dynamic_worker/meshes/MaleVisitorWalk.dae`)는 위 Male visitor 모델의 것과 같은 파일이다.
CC-BY 4.0 표시: 영상·문서에 손님 인물을 쓸 때 끝 자막·출처에 "Human models: Open Robotics (Gazebo Fuel), CC-BY 4.0"을 적는다.
받은 날: 2026-12-05 (Fuel 1.0 API, 각 모델 version 1).
