기존 orchard_outdoor.sh, RTAB-Map DB는 수정하지 않습니다. 이 프로필은
outdoor_nav_work.db 에서 얻은 anchor.json과 그 지도의 점유격자만 사용합니다.
1. 기존 RTAB-Map 실행 중: python3 install.py && bash run.sh snapshot
   shared workspace install is required; template mismatch aborts installation.
   snapshot 타임아웃 시 기존 orchard_outdoor.sh map 실행 후 재시도.
2. RTK와 후방 필터는 유지. 기존 shadow, nav/센서 launch, 별도 RViz는 종료.
3. bash run.sh plan-nav (bridge OFF). RViz Fixed Frame=map.
   정지 상태에서 2D Pose Estimate를 현재 위치/방향으로 입력, 2초 이상 정지.
   다른 터미널: bash run.sh status ; GPS_FIXED/FLOAT 확인. bash run.sh plan.
4. 전방 1m 경로와 RViz 방향/통로 확인 후 plan-nav 종료. bash run.sh drive-nav.
   RViz 초기 자세 다시 입력. bash run.sh plan 재확인. 별도 터미널 bash run.sh goal.
   이전 목표가 끝난 상태에서 GO, drive ready 후 RViz Nav2 Goal. 첫 시험은
   평지·전방 1 m, FIXED 출발, 0.05 m/s 상한. stop: bash run.sh stop.
   goal 모니터 Ctrl+C만으로 차량을 정지시키지 않습니다.
구성: 기존 RGB-D는 /vo/odom만, RTAB-Map과 비전 relay 대신 저장된 격자와
GPS 노드 사용. map->odom 고정 단위변환, odom->base_link는 실제 위치 관측
시각으로만 발행. /orchard/gps_odom이 Nav2/브리지 공통 입력입니다.
GPS 거절/누락 시 정상 RGB-D를 최대 GPS 이후 1.5초 사용, 이후 출력 중지.
IMU 간격 0.35초 초과 시 새 초기 자세 필요. 이동 중 재초기화 금지.
운행 중 임의 자세 클릭은 무시. 장시간 gyro 드리프트/경사면과 장거리
정밀도는 검증되지 않음. 지도 방향은 1회의 짧은 직선 기록에서 추정함.
계획 성공은 주행 안전/성공 보장이 아닙니다. 기존 충돌 및 정지 조건 유지.
원복: stop 후 GPS launch를 종료하고 기존 야외 launch 사용.
