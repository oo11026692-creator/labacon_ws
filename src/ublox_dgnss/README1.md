ros2 launch ublox_dgnss ublox_rover_hpposllh_navsatfix.launch.py

ros2 launch ublox_dgnss ntrip_client.launch.py 

GNSS 상태: ros2 topic echo /ubx_nav_status

RTCM 패킷 수신: ros2 topic echo /ntrip_client/rtcm --qos-profile sensor_data

장치가 RTCM 처리 중인지: ros2 topic echo /ubx_rxm_rtcm --qos-profile sensor_data

 확인 포인트: 실외에서 위성 고정(gps_fix.fix_type >= 3)이 잡혀야 diff_soln과 diff_corr가 true로 바뀌며 RTK가 동작합니다.


ros2 topic echo /fix --qos-profile sensor_data

RTK 관련 주요 토픽
      - /ubx_nav_status – Fix 타입, RTK 상태
      - /ubx_nav_pvt – 기본 PVT 정보
      - /ntrip_client/rtcm – 들어오는 RTCM 바이트
      - /ubx_rxm_rtcm – 수신기가 처리한 RTCM 패킷 로그

