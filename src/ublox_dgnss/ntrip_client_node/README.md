ros2 launch ublox_dgnss ublox_rover_hpposllh.launch.py

ros2 launch ublox_dgnss ublox_rover_hpposllh.launch.py

GNSS 상태: ros2 topic echo /ubx_nav_status

RTCM 패킷 수신: ros2 topic echo /ntrip_client/rtcm --qos-profile sensor_data

장치가 RTCM 처리 중인지: ros2 topic echo /ubx_rxm_rtcm --qos-profile sensor_data

 확인 포인트: 실외에서 위성 고정(gps_fix.fix_type >= 3)이 잡혀야 diff_soln과 diff_corr가 true로 바뀌며 RTK가 동작합니다.

