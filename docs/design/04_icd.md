# 4. System Interfaces (ICD)

## 4.1 Coordinate Frames & Units
- **Robot URDF Root (`pelvis`):** Right-handed URDF frame (`+X` forward, `+Y` left, `+Z` up), mapped to Three.js world (`+Z` forward, `+X` right, `+Y` up) via rotation `(-pi/2, 0, -pi/2)`.
- **Units:** Joint angles `rad` (displayed in `deg` and `rad`), angular velocity `rad/s`, linear velocity `m/s`, torque `Nm`, temperatures `deg C`, battery pack voltage `V`, cell voltage `mV`, current `A`, power `W`.

## 4.2 DDS / ROS 2 Telemetry Topics
| Topic (DDS / ROS 2) | Message Type | Rate | Contents |
|---|---|---|---|
| `rt/lowstate` / `/lowstate` | `unitree_hg/LowState_` | 500 Hz (throttled to 12 Hz) | 31 motors (`q`, `dq`, `tau_est`, `temperature[2]`, `vol`, `mode`, `motorstate`), Pelvis IMU |
| `rt/lf/bmsstate` / `/lf/bmsstate` | `unitree_hg/BmsState_` | ~5 Hz | 18S cell voltages (mV), `soc` (%), `soh`, `current` (mA), `cycle`, 5 temp probes |
| `rt/lf/mainboardstate` | `unitree_hg/MainBoardState_` | ~2 Hz | Mainboard temperatures (C), fan states, status words |
| `rt/lf/secondary_imu` | `unitree_hg/IMUState_` | ~20 Hz | Torso IMU RPY, quaternion, gyro, accel, temp |
| `rt/lf/odommodestate` | `unitree_go/SportModeState_` | ~20 Hz | Position `[x,y,z]`, velocity `[vx,vy,vz]`, yaw rate |
| `rt/audio_msg` / `/audio_msg` | `std_msgs/String_` | On speech | JSON ASR transcript, angle, confidence, language |
| `rt/brainco/{left,right}/{cmd,state}` | `unitree_go/MotorCmds_` / `MotorStates_` | On cmd / ~20 Hz | 6 fingers normalized `[0.0..1.0]` position, speed, current |
| `rt/wirelesscontroller` | `unitree_go/WirelessController_` | 50 Hz active-only | `lx, ly, rx, ry` in `[-1,1]` + 16-bit `keys` bitmask (8 zero tail frames on release) |

## 4.3 `unitree_api` Service RPC Contracts (`Request_` / `Response_`)
Every command carries unique strictly increasing `header.identity.id` (`uint64`) and `header.identity.api_id`:

| Service | Topics | Verified API IDs & Payloads |
|---|---|---|
| `sport` | `rt/api/sport/{request,response}` | GET: `7001` GetFsmId, `7002` GetFsmMode, `7003` GetBalanceMode, `7004` GetSwingHeight, `7005` GetStandHeight, `7007` GetArmSdkStatus, `7008` GetAvailableFsmIds. SET: `7101` `{"data": fsm_id}`, `7102` `{"data": 0\|1}`, `7103` `{"data": swing_m}`, `7104` `{"data": stand_m}`, `7105` `{"velocity":[vx,vy,omega],"duration":s}`, `7106` `{"data": task_id}`, `7107` `{"data": speed_mode}`, `7108` `{"data":[...]}`, `7109` `{"data": bool}` |
| `arm` | `rt/api/arm/{request,response}` | `7106` ExecuteAction `{"data": 11..27\|99}`, `7107` GetActionList `{}` |
| `voice` | `rt/api/voice/{request,response}` | `1001` TTS `{"index":i,"text":s,"speaker_id":0\|1}`, `1004` StopPlay, `1005` GetVolume, `1006` SetVolume `{"volume":0..100}`, `1010` LedControl `{"R":r,"G":g,"B":b}` |
| `motion_switcher` | `rt/api/motion_switcher/{request,response}` | `1001` CheckMode `{}`, `1002` SelectMode `{"name":s}`, `1003` ReleaseMode `{}` |
| `robot_state` | `rt/api/robot_state/{request,response}` | `1001` ServiceSwitch `{"name":s,"switch":0\|1}`, `1003` ServiceList `{}`, `1006` GetPkgVersion `{}` |

## 4.4 Web HTTP / SSE / Socket.IO Interface (Port 8084)
- **GET:** `/`, `/health`, `/api/config`, `/api/catalog`, `/api/status`, `/api/events`, `/api/topics?active=0\|1`, `/api/stream` (SSE 12 Hz), `/api/urdf`, `/api/motor_mapping`, `/api/camera/{stream,snapshot,info}`.
- **POST:** `/api/h2/{fsm,velocity,balance,height,speed_mode,arm_task,arm_sdk,punch,arm_action,motion_switcher,service,raw_api,estop,release_estop}`, `/api/h2/vui/{tts,volume,led}`, `/api/remote/{command,estop,cancel,sticks,raw}`, `/api/hands/{command,service}`, `/api/sim/fault`.
- **Error Handling:** Malformed JSON, NaN/Inf, out-of-range inputs, and unconfirmed hazardous commands return HTTP `400` with `{"ok": false, "error": "..."}`.
