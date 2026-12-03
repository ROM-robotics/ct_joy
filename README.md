# $\color{#00c853}{\text{ct joy အသုံးပြုနည်း}}$

ဤ ROS 2 Humble C++ (`ament_cmake`) joystick controller သည် PX4 X500 SITL အတွက်ဖြစ်သည်။ `joy_node` မှ `sensor_msgs/Joy` ကို လက်ခံပြီး uXRCE-DDS မှတစ်ဆင့် PX4 ROS 2 offboard message များကို ထုတ်လွှင့်သည်။

## $\color{red}{\text{ထိန်းချုပ်မှု ခလုတ်များ}}$

Drone ၏ ရှေ့ဘက် (camera ဦးတည်ရာ) သည် လက်ရှိ heading ဖြစ်သည်။ ညာ stick သည် ထို heading ကို အခြေခံ၍ body-frame တွင် ရှေ့/နောက်/ဘေးတိုက် ရွေ့လျားမှုကို ထိန်းချုပ်ပြီး၊ ဘယ် stick သည် throttle နှင့် yaw ကို ထိန်းချုပ်သည် (American hand Mode 2 convention)။ Axis sign များသည် joystick driver/hardware အလိုက် ကွဲပြားနိုင်သဖြင့် သင့်စက်တွင် `ros2 topic echo /joy` ဖြင့် စစ်ဆေးပြီး `invert_*_axis` parameter များဖြင့် ချိန်ညှိပါ (ဤ repo တွင် စမ်းသပ်ထားသော Logitech Cordless RumblePad 2 အတွက် axis 0 နှင့် axis 2 (ဘယ်ညာ axis နှစ်ခု) ၏ LEFT သည် `+1.0`၊ axis 1 နှင့် axis 3 (အပေါ်အောက် axis နှစ်ခု) ၏ UP သည် `+1.0` ဖြစ်သည်)။

| Input | လုပ်ဆောင်ချက် |
|---|---|
| ဘယ် stick အပေါ် (axis 1) | Throttle up — altitude setpoint တိုးသည် |
| ဘယ် stick အောက် | Throttle down — altitude setpoint လျော့သည် |
| ဘယ် stick ဘယ် (axis 0) | Yaw — ဘယ်ဘက်သို့ လှည့်သည် |
| ဘယ် stick ညာ | Yaw — ညာဘက်သို့ လှည့်သည် |
| ညာ stick အပေါ် (axis 3) | Heading ဦးတည်ရာအတိုင်း ရှေ့ (forward, body-frame `vx`) |
| ညာ stick အောက် | Heading ဦးတည်ရာနှင့် ဆန့်ကျင်ဘက် နောက် (backward, body-frame `vx`) |
| ညာ stick ဘယ် (axis 2) | Heading ကို ရှေ့တည့်တည့်ထားပြီး ဘယ်ဘက်သို့ ဘေးတိုက် (strafe left, body-frame `vy`) |
| ညာ stick ညာ | Heading ကို ရှေ့တည့်တည့်ထားပြီး ညာဘက်သို့ ဘေးတိုက် (strafe right, body-frame `vy`) |
| D-pad အပေါ်/အောက် (axis 7) | Altitude ကို အနည်းငယ်တိုး/လျှော့သည် (D-pad analog axis မရှိသော joystick တွင် အလုပ်မလုပ်ပါ) |
| X (button 2) | PX4 ကို Offboard mode သို့ပြောင်းပြီး arm လုပ်ရန် တောင်းဆိုသည် |
| B (button 1) | Disarm လုပ်ရန် တောင်းဆိုသည်။ ဆင်းပြီးမှသာ နှိပ်ပါ |
| Y (button 3) | `takeoff_altitude_m` အမြင့်သို့တက်သည်။ လိုအပ်ပါက Offboard/arm ကိုပါ တောင်းဆိုသည် |
| A (button 0) | PX4 land command ပို့သည် |

Neutral (stick center) တွင် axis တန်ဖိုးများ သုညသို့ ပြန်ရောက်ပြီး deadzone shaping က ၀ ပြန်ထုတ်ပေးသဖြင့် drone သည် hover ဖြစ်နေမည် — altitude၊ horizontal velocity နှင့် yaw rate အားလုံး သုညဖြစ်ကာ လက်ရှိ setpoint ကို ထိန်းထားသည်။

Controller သည် ညာ stick မှ body-frame velocity (`vx` = heading အတိုင်းရှေ့၊ `vy` = heading ကို ရှေ့တည့်တည့်ထား၍ ညာဘက်) ကို တွက်ချက်ပြီး PX4 ၏ local NED frame (x=North, y=East) သို့ ယခု heading (`yaw_rad_`) ဖြင့် rotate လုပ်ပြီးမှသာ `TrajectorySetpoint.velocity` အဖြစ် ထုတ်လွှင့်သည် (`rotate_body_to_ned()`)။ ဤသည်မှာ ENU↔NED axis convention ပြောင်းခြင်း (fixed axis swap/flip) မဟုတ်ဘဲ၊ လက်ရှိ yaw angle ပေါ်မူတည်သော body-to-world rotation ဖြစ်သည် — ထို့ကြောင့် drone ၏ heading မည်သို့ပင်ပြောင်းသွားစေ "ရှေ့" ဆိုသည်မှာ အမြဲတမ်း camera/nose ဦးတည်ရာအတိုင်းသာ ဖြစ်နေမည်။

Setpoint များသည် PX4 local NED frame ကို အသုံးပြုသည်။ Joystick hardware/driver အလိုက် axis sign ကွဲပြားနိုင်သဖြင့် axis index နှင့် ပြောင်းပြန်ညွှန်ကြားမှုကို ROS parameter များဖြင့် သတ်မှတ်နိုင်သည်။

ဘယ် stick ၏ ဒေါင်လိုက် command ကို altitude setpoint တွင် ပေါင်းထည့်သည်။ D-pad သည် ထို altitude setpoint ကို ချိန်ညှိသည်။ Stick ကိုလွှတ်လျှင် altitude ကို ထိန်းထားသည်။ `joy_timeout_sec` အတွင်း `/joy` message မရလျှင် joystick ရွေ့လျားမှု command များကို သုညထားပြီး altitude ကို ထိန်းသည်။

X/Y/A/B ခလုတ်များသည် command မပို့မီ Offboard setpoint ကို အနည်းဆုံး တစ်စက္ကန့်ကျော်ကြာ ကြိုတင်ထုတ်လွှင့်ထားသည် (PX4 ၏ Offboard လိုအပ်ချက်)။ A (land) သို့မဟုတ် B (disarm) command ကို ပို့ပြီးနောက် controller သည် Offboard setpoint stream ကို ရပ်တန့်လိုက်သည် — ဆက်ထုတ်လွှင့်နေပါက PX4 ၏ `nav_state` သည် `OFFBOARD` မှ မရွေ့ဘဲ AUTO_LAND ကို အပြည့်အဝ မလွှဲပေးနိုင်သဖြင့် land-detector က "landed" ကို မအတည်ပြုနိုင်ပဲ disarm ကို ခဏပယ်ချတတ်သည် (`Disarming denied: not landed`)။ X (arm) သို့မဟုတ် Y (takeoff) ကို ထပ်နှိပ်မှသာ Offboard setpoint stream ပြန်စသည်။

Joystick ဖြင့် မောင်းရန် PX4 ၏ **Offboard flight mode** ကို အသုံးပြုပါ။ Velocity နှင့် position သည် flight mode များမဟုတ်ဘဲ Offboard ထံပို့သည့် setpoint ပုံစံများဖြစ်သည်။ ယခု controller သည် ရှေ့/ဘေးရွေ့လျားမှုကို velocity setpoint ဖြင့်၊ အမြင့်ကို position setpoint ဖြင့် ထိန်းထားသော ပေါင်းစပ်ပုံစံကို သုံးထားသည်။ ထို့ကြောင့် joystick ကိုလွှတ်လျှင် အမြင့်မကျဘဲ ဆက်ထိန်းနိုင်သည်။

## $\color{red}{\text{လိုအပ်ချက်များ}}$

- ROS 2 Humble နှင့် `joy` package။
- ROS 2/uXRCE-DDS client နှင့် agent ချိတ်ဆက်ထားသော PX4 SITL။
- PX4 firmware version နှင့် ကိုက်ညီသည့် message definition များဖြင့် build လုပ်ထားသော `px4_msgs`။
- `/fmu/in/...` နှင့် `/fmu/out/vehicle_local_position_v1` ကို ဖော်ပြပေးမည့် DDS topic bridge။

PX4 ROS 2 interface သည် uXRCE-DDS agent ကို အစားမထိုးပါ။ Controller ကို launch မလုပ်မီ သင့် PX4 version အတွက် သင့်လျော်သော command များဖြင့် agent နှင့် PX4 SITL ကို စတင်ပါ။

## $\color{red}{\text{Build နှင့် run}}$

ROS 2 workspace ၏ root directory မှ အောက်ပါ command များကို လုပ်ဆောင်ပါ။

```bash
sudo apt install ros-humble-joy
colcon build --packages-up-to ct_joy
source install/setup.bash
ros2 launch ct_joy ct_joy_controller.launch.py
```
```bash
ros2 launch ct_joy ct_joy_controller.launch.py px4_namespace:=px4_2
```

အခြား PX4 namespace သုံးရန် `px4_namespace` launch argument ကို သတ်မှတ်နိုင်သည်။ ဥပမာ `ros2 launch ct_joy ct_joy_controller.launch.py px4_namespace:=px4_2` ဖြစ်သည်။ Controller layout ကို `ros2 topic echo /joy` ဖြင့်စစ်ပြီး PX4 topic များကို `ros2 topic list | grep /fmu` ဖြင့် အတည်ပြုပါ။ X/B/Y/A ခလုတ်များသည် တစ်ကြိမ်နှိပ်တိုင်း တစ်ကြိမ်သာ အလုပ်လုပ်သည်။ X ကိုနှိပ်၍ arm လုပ်၊ Y ဖြင့် takeoff၊ A ဖြင့် land လုပ်ပြီး ဆင်းပြီးမှ B ဖြင့် disarm လုပ်ပါ။ ခလုတ်အညွှန်းများကွဲပါက အပေါ်ရှိ button index များကို `ros2 topic echo /joy` ဖြင့်စစ်ပါ။

## $\color{red}{\text{အသုံးဝင်သော parameter များ}}$

Launch file သည် ပုံမှန်အားဖြင့် `px4_1` namespace တွင် controller ကို လုပ်ဆောင်ပြီး `px4_namespace` launch argument ဖြင့် ပြောင်းနိုင်သည်။ PX4 topic များသည် `/<px4_namespace>/fmu/...` အောက်တွင် ရှိပြီး joystick input သည် မျှဝေထားသော `/joy` topic ကို ဆက်သုံးသည်။ Launch file တွင် speed parameter များကို `config/params.yaml` ceiling အပြည့် (maximum controllable speed) သတ်မှတ်ထားသည် — လိုအပ်ပါက command line/launch argument ဖြင့် လျှော့ချနိုင်သော်လည်း YAML ceiling ထက် မတက်နိုင်ပါ။ ဥပမာ command line မှ node parameter များကို အောက်ပါအတိုင်း ပြောင်းနိုင်သည်။

```bash
ros2 run ct_joy ct_joy --ros-args \
  -p takeoff_altitude_m:=3.0 -p max_horizontal_speed_mps:=2.0
```

Parameter များတွင် `joy_topic`, `publish_rate_hz`, `joy_timeout_sec`, `takeoff_altitude_m`, `max_horizontal_speed_mps`, `max_position_mode_horizontal_speed_mps`, `max_vertical_speed_up_mps`, `max_vertical_speed_down_mps`, `max_yaw_rate_rps`, `altitude_trim_speed_mps`, `deadzone`, axis index များ၊ D-pad axis၊ `button_arm`, `button_disarm`, `button_takeoff`, `button_land`, `target_system`, `target_component` နှင့် `invert_*_axis` flag များ ပါဝင်သည်။ ယခင် `max_vertical_speed_mps` အစား up/down parameter နှစ်ခုကို သုံးပါ။ `target_system` ကို သတ်မှတ်မထားလျှင် (`<= 0`) node namespace ၏ နောက်ဆုံးဂဏန်း (ဥပမာ `/px4_1` → instance 1) ကိုသုံး၍ `instance + 1` အဖြစ် အလိုအလျောက် တွက်သည် — ဤတန်ဖိုးသည် ယာဉ်၏ PX4 `MAV_SYS_ID` parameter နှင့် ကိုက်ညီရမည်။ မကိုက်ညီပါက PX4 က vehicle command များကို log/ack မထုတ်ဘဲ တိတ်တဆိတ် လျစ်လျူရှုမည်ဖြစ်ကြောင်း သတိပြုပါ။

## $\color{red}{\text{Vehicle speed limits (config/params.yaml)}}$

`ct_joy` node သည် [config/params.yaml](./config/params.yaml) ကို `ament_index_cpp::get_package_share_directory`
ကနေ **C++ ထဲမှာ တိုက်ရိုက် ဖတ်ပြီး** PX4 `MPC_*` parameter တွေနဲ့ ကိုက်ညီတဲ့
vehicle speed/yaw-rate limit တွေကို enforce လုပ်ပါတယ် (`ct_follower_png` ရဲ့
YAML-direct-load policy အတိုင်း)။ `config/params.yaml` ထဲက field 8 ခုကို **launch file ကနေ (သို့)
`--ros-args -p` နဲ့ override လို့ မရပါ** — override ကြိုးစားရင် node က
immediately error log ထုတ်ပြီး exit ဖြစ်မည် — `config/params.yaml` ကို
တိုက်ရိုက် edit ဖို့ပဲ လိုအပ်ပါတယ်။ ထို YAML ထဲမပါတဲ့ node parameter တွေကိုတော့
override လုပ်နိုင်ပါတယ်။

| Parameter               | Unit  | Used for                                                              |
|--------------------------|-------|------------------------------------------------------------------------|
| `horizontal_speed`       | m/s   | PX4 `MPC_XY_VEL_MAX` နှင့် ကိုက်ညီသော `max_horizontal_speed_mps` ceiling။ |
| `horizontal_accel_limit_mps2` | m/s² | XY joystick velocity သို့ ပြောင်းရာတွင် အသုံးပြုသော acceleration ceiling။ |
| `d_gain`                 | m/s   | Shared speed setting — `ct_joy` တွင် validate လုပ်ရုံသာဖြစ်ပြီး control တွင် မသုံးပါ။ |
| `position_mode_horizontal_speed` | m/s | PX4 `MPC_VEL_MANUAL` နှင့် ကိုက်ညီသော `max_position_mode_horizontal_speed_mps` ceiling။ |
| `z_vel_max_speed_up`     | m/s   | (MPC_Z_VEL_MAX_UP) `max_vertical_speed_up_mps` ceiling။ |
| `z_vel_max_speed_down`   | m/s   | (MPC_Z_VEL_MAX_DN) `max_vertical_speed_down_mps` ceiling။ |
| `mpc_yawrate_auto_max`   | deg/s | (MPC_YAWRAUTO_MAX) Auto/Offboard mode yaw rate — YAML validate လုပ်ရုံပဲ ဖြစ်ပြီး ဒီ package ထဲမှာ မသုံးပါ (ct_searching_algorithms ရဲ့ autonomous search အတွက်)။ |
| `mpc_man_y_max`          | deg/s | (MPC_MAN_Y_MAX) Manual mode yaw rate — joystick pilot ရဲ့ `max_yaw_rate_rps` parameter ceiling။ |

YAML field များကို စတင်ချိန်တွင် type နှင့် value စစ်ဆေးသည်။ လိုအပ်သော field မရှိခြင်း၊
type မှားခြင်း၊ မသိသော field ပါခြင်းတို့ရှိပါက node သည် error ထုတ်ပြီး မစတင်ပါ။
Launch speed parameter ငါးခုကို သက်ဆိုင်ရာ YAML ceiling နှင့် `min` လုပ်ပြီး
parameter server တွင် ပြန်သိမ်းသည်။ XY joystick command တွင် horizontal limit
နှစ်ခုအနက် အငယ်ဆုံးကို vector magnitude ဖြင့် ကန့်သတ်ပြီး YAML ထဲရှိ
`horizontal_accel_limit_mps2` အတိုင်း smooth ramp လုပ်သည်။ Joystick timeout ဖြစ်လျှင်လည်း
horizontal velocity သည် သုညသို့ ramp ပြန်ဆင်းသည်။ Vertical stick နှင့်
D-pad rate ကိုပေါင်းပြီး up/down limit ဖြင့် ထပ်ကန့်သတ်သည်။ ဤ limit များသည်
joystick setpoint များအတွက်ဖြစ်ပြီး takeoff altitude setpoint သို့မဟုတ်
လက်တွေ့လေယာဉ်အမြန်နှုန်းကို တိုက်ရိုက် အာမမခံပါ။

## $\color{red}{\text{PX4 မှတ်ချက်များ}}$

Node သည် `OffboardControlMode` နှင့် `TrajectorySetpoint` ကို 20 Hz ဖြင့် ဆက်တိုက်ထုတ်လွှင့်သည်။ ခလုတ်တောင်းဆိုမှုတစ်ခုသည် PX4 ၏ Offboard mode နှင့် arm command များ မပို့မီ setpoint ကို အနည်းဆုံး တစ်စက္ကန့်ကြာ ထုတ်လွှင့်ထားရန် စောင့်သည်။ Offboard mode အသုံးပြုရာတွင် ROS 2/DDS ချိတ်ဆက်မှု ကျန်းမာစွာရှိနေရမည်။ Hardware တွင် မသုံးမီ PX4 failsafe parameter များကို သတ်မှတ်ပြီး SITL တွင် အပြုအမူကို စစ်ဆေးပါ။
