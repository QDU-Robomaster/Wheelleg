
#pragma once
// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 轮腿底盘控制模块：四个达妙关节电机驱动左右五连杆腿，两个大疆轮毂电机驱动左右轮 / Wheel-leg chassis control Module with four DM hip motors driving the two five-bar legs and two DJI hub motors driving the wheels
depends:
- id: QDU-Robomaster/LegVmc
  ref: afc9bf959d9846ec75f2be8cdadc5e67c1a8cc8a
- id: QDU-Robomaster/DMMotor
  ref: same-or-dev
- id: QDU-Robomaster/RMMotor
  ref: same-or-dev
- id: QDU-Robomaster/CMD
  ref: same-or-dev
- id: QDU-Robomaster/AtomImuCan
  ref: same-or-dev
- id: QDU-Robomaster/Referee
  ref: same-or-dev
- id: QDU-Robomaster/SuperPower
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>

#include "AtomImuCan.hpp"
#include "CMD.hpp"
#include "DMMotor.hpp"
#include "LegVmc.hpp"
#include "RMMotor.hpp"
#include "Referee.hpp"
#include "SuperPower.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "libxr_type.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "semaphore.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#define GRAVITY 9.79f
#define UI_LAYER_CHASSIS 1
/**
 * @brief 轮腿底盘控制模块。
 *        Wheel-leg chassis control Module.
 *
 * @details 四个达妙关节电机驱动左右五连杆腿，两个 RoboMaster 轮毂电机驱动左右轮；
 *          控制线程每 2 ms 读取订阅的 Topic、更新反馈、计算输出并控制电机。
 *          Four DM hip motors drive the two five-bar legs and two RoboMaster hub motors
 *          drive the wheels; the control thread reads the subscribed Topics, updates the
 *          feedback, computes the outputs and drives the motors every 2 ms.
 */
class Wheelleg
{
 public:
  float leglength_pid_out_left_ = 0.0f;  // Raw left leg-length PID output, for Ozone.
  float leglength_pid_out_right_ = 0.0f;  // Raw right leg-length PID output, for Ozone.

  /**
   * @brief 模式切换事件，通过 `GetEvent()` 的事件对象激活。
   *        Mode switch events, activated on the event object of `GetEvent()`.
   */
  enum class WheellegEvent : uint8_t
  {
    SET_MODE_RELAX,  ///< 切换到 RELAX Switch to RELAX
    SET_MODE_STAND,  ///< 切换到 STAND Switch to STAND
    SET_MODE_ROTOR,  ///< 切换到 ROTOR Switch to ROTOR
    SET_MODE_RESET,  ///< 切换到 RESET Switch to RESET
    SET_MODE_JUMP,   ///< 切换到 JUMP Switch to JUMP
  };

  /**
   * @brief 运行模式。
   *        Run modes.
   */
  typedef enum : uint8_t
  {
    RELAX,  ///< 轮电机放松，关节电机失能 Wheel motors relaxed, hip motors disabled
    STAND,  ///< 站立平衡 Standing balance
    ROTOR,  ///< 小陀螺 Spinning
    RESET,  ///< 收腿复位 Retract and reset the legs
    JUMP,   ///< 跳跃 Jump
    STAIR   ///< 上台阶 Stair climbing
  } Mode;

  /**
   * @brief 模式进入时对外激活的事件 ID。
   *        Event IDs activated on mode entry.
   */
  enum Wheellegmode : uint32_t
  {
    NOW_MODE_RESET = 0x12212508,  ///< 进入 RESET 时激活 Activated on RESET entry
    NOW_MODE_MOVE = 0x12212509,   ///< 进入 STAND/ROTOR 时激活 Activated on STAND/ROTOR
  };

  /**
   * @brief 三维向量。
   *        Three-dimensional vector.
   */
  struct Vector3
  {
    float x = 0.0f;  ///< x 分量 x component
    float y = 0.0f;  ///< y 分量 y component
    float z = 0.0f;  ///< z 分量 z component
  };

  /**
   * @brief 欧拉角。
   *        Euler angles.
   */
  struct Euler
  {
    float pit = 0.0f;  ///< pitch，单位 rad Pitch in rad
    float rol = 0.0f;  ///< roll，单位 rad Roll in rad
    float yaw = 0.0f;  ///< yaw，单位 rad Yaw in rad
  };

  /**
   * @brief 机体参数。
   *        Body parameters.
   */
  struct WheellegParam
  {
    std::array<LibXR::CycleValue<float>, 4> mech_zero;  ///< 关节电机零点偏置，单位 rad
    ///< Zero offsets of the four hip motors in rad
    std::array<float, 2> static_l0;  ///< 左右腿基础腿长，单位 m
    ///< Base leg length of the left and right legs in m
    std::array<float, 2> static_f0;  ///< 左右腿基础推力，单位 N
    ///< Base thrust of the left and right legs in N
    float stretch_delta_l0;  ///< 拨轮 STRE/CH 后增加的腿长，单位 m
    ///< Extra leg length applied when the RC wheel sits at the STRE/CH end, in m
    float body_mass;  ///< 机体总质量（含腿、轮），单位 kg，用于重力补偿/支撑力
    ///< Total robot mass (body + legs + wheels) in kg, used for gravity
    ///< compensation / support force
    float yaw_rate_scale;  ///< yaw 角速度反馈增益缩放系数，1.0 表示用 K 矩阵原值
    ///< Scale applied to the yaw-rate feedback gain (k[3]/k[13]/k[23]/k[33]);
    ///< 1.0 keeps the K-matrix value, 0.5 halves the yaw damping feedback
    float yaw_angle_scale;  ///< yaw 角反馈增益缩放系数，1.0 表示用 K 矩阵原值
    ///< Scale applied to the yaw-angle feedback gain (k[2]/k[12]/k[22]/k[32]);
    ///< the new K matrix makes it ~60x the 10/14 value, which self-excites the
    ///< yaw loop at 9-16 Hz; lowering it keeps the yaw-rate damping untouched
    float dtheta_scale;  ///< 腿角速度反馈增益缩放系数，1.0 表示用 K 矩阵原值
    ///< Scale applied to the K-matrix gains on d_theta (k[5], k[7], k[15], k[17],
    ///< k[25], k[27], k[35], k[37]); 1.0 keeps the K-matrix value
    float theta_scale;  ///< 腿角反馈增益缩放系数，1.0 表示用 K 矩阵原值
    ///< Scale applied to the K-matrix gains on theta (k[4], k[6], k[14], k[16],
    ///< k[24], k[26], k[34], k[36]); 1.0 keeps the K-matrix value. The new K makes
    ///< the theta stiffness ~5x the 10/14 value, which shows up as a slow fore-aft
    ///< sway; lowering it softens the balance loop
    float wheel_radius;  ///< 轮半径，单位 m
    ///< Wheel radius in m
    float max_speed;  ///< 最大速度，单位 m/s
    ///< Maximum speed in m/s
    float s_k_offset;  ///< xhat 的零点读数，单位 m
    ///< Zero-position reading of xhat in m
    float k_poly_coefficient[40][6];  ///< LQR 增益矩阵 40 个元素的拟合系数
    ///< Fitting coefficients of the 40 elements of the LQR gain matrix
  };

  /**
   * @brief 构造参数。
   *        Construction parameters.
   */
  struct Param
  {
    uint32_t task_stack_depth;  ///< 控制线程栈深
    ///< Control thread stack depth
    LegVmc::Param vmc_left_param;  ///< 左腿连杆参数
    ///< Link parameters of the left leg
    LegVmc::Param vmc_right_param;  ///< 右腿连杆参数
    ///< Link parameters of the right leg
    LibXR::PID<float>::Param pid_leglength_left_param;  ///< 左腿长 PID
    ///< Left leg-length PID
    LibXR::PID<float>::Param pid_leglength_right_param;  ///< 右腿长 PID
    ///< Right leg-length PID
    LibXR::PID<float>::Param pid_theta_left_param;  ///< 左腿摆角 PID
    ///< Left leg swing-angle PID
    LibXR::PID<float>::Param pid_theta_right_param;  ///< 右腿摆角 PID
    ///< Right leg swing-angle PID
    LibXR::PID<float>::Param pid_roll_param;  ///< roll 轴 PID
    ///< Roll axis PID
    DMMotor::Param hip_leftfront_param;  ///< 左前关节电机参数
    ///< Left-front hip motor parameters
    DMMotor::Param hip_leftback_param;  ///< 左后关节电机参数
    ///< Left-back hip motor parameters
    DMMotor::Param hip_rightfront_param;  ///< 右前关节电机参数
    ///< Right-front hip motor parameters
    DMMotor::Param hip_rightback_param;  ///< 右后关节电机参数
    ///< Right-back hip motor parameters
    WheellegParam robot_param;  ///< 机体参数
    ///< Body parameters
    const char* chassis_cmd_topic_name;  ///< 订阅的底盘控制命令 Topic 名称
    ///< Name of the subscribed chassis command Topic
  };

  /**
   * @brief 构造 Wheelleg：创建四个关节电机与左右腿解算对象，注册事件回调，启动控制线程与
   *        UI 定时任务。
   *        Construct Wheelleg: create the four hip motors and the left and right leg
   *        solvers, register the event callbacks, and start the control thread and the UI
   *        timer task.
   *
   * @param cmd CMD 实例，提供失控事件。
   *            CMD instance providing the lost-control event.
   * @param referee Referee 实例，用于绘制 UI。
   *                Referee instance used to draw the UI.
   * @param superpower SuperPower 实例，提供电容能量。
   *                   SuperPower instance providing the capacitor energy.
   * @param hip_leftfront_can 左前关节电机所在的 CAN 总线。
   *                          CAN bus of the left-front hip motor.
   * @param hip_leftback_can 左后关节电机所在的 CAN 总线。
   *                         CAN bus of the left-back hip motor.
   * @param hip_rightfront_can 右前关节电机所在的 CAN 总线。
   *                           CAN bus of the right-front hip motor.
   * @param hip_rightback_can 右后关节电机所在的 CAN 总线。
   *                          CAN bus of the right-back hip motor.
   * @param wheel_left 左轮电机。
   *                   Left wheel motor.
   * @param wheel_right 右轮电机。
   *                    Right wheel motor.
   * @param tof_can ToF 测距模块所在的 CAN 总线（标准帧 0x600，DLC 6）。
   *                CAN bus of the ToF rangefinder (standard frame 0x600, DLC 6).
   * @param param 构造参数。
   *              Construction parameters.
   */
  Wheelleg(CMD& cmd, Referee& referee, SuperPower& superpower,
           LibXR::CAN& hip_leftfront_can, LibXR::CAN& hip_leftback_can,
           LibXR::CAN& hip_rightfront_can, LibXR::CAN& hip_rightback_can,
           RMMotor& wheel_left, RMMotor& wheel_right, LibXR::CAN& tof_can,
           const Param& param =
               {.task_stack_depth = 4096,
                .vmc_left_param = {.leg_4 = 0.21f,
                                   .leg_1 = 0.21f,
                                   .leg_3 = 0.25f,
                                   .leg_2 = 0.25f,
                                   .hip_length = 0.0f},
                .vmc_right_param = {.leg_4 = 0.21f,
                                    .leg_1 = 0.21f,
                                    .leg_3 = 0.25f,
                                    .leg_2 = 0.25f,
                                    .hip_length = 0.0f},
                .pid_leglength_left_param = {.k = 1.0f,
                                             .p = 900.0f,
                                             .i = 0.0f,
                                             .d = 50.0f,
                                             .i_limit = 50.0f,
                                             .out_limit = 300.0f,
                                             .cycle = false},
                .pid_leglength_right_param = {.k = 1.0f,
                                              .p = 900.0f,
                                              .i = 0.0f,
                                              .d = 50.0f,
                                              .i_limit = 50.0f,
                                              .out_limit = 300.0f,
                                              .cycle = false},
                .pid_theta_left_param = {.k = 1.0f,
                                         .p = 15.0f,
                                         .i = 0.0f,
                                         .d = 0.0f,
                                         .i_limit = 0.0f,
                                         .out_limit = 5.0f,
                                         .cycle = false},
                .pid_theta_right_param = {.k = 1.0f,
                                          .p = 15.0f,
                                          .i = 0.0f,
                                          .d = 0.0f,
                                          .i_limit = 0.0f,
                                          .out_limit = 5.0f,
                                          .cycle = false},
                .pid_roll_param = {.k = 1200.0f,
                                   .p = 1.0f,
                                   .i = 0.1f,
                                   .d = 0.6f,
                                   .i_limit = 0.0f,
                                   .out_limit = 100.0f,
                                   .cycle = true},
                .hip_leftfront_param = {.model = DMMotor::Model::MOTOR_DM8009,
                                        .reverse = true,
                                        .can_id = 1},
                .hip_leftback_param = {.model = DMMotor::Model::MOTOR_DM8009,
                                       .reverse = true,
                                       .can_id = 2},
                .hip_rightfront_param = {.model = DMMotor::Model::MOTOR_DM8009,
                                         .reverse = true,
                                         .can_id = 4},
                .hip_rightback_param = {.model = DMMotor::Model::MOTOR_DM8009,
                                        .reverse = true,
                                        .can_id = 3},
                .robot_param =
                    {.mech_zero = {0.715420723f, -1.66995752f, -0.415906906f, 0.0f},
                     .static_l0 = {0.15f, 0.15f},
                     .static_f0 = {115.0f, 115.0f},
                     .stretch_delta_l0 = 0.08f,
                     .body_mass = 20.0f,
                     .yaw_rate_scale = 1.0f,
                     .yaw_angle_scale = 1.0f,
                     .dtheta_scale = 1.0f,
                     .theta_scale = 1.0f,
                     .wheel_radius = 0.06f,
                     .max_speed = 2.8f,
                     .s_k_offset = 0.0f,
                     .k_poly_coefficient =
                         {{-2.4926f, -0.0085557f, -1.4237f, 3.7989f, -1.0144f, -0.45636f},
                          {-4.6042f, -0.102f, -2.2408f, 6.1744f, -2.2534f, -2.0711f},
                          {-2.8566f, -5.9061f, 2.4219f, 6.7974f, -2.3655f, -0.20335f},
                          {-0.64595f, -1.7651f, 0.94845f, 2.0205f, -0.64978f, -0.34658f},
                          {-5.448f, -43.896f, 10.787f, 41.689f, 12.233f, -10.496f},
                          {-0.64886f, -3.8569f, 0.6421f, -0.093447f, -0.9605f, -0.7316f},
                          {-3.9692f, 19.076f, -41.709f, -21.817f, 13.501f, 12.258f},
                          {-0.27776f, 0.8594f, -4.2875f, -0.6321f, 1.4201f, -3.2795f},
                          {-3.0172f, 8.7533f, 2.546f, -9.207f, -7.7938f, 1.7617f},
                          {-1.0966f, 3.277f, 0.85392f, -3.5286f, -2.8362f, 0.82452f},
                          {-2.4926f, -1.4237f, -0.0085557f, -0.45636f, -1.0144f, 3.7989f},
                          {-4.6042f, -2.2408f, -0.102f, -2.0711f, -2.2534f, 6.1744f},
                          {2.8566f, -2.4219f, 5.9061f, 0.20335f, 2.3655f, -6.7974f},
                          {0.64595f, -0.94845f, 1.7651f, 0.34658f, 0.64978f, -2.0205f},
                          {-3.9692f, -41.709f, 19.076f, 12.258f, 13.501f, -21.817f},
                          {-0.27776f, -4.2875f, 0.8594f, -3.2795f, 1.4201f, -0.6321f},
                          {-5.448f, 10.787f, -43.896f, -10.496f, 12.233f, 41.689f},
                          {-0.64886f, 0.6421f, -3.8569f, -0.7316f, -0.9605f, -0.093447f},
                          {-3.0172f, 2.546f, 8.7533f, 1.7617f, -7.7938f, -9.207f},
                          {-1.0966f, 0.85392f, 3.277f, 0.82452f, -2.8362f, -3.5286f},
                          {3.8207f, 13.933f, -28.338f, -33.981f, 15.526f, 37.126f},
                          {6.8208f, 24.75f, -50.247f, -59.267f, 27.54f, 65.109f},
                          {-6.4027f, 9.014f, 4.0619f, -9.9542f, 30.275f, -6.3869f},
                          {-1.5633f, 2.5677f, 0.87157f, -2.7875f, 7.9043f, -1.0069f},
                          {10.631f, 73.518f, -15.946f, -93.499f, 109.25f, 20.843f},
                          {1.8344f, 2.6874f, -3.3599f, 3.6775f, 0.81105f, 6.3348f},
                          {1.1533f, -15.818f, -62.482f, 11.797f, -89.649f, 54.039f},
                          {-0.39484f, 0.79831f, -1.0451f, -4.6228f, -0.42961f, -5.669f},
                          {-14.198f, -18.013f, 6.6946f, 18.333f, 5.8638f, -5.7598f},
                          {-5.6903f, -7.0214f, 2.9398f, 7.4797f, 1.9812f, -2.8077f},
                          {3.8207f, -28.338f, 13.933f, 37.126f, 15.526f, -33.981f},
                          {6.8208f, -50.247f, 24.75f, 65.109f, 27.54f, -59.267f},
                          {6.4027f, -4.0619f, -9.014f, 6.3869f, -30.275f, 9.9542f},
                          {1.5633f, -0.87157f, -2.5677f, 1.0069f, -7.9043f, 2.7875f},
                          {1.1533f, -62.482f, -15.818f, 54.039f, -89.649f, 11.797f},
                          {-0.39484f, -1.0451f, 0.79831f, -5.669f, -0.42961f, -4.6228f},
                          {10.631f, -15.946f, 73.518f, 20.843f, 109.25f, -93.499f},
                          {1.8344f, -3.3599f, 2.6874f, 6.3348f, 0.81105f, 3.6775f},
                          {-14.198f, 6.6946f, -18.013f, -5.7598f, 5.8638f, 18.333f},
                          {-5.6903f, 2.9398f, -7.0214f, -2.8077f, 1.9812f, 7.4797f}}},
                .chassis_cmd_topic_name = "chassis_cmd"})
      : param_(param.robot_param),
        vmc_left_(new LegVmc(param.vmc_left_param)),
        vmc_right_(new LegVmc(param.vmc_right_param)),
        leglength_pid_left_(param.pid_leglength_left_param),
        leglength_pid_right_(param.pid_leglength_right_param),
        theta_pid_left_(param.pid_theta_left_param),
        theta_pid_right_(param.pid_theta_right_param),
        roll_pid_(param.pid_roll_param),
        cmd_(&cmd),
        referee_(&referee),
        superpower_(&superpower)
  {
    chassis_cmd_topic_name_ = param.chassis_cmd_topic_name;
    this->hip_motor_.at(0) = new DMMotor(hip_leftfront_can, param.hip_leftfront_param);
    this->hip_motor_.at(1) = new DMMotor(hip_leftback_can, param.hip_leftback_param);
    this->hip_motor_.at(2) = new DMMotor(hip_rightfront_can, param.hip_rightfront_param);
    this->hip_motor_.at(3) = new DMMotor(hip_rightback_can, param.hip_rightback_param);

    this->wheel_motor_.at(0) = &wheel_left;
    this->wheel_motor_.at(1) = &wheel_right;

    // ToF 测距模块 CAN 总线注册回调
    tof_can_ = &tof_can;
    tof_rx_cb_ = LibXR::CAN::Callback::Create(OnTofRxStatic, this);
    tof_can_->Register(tof_rx_cb_, LibXR::CAN::Type::STANDARD,
                       LibXR::CAN::FilterMode::ID_RANGE, TOF_CAN_ID, TOF_CAN_ID);

    for (int i = 0; i < 4; i++)
    {
      dmmotor_cmd_[i].mode = Motor::ControlMode::MODE_MIT;
      dmmotor_cmd_[i].reduction_ratio = 1.0f;
    }

    for (int i = 0; i < 2; i++)
    {
      rmmotor_cmd_[i].mode = Motor::ControlMode::MODE_TORQUE;
      rmmotor_cmd_[i].reduction_ratio = 15.765f;
    }

    /*lostcontrol回调*/
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Wheelleg* wheelleg, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          wheelleg->SetMode(RELAX);
        },
        this);
    cmd_->GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);

    /*模式切换事件回调*/
    auto event_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Wheelleg* wheelleg, uint32_t event_id)
        {
          UNUSED(in_isr);
          wheelleg->EventHandler(event_id);
        },
        this);

    event_handler_.Register(static_cast<uint32_t>(WheellegEvent::SET_MODE_RELAX),
                            event_callback);
    event_handler_.Register(static_cast<uint32_t>(WheellegEvent::SET_MODE_STAND),
                            event_callback);
    event_handler_.Register(static_cast<uint32_t>(WheellegEvent::SET_MODE_ROTOR),
                            event_callback);
    event_handler_.Register(static_cast<uint32_t>(WheellegEvent::SET_MODE_RESET),
                            event_callback);
    /* 注册跳跃模式切换事件。 */
    event_handler_.Register(static_cast<uint32_t>(WheellegEvent::SET_MODE_JUMP),
                            event_callback);
    thread_.Create(this, ThreadFunc, "WheellegThread", param.task_stack_depth,
                   LibXR::Thread::Priority::MEDIUM);

    void (*InitUi)(Wheelleg*) = [](Wheelleg* wheelleg) { wheelleg->InitUi(); };
    auto InitUi_ = LibXR::Timer::CreateTask(InitUi, this, 52);
    LibXR::Timer::Add(InitUi_);
    LibXR::Timer::Start(InitUi_);
  }

  /**
   * @brief 控制线程函数：每 2 ms 读取订阅的 Topic，更新反馈、计算并输出。
   *        Control thread function: every 2 ms read the subscribed Topics, update the
   *        feedback, compute and output.
   *
   * @param wheelleg Wheelleg 实例。
   *                 Wheelleg instance.
   */
  static void ThreadFunc(Wheelleg* wheelleg)
  {
    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> cmd_sub(
        wheelleg->chassis_cmd_topic_name_);
    LibXR::Topic::ASyncSubscriber<AtomImuCan::Euler> eulr_sub("atomimu_eulr");
    LibXR::Topic::ASyncSubscriber<AtomImuCan::Vector3> gyro_sub("atomimu_gyro");
    LibXR::Topic::ASyncSubscriber<AtomImuCan::Vector3> accl_sub("atomimu_absaccl");
    LibXR::Topic::ASyncSubscriber<float> yaw_sub("yawmotor_angle");

    cmd_sub.StartWaiting();
    eulr_sub.StartWaiting();
    gyro_sub.StartWaiting();
    accl_sub.StartWaiting();
    yaw_sub.StartWaiting();

    while (true)
    {
      auto last_time = LibXR::Timebase::GetMilliseconds();
      if (cmd_sub.Available())
      {
        wheelleg->chassis_cmd_ = cmd_sub.GetData();
        cmd_sub.StartWaiting();
      }
      if (eulr_sub.Available())
      {
        const auto& eulr = eulr_sub.GetData();
        /* 读取 Euler 时做零偏校正：
         * LQR 使用的 pitch 反馈是 -eulr_.pit，因此原始 pitch 加 0.013 等价于
         * 从 LQR 的 pitch 反馈中减去 0.013；roll 反馈直接使用，原始偏置为
         * -0.015，故读取时减去它。 */
        constexpr float PITCH_READ_OFFSET = 0.013f;
        constexpr float ROLL_READ_OFFSET = -0.015f;
        wheelleg->eulr_ = {eulr.pit + PITCH_READ_OFFSET,
                          eulr.rol - ROLL_READ_OFFSET, eulr.yaw};
        eulr_sub.StartWaiting();
      }
      if (gyro_sub.Available())
      {
        const auto& gyro = gyro_sub.GetData();
        wheelleg->gyro_ = {gyro.y, gyro.x, gyro.z};
        gyro_sub.StartWaiting();
      }
      if (accl_sub.Available())
      {
        const auto& accl = accl_sub.GetData();
        wheelleg->accl_ = {accl.x, accl.y, accl.z};
        accl_sub.StartWaiting();
      }
      if (yaw_sub.Available())
      {
        wheelleg->body_argum_.yaw_ = yaw_sub.GetData();
        yaw_sub.StartWaiting();
      }

      wheelleg->mutex_.Lock();
      wheelleg->UpdateFeedback();
      wheelleg->Calculate();
      wheelleg->mutex_.Unlock();
      wheelleg->Control();
      LibXR::Thread::SleepUntil(last_time, 2);
    }
  }

  /**
   * @brief 更新时间、电机反馈、腿长与摆角、机体速度和支持力等状态量。
   *        Update the time, the motor feedback, the leg lengths and swing angles, the
   *        body speed and the support forces.
   */
  void UpdateFeedback()
  {
    /*时间update*/
    now_ = LibXR::Timebase::GetMicroseconds();
    dt_ = static_cast<float>(now_ - last_wakeup_) / 1000000.0f;
    last_wakeup_ = now_;
    this->num++;
    /*电机update*/
    this->hip_motor_[0]->Update();
    this->hip_motor_[1]->Update();
    this->hip_motor_[2]->Update();
    this->hip_motor_[3]->Update();

    bool left_online = this->wheel_motor_[0]->Update() == LibXR::ErrorCode::OK;
    bool right_online = this->wheel_motor_[1]->Update() == LibXR::ErrorCode::OK;

    bool wheel_online_now = left_online and right_online;
    if (!wheel_online_now)
    {
      wheel_online_start_time_ = 0;
      body_argum_.c620_ready_flag_ = false;
    }
    else
    {
      if (wheel_online_start_time_ == 0)
      {
        wheel_online_start_time_ = now_;
      }
      body_argum_.c620_ready_flag_ = (now_ - wheel_online_start_time_ >= 2500000ULL);
    }

    /* 虚拟腿角度计算 */
    /* 左腿前关节角度 */
    leg_argum_[0].phi4_ =
        RangeAnglePI(hip_motor_[0]->GetFeedback().abs_angle - param_.mech_zero[0]);
    leg_argum_[0].omega4_ = hip_motor_[0]->GetFeedback().omega;

    /* 左腿后关节角度 */
    leg_argum_[0].phi1_ =
        RangeAnglePI(hip_motor_[1]->GetFeedback().abs_angle - param_.mech_zero[1]);
    leg_argum_[0].omega1_ = hip_motor_[1]->GetFeedback().omega;

    tor1_ = hip_motor_[0]->GetFeedback().torque;
    tor2_ = hip_motor_[1]->GetFeedback().torque;
    error_[0] = hip_motor_[0]->GetFeedback().state;
    error_[1] = hip_motor_[1]->GetFeedback().state;

    /* 右腿前关节角度 */
    leg_argum_[1].phi4_ =
        RangeAnglePI(-(hip_motor_[2]->GetFeedback().abs_angle - param_.mech_zero[2]));
    leg_argum_[1].omega4_ = -hip_motor_[2]->GetFeedback().omega;

    /* 右腿后关节角度 */
    leg_argum_[1].phi1_ =
        RangeAnglePI(-(hip_motor_[3]->GetFeedback().abs_angle - param_.mech_zero[3]));
    leg_argum_[1].omega1_ = -hip_motor_[3]->GetFeedback().omega;

  /* 机体pitch计算；零偏已在读取 Euler 时校正。 */
  const float pitch_before_zero = -RangeAnglePI(eulr_.pit);
  body_argum_.pitch_before_zero = pitch_before_zero;
  body_argum_.pit_ = pitch_before_zero;
    body_argum_.gyro_ = -gyro_.x;
    body_argum_.yaw_ = RangeAnglePI(body_argum_.yaw_);

    /* 恢复 AtomIMU 时，VMC 使用原俯仰坐标。 */
    /* 注意极性 */
    auto result0 = vmc_left_->VMCsolve(
        -leg_argum_[0].phi1_, -leg_argum_[0].phi4_, -body_argum_.pit_, body_argum_.gyro_,
        -leg_argum_[0].omega1_, -leg_argum_[0].omega4_, dt_);
    leg_argum_[0].l0 = std::get<0>(result0);
    leg_argum_[0].d_l0 = std::get<1>(result0);
    leg_argum_[0].theta_before_zero = RangeAnglePI(-std::get<2>(result0));
    leg_argum_[0].theta = leg_argum_[0].theta_before_zero;
    leg_argum_[0].d_theta = -std::get<3>(result0);

    auto result1 = vmc_right_->VMCsolve(
        -leg_argum_[1].phi1_, -leg_argum_[1].phi4_, -body_argum_.pit_,
        body_argum_.gyro_, -leg_argum_[1].omega1_, -leg_argum_[1].omega4_, dt_);
    leg_argum_[1].l0 = std::get<0>(result1);
    leg_argum_[1].d_l0 = std::get<1>(result1);
    leg_argum_[1].theta_before_zero = RangeAnglePI(-std::get<2>(result1));
    leg_argum_[1].theta = leg_argum_[1].theta_before_zero;
    leg_argum_[1].d_theta = -std::get<3>(result1);

    /*弹簧推力计算*/
    leg_argum_[0].spring_force = vmc_left_->GetSpringForce();
    leg_argum_[1].spring_force = vmc_right_->GetSpringForce();

    /* 位移与速度计算 */
    /* 轮子转速近似于编码器速度 由此推测机体速度 */

    /* 腿摆动引起的前后速度 */
    const float LEFT_LEG_X_DOT =
        leg_argum_[0].l0 * leg_argum_[0].d_theta *
            cosf(leg_argum_[0].theta_before_zero) +
        leg_argum_[0].d_l0 * sinf(leg_argum_[0].theta_before_zero);
    const float RIGHT_LEG_X_DOT =
        leg_argum_[1].l0 * leg_argum_[1].d_theta *
            cosf(leg_argum_[1].theta_before_zero) +
        leg_argum_[1].d_l0 * sinf(leg_argum_[1].theta_before_zero);
    /*注意减速比 两者均向前+*/
    /* 左侧轮 */
    leg_argum_[0].single_x_dot =
        -wheel_motor_[0]->GetFeedback().omega / 15.765f * param_.wheel_radius;
    /* 右侧轮 */
    leg_argum_[1].single_x_dot =
        wheel_motor_[1]->GetFeedback().omega / 15.765f * param_.wheel_radius;
    const float WHEEL_SPEED =
        (leg_argum_[0].single_x_dot + leg_argum_[1].single_x_dot) / 2.0f;
    body_argum_.x_dot = WHEEL_SPEED - 3.14e-07f;
    /* AtomIMU 实测安装：+x 朝后、+y 朝右、+z 朝上；车体前进加速度为 -x。 */
    const float forward_acc = -accl_.x * GRAVITY;

    /* 用当前底盘的 435 mm 轮距推算偏航角速度 */
    body_argum_.wz = ((leg_argum_[1].single_x_dot + RIGHT_LEG_X_DOT) -
                      (leg_argum_[0].single_x_dot + LEFT_LEG_X_DOT)) /
                     0.435f;

    const bool INTEGRATE_POSITION = current_mode_ == STAND or current_mode_ == JUMP;
    /* 保留上电首秒直接使用轮速的原行为。 */
    if (now_ <= 1000000)
    {
      body_argum_.x_dot_hat = WHEEL_SPEED;
      body_argum_.xhat += body_argum_.x_dot_hat * dt_;
    }
    else if (INTEGRATE_POSITION or current_mode_ == ROTOR)
    {
      const float LEG_X_DOT = (LEFT_LEG_X_DOT + RIGHT_LEG_X_DOT) / 2.0f;
      body_argum_.x_dot_hat =
          AdaptFilter(body_argum_.wz, gyro_.z, body_argum_.x_dot + LEG_X_DOT,
                      forward_acc + fabsf(gyro_.z) * fabsf(gyro_.z) * 0.25f, dt_) -
          LEG_X_DOT;
      if (INTEGRATE_POSITION)
      {
        body_argum_.xhat += body_argum_.x_dot_hat * dt_;
      }
    }

    /* 用偏航角速度和去重力后的前向加速度预测左右轮速度。 */
    leg_argum_[0].x_dot_pred =
        body_argum_.x_dot_hat - this->gyro_.z * 0.2175f + forward_acc * dt_;
    leg_argum_[1].x_dot_pred =
        body_argum_.x_dot_hat + this->gyro_.z * 0.2175f + forward_acc * dt_;

    /* 功率限制已注释：不再用 limit_power / 超级电容能量限制底盘速度。
     * 速度只由腿长曲线和 max_speed 决定。恢复时删掉 #if 0 与 #endif。 */
#if 0
    body_argum_.limit_power = 50;
    if (body_argum_.limit_power == 0 or body_argum_.limit_power >= 500)
    {
      body_argum_.limit_power = 50;
    }
#endif

    /* 速度限制 设腿长最长时速度约1m/s 腿长0.15时最大速度约2.6
     * 由交龙第一视角得出(根据自家超电)*/

    body_argum_.expspeed =
        std::clamp(0.5f / (leg_argum_[0].l0 + leg_argum_[1].l0 + 0.2f) + 1.45f, 0.5f,
                   param_.max_speed);

    /* 超级电容能量只保留给遥测/UI 显示，不再参与限速。 */
    body_argum_.cap_energy = GetCapEnergy();

    /* 功率限制已注释：不再按能量插值压低速度上限。
     * 恢复时删掉 #if 0 与 #endif。*/
#if 0
    // 根据能量线性插值调整速度
    float min_speed = 0.14f * sqrtf(body_argum_.limit_power);
    float max_speed_limit = param_.max_speed;

    if (body_argum_.cap_energy <= 0.3f)
    {
      body_argum_.expspeed = std::min(body_argum_.expspeed, min_speed);
    }
    else if (body_argum_.cap_energy < 0.5f)
    {
      // 能量在 0.3 到 0.5 之间时调整速度上限
      float energy_ratio = (body_argum_.cap_energy - 0.5f) / 0.2f;
      float speed_limit = min_speed + (max_speed_limit - min_speed) * energy_ratio;
      body_argum_.expspeed = std::min(body_argum_.expspeed, speed_limit);
    }
#endif

    /* BOOST 不再受电容能量门控（原本要求 cap_energy > 0.4 才 +15%）。 */
    if (chassis_cmd_.self_define == CMD::ChasStat::BOOST)
    {
      body_argum_.expspeed *= 1.15f;
    }

    float gravity_ff = 0.5f * param_.body_mass * GRAVITY;
    float L0_feedforward_left =
        gravity_ff + 90.0f * (leg_argum_[0].l0 - param_.static_l0[0]);
    float L0_feedforward_right =
        gravity_ff + 90.0f * (leg_argum_[1].l0 - param_.static_l0[1]);
    /* 非线性控制率防止撞限位检测成离地 */
    if (!body_argum_.stair_ready_flag)
    {
      float max_leg_length = 0.34f;
      float leg_length_threshold = 0.1f;
      if (fabsf(leg_argum_[0].l0 - max_leg_length) < 0.005f and
          (current_mode_ == STAND or current_mode_ == ROTOR))
      {
        float damping_factor =
            fabsf(max_leg_length - leg_argum_[0].l0) / leg_length_threshold;
        L0_feedforward_left *= damping_factor * damping_factor;
      }
      if (fabsf(leg_argum_[1].l0 - max_leg_length) < 0.005f and
          (current_mode_ == STAND or current_mode_ == ROTOR))
      {
        float damping_factor =
            fabsf(max_leg_length - leg_argum_[1].l0) / leg_length_threshold;
        L0_feedforward_right *= damping_factor * damping_factor;
      }
    }

    leg_argum_[0].delta_f =
        std::clamp(L0_feedforward_left, 0.0f, param_.static_f0[0] + 150.0f);
    leg_argum_[1].delta_f =
        std::clamp(L0_feedforward_right, 0.0f, param_.static_f0[1] + 150.0f);
  }

  /**
   * @brief 按当前模式计算目标速度、LQR 输出、腿长控制量与各电机输出。
   *        Compute the target speed, the LQR output, the leg-length control and
   *        the motor outputs for the current mode.
   */
  void Calculate()
  {
    bool stair_phase1_to_stand = false;
    leglength_pid_out_left_ = 0.0f;
    leglength_pid_out_right_ = 0.0f;
    /* theta-l0-表格.xlsx 线性拟合：theta = -0.59740395 * l0 + 0.23092727。 */
    const float leg_x = (leg_argum_[0].l0 + leg_argum_[1].l0) / 2.0f;
    body_argum_.s_k_offset = param_.s_k_offset;
    body_argum_.theta_k_offset_ = -0.59740395f * leg_x + 0.23092727f;
  /* 绝对水平：pitch 目标固定 0，不再随腿长变化。 */
  body_argum_.pit_k_offset_ = 0.0f;

    /*
     * 上台阶阶段二（stair_phase == 1）直接接入正常 LQR 分支。
     * STAIR 阶段 0 把 delta_l0 当作绝对腿长（0.12 m），而 LQR 分支把它当作相对
     * static_l0 的偏移，因此先换算成偏移量，保持腿长目标仍为 0.12 m。
     * 同时保留原阶段二把 target_theta 摆到 0 的过程，并把该目标作为 LQR 的 theta 零点。
     */
    if (current_mode_ == STAIR and body_argum_.stair_phase == 1)
    {
      leg_argum_[0].delta_l0 = 0.12f - param_.static_l0[0];
      leg_argum_[1].delta_l0 = 0.12f - param_.static_l0[1];
      leg_argum_[0].target_delta_l0 = leg_argum_[0].delta_l0;
      leg_argum_[1].target_delta_l0 = leg_argum_[1].delta_l0;

      leg_argum_[0].target_theta =
          RampTowards(leg_argum_[0].target_theta, 0.0f, 0.01f);
      leg_argum_[1].target_theta =
          RampTowards(leg_argum_[1].target_theta, 0.0f, 0.01f);
      body_argum_.theta_k_offset_ =
          0.5f * (leg_argum_[0].target_theta + leg_argum_[1].target_theta);

      if (fabsf(leg_argum_[0].target_theta) < 0.015f and
          fabsf(leg_argum_[1].target_theta) < 0.015f)
      {
        stair_phase1_to_stand = true;
      }
    }

    constexpr float stick_deadband = 0.05f;
    const bool stick_centered = fabsf(chassis_cmd_.x) < stick_deadband &&
                                fabsf(chassis_cmd_.y) < stick_deadband;

    /* 计算目标速度 */
    switch (current_mode_)
    {
      case RELAX:
      case STAND:
      case JUMP:
      {
        /*速度规划*/
        /* 命令应该控加速度而不是速度? */
        /* 平移速度计算 */
        body_argum_.target_yaw = 0.0f;
        body_argum_.target_yaw_dot = RampTowards(body_argum_.target_yaw_dot, 0.0f, 0.05f);
        if (fabsf(chassis_cmd_.x) > stick_deadband)
        {
          body_argum_.target_yaw = atan2f(chassis_cmd_.y, chassis_cmd_.x) - 1.571f;
        }
        body_argum_.target_yaw = RangeAnglePI(body_argum_.target_yaw);

        if (!stick_centered)
        {
          body_argum_.xhat = 0.0f;
        }

        float target_speed = (fabsf(chassis_cmd_.x) / 2.5f + chassis_cmd_.y) *
                             cosf(body_argum_.target_yaw + body_argum_.yaw_) *
                             body_argum_.expspeed;
        if (current_mode_ == STAND && stick_centered)
        {
          target_speed = 0.0f;
        }
        body_argum_.target_dot_x = target_speed;
        const float TRANSLATION_LIMIT =
            std::max(0.0f, body_argum_.expspeed - fabsf(gyro_.z * 0.2175f));
        body_argum_.target_dot_x =
            std::clamp(body_argum_.target_dot_x, -TRANSLATION_LIMIT, TRANSLATION_LIMIT);

        break;
      }
      /* 小陀螺（ROTOR）的速度规划 */
      case ROTOR:
      {
        // TODO:旋转时直线速度规划
        if (fabsf(chassis_cmd_.y) > 0.05f or fabsf(chassis_cmd_.x) > 0.05f)
        {
          body_argum_.xhat = 0.0f;
        }
        body_argum_.target_dot_x =
            sinf(body_argum_.yaw_) * chassis_cmd_.y * body_argum_.expspeed / 2.5f -
            cosf(body_argum_.yaw_) * chassis_cmd_.x * body_argum_.expspeed / 2.5f;
        body_argum_.target_dot_x =
            std::clamp(body_argum_.target_dot_x, -body_argum_.expspeed / 2.5f,
                       body_argum_.expspeed / 2.5f);
        body_argum_.target_yaw_dot = RampTowards(
            body_argum_.target_yaw_dot,
            body_argum_.expspeed / (0.23f * 1.0f) -
                fabsf(std::clamp(fabsf(chassis_cmd_.y * body_argum_.expspeed / 2.5f) +
                                     fabsf(chassis_cmd_.x * body_argum_.expspeed / 2.5f),
                                 0.0f, body_argum_.expspeed / 2.5f)) /
                    (1.2f * 0.23f),
            0.045f);

        if (chassis_cmd_.self_define == CMD::ChasStat::BOOST)
        {
          body_argum_.target_dot_x = 0.0f;
          body_argum_.target_yaw_dot = RampTowards(body_argum_.target_yaw_dot,
                                                   body_argum_.expspeed / 0.23f, 0.035f);
        }
        body_argum_.target_yaw = 0.0f;
        break;
      }
      case RESET:
      case STAIR:
        body_argum_.target_dot_x = 0.0f;
        body_argum_.xhat = 0.0f;
        break;
      default:
        break;
    }

    /* 实际支持力计算 */
    leg_argum_[0].fn = vmc_left_->GndDetector(
        hip_motor_[0]->GetFeedback().torque, hip_motor_[1]->GetFeedback().torque,
        leg_argum_[0].theta_before_zero, dt_);

    leg_argum_[1].fn = vmc_right_->GndDetector(
        hip_motor_[3]->GetFeedback().torque, hip_motor_[2]->GetFeedback().torque,
        leg_argum_[1].theta_before_zero, dt_);
    /* 左右腿独立离地检测，计数达到 5 时离地，回到 0 时接地。 */
    for (auto& leg : leg_argum_)
    {
      if (leg.fn < 40.0f)
      {
        if (leg.airborne_count_ < 5)
        {
          ++leg.airborne_count_;
        }
      }
      else if (leg.airborne_count_ > 0)
      {
        --leg.airborne_count_;
      }

      if (leg.airborne_count_ == 5)
      {
        leg.onground_flag_ = false;
      }
      else if (leg.airborne_count_ == 0)
      {
        leg.onground_flag_ = true;
      }
    }

    const bool on_ground = leg_argum_[0].onground_flag_ || leg_argum_[1].onground_flag_;
    if (!on_ground)
    {
      body_argum_.xhat = 0.0f;
    }

    // 原写法：target_x = s_k_offset。现在从 xhat 反馈中扣除零点，保留原标定方向。
    body_argum_.target_x = 0.0f;
    const float xhat_feedback = body_argum_.xhat - body_argum_.s_k_offset;
    const float position_error = body_argum_.target_x - xhat_feedback;
    if (current_mode_ != STAND || !stick_centered)
    {
      position_feedback_enabled_ = false;
    }
    else
    {
      position_feedback_enabled_ = true;
    }
    const float position_error_for_lqr = position_feedback_enabled_ ? position_error : 0.0f;

    if (current_mode_ == RELAX || current_mode_ == ROTOR || current_mode_ == STAND ||
        current_mode_ == JUMP ||
        (current_mode_ == STAIR and body_argum_.stair_phase == 1))
    {
      /* 处理k矩阵 */
      for (int i = 0; i < 40; i++)
      {
        body_argum_.lqr_k[i] = vmc_left_->Lqr2KCalc(
            &this->param_.k_poly_coefficient[i][0], leg_argum_[0].l0, leg_argum_[1].l0);
      }
      /* 腿角速度（dθ）反馈增益缩放：16 Hz 自激主要由 k5/k7 这一路放大，这里可单独压 */
      if (param_.dtheta_scale != 1.0f)
      {
        body_argum_.lqr_k[5] *= param_.dtheta_scale;
        body_argum_.lqr_k[7] *= param_.dtheta_scale;
        body_argum_.lqr_k[15] *= param_.dtheta_scale;
        body_argum_.lqr_k[17] *= param_.dtheta_scale;
        body_argum_.lqr_k[25] *= param_.dtheta_scale;
        body_argum_.lqr_k[27] *= param_.dtheta_scale;
        body_argum_.lqr_k[35] *= param_.dtheta_scale;
        body_argum_.lqr_k[37] *= param_.dtheta_scale;
      }
      /* 腿角（theta）反馈增益缩放：新 K 的 k4/k6 约为 10/14 原版的 5 倍，若出现低频前后摆可整体压 */
      if (param_.theta_scale != 1.0f)
      {
        body_argum_.lqr_k[4] *= param_.theta_scale;
        body_argum_.lqr_k[6] *= param_.theta_scale;
        body_argum_.lqr_k[14] *= param_.theta_scale;
        body_argum_.lqr_k[16] *= param_.theta_scale;
        body_argum_.lqr_k[24] *= param_.theta_scale;
        body_argum_.lqr_k[26] *= param_.theta_scale;
        body_argum_.lqr_k[34] *= param_.theta_scale;
        body_argum_.lqr_k[36] *= param_.theta_scale;
      }
      /* yaw 角反馈增益缩放：新 K 的 k2 列约为 10/14 原版的 60 倍，9 Hz 自激由它主导，
        * 只降刚度、不动 k3 角速度阻尼 */
      if (param_.yaw_angle_scale != 1.0f)
      {
        body_argum_.lqr_k[2] *= param_.yaw_angle_scale;
        body_argum_.lqr_k[12] *= param_.yaw_angle_scale;
        body_argum_.lqr_k[22] *= param_.yaw_angle_scale;
        body_argum_.lqr_k[32] *= param_.yaw_angle_scale;
      }
      float s_limit_k =0.75f;
      float yaw_limit_k = 1000000;
      //3.14f * 1.1f / ((leg_argum_[0].l0 + leg_argum_[1].l0) / 0.3f);

      /* 小陀螺（ROTOR）的偏航增益覆盖：清零 yaw 角度增益、放宽偏航限幅 */
      if (current_mode_ == ROTOR)
      {
        body_argum_.lqr_k[2] = 0.0f;
        body_argum_.lqr_k[12] = 0.0f;
        body_argum_.lqr_k[22] = 0.0f;
        body_argum_.lqr_k[32] = 0.0f;
        s_limit_k = 0.45f;
        yaw_limit_k = 3.14f * 1.3f;
      }

      /*交龙24青工会摩擦圆限制*/
      if (fabsf(body_argum_.x_dot_hat * gyro_.z) > 6.0f)
      {
        for (int i = 0; i < 4; i++)
        {
          body_argum_.lqr_k[0 + i * 10] = 6.0f / fabsf(body_argum_.x_dot_hat * gyro_.z) *
                                          body_argum_.lqr_k[0 + i * 10];
          body_argum_.lqr_k[1 + i * 10] = 6.0f / fabsf(body_argum_.x_dot_hat * gyro_.z) *
                                          body_argum_.lqr_k[1 + i * 10];
          body_argum_.lqr_k[2 + i * 10] = 6.0f / fabsf(body_argum_.x_dot_hat * gyro_.z) *
                                          body_argum_.lqr_k[2 + i * 10];
          body_argum_.lqr_k[3 + i * 10] = 6.0f / fabsf(body_argum_.x_dot_hat * gyro_.z) *
                                          body_argum_.lqr_k[3 + i * 10];
        }
      }


      /*超出输出时削减移动项*/
      /* K增益计算 */
      if (leg_argum_[0].onground_flag_)
      {
        /*------------------------- 左轮 -----------------------*/
        /* 位移与速度反馈输出 */
        leg_argum_[0].tw_s_lim =
            std::clamp(body_argum_.lqr_k[0] * position_error_for_lqr +
                           body_argum_.lqr_k[1] *
                               (body_argum_.target_dot_x - body_argum_.x_dot_hat),
                       -fabsf(body_argum_.lqr_k[1] * param_.max_speed * s_limit_k),
                       fabsf(body_argum_.lqr_k[1] * param_.max_speed * s_limit_k));
        /*yaw输出*/
        leg_argum_[0].tw_yaw_lim = std::clamp(
            (body_argum_.lqr_k[2] * (body_argum_.yaw_ + body_argum_.target_yaw) +
             body_argum_.lqr_k[3] * (-param_.yaw_rate_scale * gyro_.z + body_argum_.target_yaw_dot)),
            -fabsf(body_argum_.lqr_k[3]) * yaw_limit_k,
            fabsf(body_argum_.lqr_k[3]) * yaw_limit_k);
        leg_argum_[0].tw =
            (leg_argum_[0].tw_s_lim + leg_argum_[0].tw_yaw_lim +
             body_argum_.lqr_k[4] * (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[5] * (-leg_argum_[0].d_theta) +
             body_argum_.lqr_k[6] * (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[7] * (-leg_argum_[1].d_theta) +
             body_argum_.lqr_k[8] * (-body_argum_.pit_ + body_argum_.pit_k_offset_) +
             body_argum_.lqr_k[9] * (-body_argum_.gyro_));
        /* 调试分项：Ozone 只有 6 个通道，这里把左轮力矩拆成 5 项 + 总输出 */
        leg_argum_[0].tw_dbg_[0] = leg_argum_[0].tw_s_lim;
        leg_argum_[0].tw_dbg_[1] = leg_argum_[0].tw_yaw_lim;
        leg_argum_[0].tw_dbg_[2] =
            body_argum_.lqr_k[4] * (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
            body_argum_.lqr_k[6] * (-leg_argum_[1].theta + body_argum_.theta_k_offset_);
        leg_argum_[0].tw_dbg_[3] =
            body_argum_.lqr_k[5] * (-leg_argum_[0].d_theta) +
            body_argum_.lqr_k[7] * (-leg_argum_[1].d_theta);
        leg_argum_[0].tw_dbg_[4] =
            body_argum_.lqr_k[8] * (-body_argum_.pit_ + body_argum_.pit_k_offset_) +
            body_argum_.lqr_k[9] * (-body_argum_.gyro_ + 0.0f);
        leg_argum_[0].tw_dbg_[5] = leg_argum_[0].tw;
        /* left wheel anti-slip: old formula 0.2*(pred-single)/R */
        leg_argum_[0].tw_adapt = 0.2f * (leg_argum_[0].x_dot_pred - leg_argum_[0].single_x_dot) /
                                 param_.wheel_radius;
        /*------------------------- 左腿 -----------------------*/
        /* 位移与速度反馈输出 */
        leg_argum_[0].tp_s_lim =
            std::clamp(body_argum_.lqr_k[20] * position_error_for_lqr +
                           body_argum_.lqr_k[21] *
                               (body_argum_.target_dot_x - body_argum_.x_dot_hat),
                       -fabsf(body_argum_.lqr_k[21] * param_.max_speed * s_limit_k),
                       fabsf(body_argum_.lqr_k[21] * param_.max_speed * s_limit_k));
        /*yaw输出*/
        leg_argum_[0].tp_yaw_lim = std::clamp(
            (body_argum_.lqr_k[22] * (body_argum_.yaw_ + body_argum_.target_yaw) +
             body_argum_.lqr_k[23] * (-param_.yaw_rate_scale * gyro_.z + body_argum_.target_yaw_dot)),
            -fabsf(body_argum_.lqr_k[23]) * yaw_limit_k,
            fabsf(body_argum_.lqr_k[23]) * yaw_limit_k);
        /* lqr总输出 */
        leg_argum_[0].tp =
            (leg_argum_[0].tp_s_lim + leg_argum_[0].tp_yaw_lim +
             body_argum_.lqr_k[24] *
                 (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[25] * (-leg_argum_[0].d_theta) +
             body_argum_.lqr_k[26] *
                 (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[27] * (-leg_argum_[1].d_theta) +
             body_argum_.lqr_k[28] * (-body_argum_.pit_ + body_argum_.pit_k_offset_) +
             body_argum_.lqr_k[29] * (-body_argum_.gyro_ + 0.0f));
      }
      else
      {
        leg_argum_[0].tw = 0.0f;
        leg_argum_[0].tw_adapt = 0;
        leg_argum_[0].tp =
            (body_argum_.lqr_k[24] *
                 (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[25] * (-leg_argum_[0].d_theta) +
             body_argum_.lqr_k[26] *
                 (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[27] * (-leg_argum_[1].d_theta));
      }

      if (leg_argum_[1].onground_flag_)
      {
        /*------------------------- 右轮 -----------------------*/
        /* 位移与速度反馈输出 */
        leg_argum_[1].tw_s_lim =
            std::clamp(body_argum_.lqr_k[10] * position_error_for_lqr +
                           body_argum_.lqr_k[11] *
                               (body_argum_.target_dot_x - body_argum_.x_dot_hat),
                       -fabsf(body_argum_.lqr_k[11] * param_.max_speed * s_limit_k),
                       fabsf(body_argum_.lqr_k[11] * param_.max_speed * s_limit_k));
        /*yaw输出*/
        leg_argum_[1].tw_yaw_lim = std::clamp(
            (body_argum_.lqr_k[12] * (body_argum_.yaw_ + body_argum_.target_yaw) +
             body_argum_.lqr_k[13] * (-param_.yaw_rate_scale * gyro_.z + body_argum_.target_yaw_dot)),
            -fabsf(body_argum_.lqr_k[13]) * yaw_limit_k,
            fabsf(body_argum_.lqr_k[13]) * yaw_limit_k);
        leg_argum_[1].tw =
            (leg_argum_[1].tw_s_lim + leg_argum_[1].tw_yaw_lim +
             body_argum_.lqr_k[14] *
                 (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[15] * (-leg_argum_[0].d_theta) +
             body_argum_.lqr_k[16] *
                 (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[17] * (-leg_argum_[1].d_theta) +
             body_argum_.lqr_k[18] * (-body_argum_.pit_ + body_argum_.pit_k_offset_) +
             body_argum_.lqr_k[19] * (-body_argum_.gyro_));
        /* 调试分项：右轮同样拆成 5 项 + 总输出 */
        leg_argum_[1].tw_dbg_[0] = leg_argum_[1].tw_s_lim;
        leg_argum_[1].tw_dbg_[1] = leg_argum_[1].tw_yaw_lim;
        leg_argum_[1].tw_dbg_[2] =
            body_argum_.lqr_k[14] * (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
            body_argum_.lqr_k[16] * (-leg_argum_[1].theta + body_argum_.theta_k_offset_);
        leg_argum_[1].tw_dbg_[3] =
            body_argum_.lqr_k[15] * (-leg_argum_[0].d_theta) +
            body_argum_.lqr_k[17] * (-leg_argum_[1].d_theta);
        leg_argum_[1].tw_dbg_[4] =
            body_argum_.lqr_k[18] * (-body_argum_.pit_ + body_argum_.pit_k_offset_) +
            body_argum_.lqr_k[19] * (-body_argum_.gyro_ + 0.0f);
        leg_argum_[1].tw_dbg_[5] = leg_argum_[1].tw;
        /* left wheel anti-slip: old formula 0.2*(pred-single)/R */
        leg_argum_[1].tw_adapt = 0.2f * (leg_argum_[1].x_dot_pred - leg_argum_[1].single_x_dot) /
                                 param_.wheel_radius;
        /*------------------------- 右腿 -----------------------*/
        /* 位移与速度反馈输出 */
        leg_argum_[1].tp_s_lim =
            std::clamp(body_argum_.lqr_k[30] * position_error_for_lqr +
                           body_argum_.lqr_k[31] *
                               (body_argum_.target_dot_x - body_argum_.x_dot_hat),
                       -fabsf(body_argum_.lqr_k[31] * param_.max_speed * s_limit_k),
                       fabsf(body_argum_.lqr_k[31] * param_.max_speed * s_limit_k));
        /*yaw输出*/
        leg_argum_[1].tp_yaw_lim = std::clamp(
            (body_argum_.lqr_k[32] * (body_argum_.yaw_ + body_argum_.target_yaw) +
             body_argum_.lqr_k[33] * (-param_.yaw_rate_scale * gyro_.z + body_argum_.target_yaw_dot)),
            -fabsf(body_argum_.lqr_k[33]) * yaw_limit_k,
            fabsf(body_argum_.lqr_k[33]) * yaw_limit_k);
        /* lqr总输出 */
        leg_argum_[1].tp =
            (leg_argum_[1].tp_s_lim + leg_argum_[1].tp_yaw_lim +
             body_argum_.lqr_k[34] *
                 (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[35] * (-leg_argum_[0].d_theta) +
             body_argum_.lqr_k[36] *
                 (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[37] * (-leg_argum_[1].d_theta) +
             body_argum_.lqr_k[38] * (-body_argum_.pit_ + body_argum_.pit_k_offset_) +
             body_argum_.lqr_k[39] * (-body_argum_.gyro_ + 0.0f));
      }
      else
      {
        leg_argum_[1].tw = 0.0f;
        leg_argum_[1].tw_adapt = 0.0f;
        leg_argum_[1].tp =
            (body_argum_.lqr_k[34] *
                 (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[35] * (-leg_argum_[0].d_theta) +
             body_argum_.lqr_k[36] *
                 (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
             body_argum_.lqr_k[37] * (-leg_argum_[1].d_theta));
      }

      /* 腿长控制逻辑 */

      if (chassis_cmd_.self_define == CMD::ChasStat::STRETCH)
      {
        constexpr uint16_t high_stretch_cycles = 201;  // 2 ms per control cycle
        constexpr float high_stretch_l0 = 0.32f;       // Target leg length in m
        if (body_argum_.leg_change_time < high_stretch_cycles)
        {
          ++body_argum_.leg_change_time;
        }

        if (body_argum_.leg_change_time >= high_stretch_cycles)
        {
          leg_argum_[0].target_delta_l0 = high_stretch_l0 - param_.static_l0[0];
          leg_argum_[1].target_delta_l0 = high_stretch_l0 - param_.static_l0[1];
          body_argum_.stair_ready_flag = true;
        }
        else if (body_argum_.leg_change_time > 1)
        {
          leg_argum_[0].target_delta_l0 = param_.stretch_delta_l0;
          leg_argum_[1].target_delta_l0 = param_.stretch_delta_l0;
          body_argum_.stair_ready_flag = false;
        }
      }

      /*用于平地行驶*/
      if (chassis_cmd_.self_define == CMD::ChasStat::BOOST)
      {
        body_argum_.leg_change_time = 0;
        leg_argum_[0].target_delta_l0 = 0.f;
        leg_argum_[1].target_delta_l0 = 0.f;
        body_argum_.stair_ready_flag = false;
      }

      if (body_argum_.stair_ready_flag and leg_argum_[0].theta_before_zero > 0.5f and
          leg_argum_[1].theta_before_zero > 0.5f and current_mode_ == STAND)
      {
        /* 上台阶处理 */
        body_argum_.leg_change_time = 0;
        SetMode(STAIR);
      }

      leg_argum_[0].delta_l0 =
          RampTowards(leg_argum_[0].delta_l0, leg_argum_[0].target_delta_l0, 0.01f);
      leg_argum_[1].delta_l0 =
          RampTowards(leg_argum_[1].delta_l0, leg_argum_[1].target_delta_l0, 0.01f);

      leg_argum_[0].delta_l0 =
          std::clamp(leg_argum_[0].delta_l0, -0.06f, 0.4f - param_.static_l0[0]);
      leg_argum_[1].delta_l0 =
          std::clamp(leg_argum_[1].delta_l0, -0.06f, 0.4f - param_.static_l0[1]);

    /* 功率限制已注释：不再按能量插值压低速度上限。
       * (机体质量*0.5+腿质心高度系数*腿长*腿重)*前进平移速度*旋转角速度*腿长/两轮距离,
       * 注意角速度极性 */
      /* 单侧腿推力 =
       * roll推力(交龙使用单环直接出力)+机体加腿静态重力+侧向惯性力矩补偿+pid控制默认腿长
       */

      leglength_pid_left_.SetOutLimit(param_.static_f0[0] + 100);
      leglength_pid_right_.SetOutLimit(param_.static_f0[1] + 100);

      body_argum_.roll_out = roll_pid_.Calculate(0.0f, eulr_.rol, gyro_.y, dt_);

      leg_argum_[0].f0 =
          leg_argum_[0].delta_f +
          CalculateLegLengthPidLeft(leg_argum_[0].delta_l0 + param_.static_l0[0],
                                        leg_argum_[0].l0, leg_argum_[0].d_l0, dt_) -
          gyro_.z * body_argum_.x_dot_hat * (leg_argum_[0].l0) / 0.2175f *
              (26.0f + 0.6f * 1.3f * (leg_argum_[0].l0 + param_.wheel_radius)) +
          body_argum_.roll_out;

      leg_argum_[1].f0 =
          leg_argum_[1].delta_f +
          CalculateLegLengthPidRight(leg_argum_[1].delta_l0 + param_.static_l0[1],
                                         leg_argum_[1].l0, leg_argum_[1].d_l0, dt_) +
          gyro_.z * body_argum_.x_dot_hat * (leg_argum_[1].l0) / 0.2175f *
              (26.0f + 0.6f * 1.3f * (leg_argum_[1].l0 + param_.wheel_radius)) -
          body_argum_.roll_out;

      leg_argum_[0].f0 = std::clamp(leg_argum_[0].f0, -200.0f, 270.0f);
      leg_argum_[1].f0 = std::clamp(leg_argum_[1].f0, -200.0f, 270.0f);

      /* 跳跃的支持力有别于其他模式的支持力 */
      if (current_mode_ == JUMP)
      {
        for (int i = 0; i < 4; i++)
        {
          dmmotor_cmd_[i].kd = 0.2f;
        }
        leglength_pid_left_.SetOutLimit(param_.static_f0[0] + 100);
        leglength_pid_right_.SetOutLimit(param_.static_f0[1] + 100);
        body_argum_.jump_time = now_ - body_argum_.jump_start_time;
        if (body_argum_.jump_time < 150000) /*跳跃预备 收腿*/
        {
          leg_argum_[0].f0 = leg_argum_[0].delta_f +
                             CalculateLegLengthPidLeft(0.12f, leg_argum_[0].l0,
                                                           leg_argum_[0].d_l0, dt_) -
                             gyro_.z * body_argum_.x_dot_hat * (leg_argum_[0].l0) /
                                 0.2175f * (8.0f + 0.5f * 0.7f * leg_argum_[0].l0) +
                             body_argum_.roll_out;

          leg_argum_[1].f0 = leg_argum_[1].delta_f +
                             CalculateLegLengthPidRight(0.12f, leg_argum_[1].l0,
                                                            leg_argum_[1].d_l0, dt_) +
                             gyro_.z * body_argum_.x_dot_hat * (leg_argum_[1].l0) /
                                 0.2175f * (8.0f + 0.5f * 0.7f * leg_argum_[1].l0) -
                             body_argum_.roll_out;
        }
        else if (body_argum_.jump_time < 370000)
        /*起跳*/
        {
          leg_argum_[0].f0 = vmc_left_->MaxFnSolve(26) + leg_argum_[0].spring_force;
          leg_argum_[1].f0 = vmc_right_->MaxFnSolve(26) + leg_argum_[1].spring_force;
        }
        else if (body_argum_.jump_time < 520000)
        /*起跳收腿 增加离地高度*/
        {
          if (leg_argum_[0].l0 < 0.14)
          {
            leg_argum_[0].f0 = vmc_left_->MaxFnSolve(-7) + leg_argum_[0].spring_force;
          }
          else
          {
            leg_argum_[0].f0 = vmc_left_->MaxFnSolve(-24) + leg_argum_[0].spring_force;
          }

          if (leg_argum_[1].l0 < 0.14)
          {
            leg_argum_[1].f0 = vmc_right_->MaxFnSolve(-7) + leg_argum_[1].spring_force;
          }
          else
          {
            leg_argum_[1].f0 = vmc_right_->MaxFnSolve(-24) + leg_argum_[1].spring_force;
          }
        }
        else if (body_argum_.jump_time < 750000)
        {
          leg_argum_[0].tp =
              2.0f * (body_argum_.lqr_k[24] *
                          (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
                      body_argum_.lqr_k[25] * (-leg_argum_[0].d_theta) +
                      body_argum_.lqr_k[26] *
                          (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
                      body_argum_.lqr_k[27] * (-leg_argum_[1].d_theta) +
                      body_argum_.lqr_k[28] * (-body_argum_.pitch_before_zero));

          leg_argum_[1].tp =
              2.0f * (body_argum_.lqr_k[34] *
                          (-leg_argum_[0].theta + body_argum_.theta_k_offset_) +
                      body_argum_.lqr_k[35] * (-leg_argum_[0].d_theta) +
                      body_argum_.lqr_k[36] *
                          (-leg_argum_[1].theta + body_argum_.theta_k_offset_) +
                      body_argum_.lqr_k[37] * (-leg_argum_[1].d_theta) +
                      body_argum_.lqr_k[38] * (-body_argum_.pitch_before_zero));

          leg_argum_[0].tw =
              std::clamp(body_argum_.lqr_k[1] *
                             (-body_argum_.x_dot_hat + body_argum_.target_dot_x),
                         -fabsf(body_argum_.lqr_k[1] * param_.max_speed * s_limit_k),
                         fabsf(body_argum_.lqr_k[1] * param_.max_speed * s_limit_k)) +
              body_argum_.lqr_k[4] * (-leg_argum_[0].theta_before_zero) +
              body_argum_.lqr_k[5] * (-leg_argum_[0].d_theta) +
              body_argum_.lqr_k[6] * (-leg_argum_[1].theta_before_zero) +
              body_argum_.lqr_k[7] * (-leg_argum_[1].d_theta);

          leg_argum_[1].tw =
              std::clamp(body_argum_.lqr_k[11] *
                             (-body_argum_.x_dot_hat + body_argum_.target_dot_x),
                         -fabsf(body_argum_.lqr_k[11] * param_.max_speed * s_limit_k),
                         fabsf(body_argum_.lqr_k[11] * param_.max_speed * s_limit_k)) +
              body_argum_.lqr_k[14] * (-leg_argum_[0].theta_before_zero) +
              body_argum_.lqr_k[15] * (-leg_argum_[0].d_theta) +
              body_argum_.lqr_k[16] * (-leg_argum_[1].theta_before_zero) +
              body_argum_.lqr_k[17] * (-leg_argum_[1].d_theta);

          leg_argum_[0].f0 = std::clamp(12.0f / (leg_argum_[0].l0 - 0.135f) + 20, 0.0f,
                                        param_.static_f0[0] * 2.0f);
          leg_argum_[1].f0 = std::clamp(12.0f / (leg_argum_[1].l0 - 0.135f) + 20, 0.0f,
                                        param_.static_f0[1] * 2.0f);

          for (int i = 0; i < 4; i++)
          {
            dmmotor_cmd_[i].kd = 0.8f;
          }
        }
        else
        { /*进入普通模式 伸腿缓冲*/
          body_argum_.jump_time = 0;
          SetMode(STAND);
        }
      }

      wheel_motor_out_[0] = -(leg_argum_[0].tw + leg_argum_[0].tw_adapt);
      wheel_motor_out_[1] = leg_argum_[1].tw + leg_argum_[1].tw_adapt;
      /* 偏置腿力矩补偿 */
      this->leg_argum_[0].delta_tp = 0.0f;
      this->leg_argum_[1].delta_tp = 0.0f;

      auto result3 = vmc_left_->VMCinserve(-leg_argum_[0].phi1_, -leg_argum_[0].phi4_,
                                           -(leg_argum_[0].tp + leg_argum_[0].delta_tp),
                                           leg_argum_[0].f0 - leg_argum_[0].spring_force);  // - spring_force，弹簧力已注释
      leg_argum_[0].t1 = std::get<0>(result3);
      leg_argum_[0].t2 = std::get<1>(result3);

      auto result4 =
          vmc_right_->VMCinserve(-leg_argum_[1].phi1_, -leg_argum_[1].phi4_,
                                 -(leg_argum_[1].tp + leg_argum_[1].delta_tp),
                                 leg_argum_[1].f0 - leg_argum_[1].spring_force);  // - spring_force，弹簧力已注释
      leg_argum_[1].t1 = -std::get<0>(result4);
      leg_argum_[1].t2 = -std::get<1>(result4);

      hip_motor_out_[0] = leg_argum_[0].t1;
      hip_motor_out_[1] = leg_argum_[0].t2;
      hip_motor_out_[2] = leg_argum_[1].t1;
      hip_motor_out_[3] = leg_argum_[1].t2;

      if (stair_phase1_to_stand)
      {
        // 回到 STAND 前清零上台阶阶段使用的腿长偏移，避免 STAND 的目标腿长多出 0.12 m。
        leg_argum_[0].delta_l0 = 0.0f;
        leg_argum_[1].delta_l0 = 0.0f;
        leg_argum_[0].target_delta_l0 = 0.0f;
        leg_argum_[1].target_delta_l0 = 0.0f;
        body_argum_.stair_phase = 0;
        body_argum_.stair_ready_flag = false;
        body_argum_.leg_change_time = 0;
        SetMode(STAND);
      }
    }
    else if (current_mode_ == RESET)
    {
      /* 愚蠢的恢复模式 */
      leglength_pid_left_.SetOutLimit(300);
      leglength_pid_right_.SetOutLimit(300);
      /* 机体pitch翻倒两种状态 */
      if (body_argum_.pitch_before_zero > 0.87f)
      {
        /* 机体roll存在两种形态，判断哪条腿先从云台摆出 */
        if (eulr_.rol > 0.1f)
        {
          /* 让一条腿先到达目标 */

          if (fabsf(leg_argum_[0].target_theta + 1.57f / 4) < 0.05f)
          {
            leg_argum_[1].target_theta =
                RampForaward(leg_argum_[1].target_theta, -1.57f / 4, 0.002f);
            leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);
          }
          else
          {
            leg_argum_[0].target_theta =
                RampForaward(leg_argum_[0].target_theta, -1.57f / 4, 0.002f);
            leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);
          }

          /* 两条腿一起发力 */
        }
        else if (eulr_.rol < -0.1f)
        {
          if (fabsf(leg_argum_[1].target_theta + 1.57f / 4) < 0.05f)
          {
            leg_argum_[0].target_theta =
                RampForaward(leg_argum_[0].target_theta, -1.57f / 4, 0.002f);
            leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);
          }
          else
          {
            leg_argum_[1].target_theta =
                RampForaward(leg_argum_[1].target_theta, -1.57f / 4, 0.002f);
            leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);
          }
        }
        else
        {
          leg_argum_[1].target_theta =
              RampForaward(leg_argum_[1].target_theta, 0.0f, 0.002f);
          leg_argum_[0].target_theta =
              RampForaward(leg_argum_[0].target_theta, 0.0f, 0.002f);
          leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);
          leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);
        }
        /* 保证腿伸直 */

        leg_argum_[0].tp = 18 * this->theta_pid_left_.Calculate(
                                    leg_argum_[0].target_theta,
                                    leg_argum_[0].theta_before_zero, dt_);

        leg_argum_[0].f0 =
            20.0f + CalculateLegLengthPidLeft(0.34f, this->leg_argum_[0].l0,
                                                  this->leg_argum_[0].d_l0, this->dt_);

        leg_argum_[1].tp = 18 * this->theta_pid_right_.Calculate(
                                    leg_argum_[1].target_theta,
                                    leg_argum_[1].theta_before_zero, dt_);

        leg_argum_[1].f0 =
            20.0f + CalculateLegLengthPidRight(0.34f, this->leg_argum_[1].l0,
                                                   this->leg_argum_[1].d_l0, this->dt_);
      }
      else if (body_argum_.pitch_before_zero < -0.87f)
      {
        if (eulr_.rol > 0.1f)
        {
          /* 让一条腿先到达目标 */

          if (fabsf(leg_argum_[0].target_theta - 1.57f / 4) < 0.05f)
          {
            leg_argum_[1].target_theta =
                RampBack(leg_argum_[1].target_theta, 1.57f / 4, 0.002f);
            leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);
          }
          else
          {
            leg_argum_[0].target_theta =
                RampBack(leg_argum_[0].target_theta, 1.57f / 4, 0.002f);
            leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);
          }

          /* 两条腿一起发力 */
        }
        else if (eulr_.rol < -0.1f)
        {
          if (fabsf(leg_argum_[1].target_theta - 1.57f / 4) < 0.05f)
          {
            leg_argum_[0].target_theta =
                RampBack(leg_argum_[0].target_theta, 1.57f / 4, 0.002f);
            leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);
          }
          else
          {
            leg_argum_[1].target_theta =
                RampBack(leg_argum_[1].target_theta, 1.57f / 4, 0.002f);
            leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);
          }
        }
        else
        {
          leg_argum_[1].target_theta = RampBack(leg_argum_[1].target_theta, 0.0f, 0.002f);
          leg_argum_[0].target_theta = RampBack(leg_argum_[0].target_theta, 0.0f, 0.002f);
          leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);
          leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);
        }

        leg_argum_[0].tp = 18 * this->theta_pid_left_.Calculate(
                                    leg_argum_[0].target_theta,
                                    leg_argum_[0].theta_before_zero, dt_);

        leg_argum_[0].f0 =
            20.0f + CalculateLegLengthPidLeft(0.34f, this->leg_argum_[0].l0,
                                                  this->leg_argum_[0].d_l0, this->dt_);

        leg_argum_[1].tp = 18 * this->theta_pid_right_.Calculate(
                                    leg_argum_[1].target_theta,
                                    leg_argum_[1].theta_before_zero, dt_);

        leg_argum_[1].f0 =
            20.0f + CalculateLegLengthPidRight(0.34f, this->leg_argum_[1].l0,
                                                   this->leg_argum_[1].d_l0, this->dt_);
      }
      else
      {
        if (leg_argum_[0].theta_before_zero < -1.57 / 2 or
            leg_argum_[0].theta_before_zero > 1.57)
        {
          leg_argum_[0].target_theta = RampBack(leg_argum_[0].target_theta, 0.0f, 0.005f);
          leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);

          leg_argum_[0].tp =
              10 * this->theta_pid_left_.Calculate(leg_argum_[0].target_theta,
                                                   leg_argum_[0].theta_before_zero, dt_);

          leg_argum_[0].delta_l0 = 0.34f;
          leg_argum_[0].f0 = CalculateLegLengthPidLeft(
              leg_argum_[0].delta_l0, this->leg_argum_[0].l0, this->leg_argum_[0].d_l0,
              this->dt_);
        }
        else
        {
          leg_argum_[0].target_theta =
              RampTowards(leg_argum_[0].target_theta, 0.0f, 0.005f);
          leg_argum_[0].target_theta = RangeAnglePI(leg_argum_[0].target_theta);

          leg_argum_[0].tp =
              10 * this->theta_pid_left_.Calculate(leg_argum_[0].target_theta,
                                                   leg_argum_[0].theta_before_zero, dt_);

          leg_argum_[0].delta_l0 = 0.05086f / cosf(leg_argum_[0].theta_before_zero);
          leg_argum_[0].delta_l0 = std::clamp(leg_argum_[0].delta_l0, -0.03f, 0.34f);
          leg_argum_[0].f0 = -20.0f + CalculateLegLengthPidLeft(
                                          leg_argum_[0].delta_l0, this->leg_argum_[0].l0,
                                          this->leg_argum_[0].d_l0, this->dt_);
        }

        if (leg_argum_[1].theta_before_zero < -1.57 / 2 or
            leg_argum_[1].theta_before_zero > 1.57)
        {
          leg_argum_[1].target_theta = RampBack(leg_argum_[1].target_theta, 0.0f, 0.005f);
          leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);

          leg_argum_[1].tp =
              10 * this->theta_pid_right_.Calculate(leg_argum_[1].target_theta,
                                                    leg_argum_[1].theta_before_zero, dt_);

          leg_argum_[1].delta_l0 = 0.34f;
          leg_argum_[1].f0 = CalculateLegLengthPidRight(
              leg_argum_[1].delta_l0, this->leg_argum_[1].l0, this->leg_argum_[1].d_l0,
              this->dt_);
        }
        else
        {
          leg_argum_[1].target_theta =
              RampTowards(leg_argum_[1].target_theta, 0.0f, 0.005f);
          leg_argum_[1].target_theta = RangeAnglePI(leg_argum_[1].target_theta);

          leg_argum_[1].tp =
              10 * this->theta_pid_right_.Calculate(leg_argum_[1].target_theta,
                                                    leg_argum_[1].theta_before_zero, dt_);

          leg_argum_[1].delta_l0 = 0.05086f / cosf(leg_argum_[1].theta_before_zero);
          leg_argum_[1].delta_l0 = std::clamp(leg_argum_[1].delta_l0, -0.03f, 0.34f);
          leg_argum_[1].f0 = -20.0f + CalculateLegLengthPidRight(
                                          leg_argum_[1].delta_l0, this->leg_argum_[1].l0,
                                          this->leg_argum_[1].d_l0, this->dt_);
        }
      }
      auto result3 = vmc_left_->VMCinserve(-leg_argum_[0].phi1_, -leg_argum_[0].phi4_,
                                           -leg_argum_[0].tp,
                                           leg_argum_[0].f0 - leg_argum_[0].spring_force);  // - spring_force，弹簧力已注释
      leg_argum_[0].t1 = std::get<0>(result3);
      leg_argum_[0].t2 = std::get<1>(result3);

      auto result4 = vmc_right_->VMCinserve(
          -leg_argum_[1].phi1_, -leg_argum_[1].phi4_, -leg_argum_[1].tp,
          leg_argum_[1].f0 - leg_argum_[1].spring_force);  // - spring_force，弹簧力已注释
      leg_argum_[1].t1 = -std::get<0>(result4);
      leg_argum_[1].t2 = -std::get<1>(result4);

      hip_motor_out_[0] = leg_argum_[0].t1;
      hip_motor_out_[1] = leg_argum_[0].t2;
      hip_motor_out_[2] = leg_argum_[1].t1;
      hip_motor_out_[3] = leg_argum_[1].t2;
    }
    else if (current_mode_ == STAIR)
    {
      leglength_pid_left_.SetOutLimit(300);
      leglength_pid_right_.SetOutLimit(300);
      /* 上台阶模式 */
      switch (body_argum_.stair_phase)
      {
        case 0:
          leg_argum_[0].target_theta = 1.25f;
          leg_argum_[1].target_theta = 1.25f;
          leg_argum_[0].delta_l0 = RampTowards(leg_argum_[0].delta_l0, 0.12f, 0.002f);
          leg_argum_[1].delta_l0 = RampTowards(leg_argum_[1].delta_l0, 0.12f, 0.002f);
          if (leg_argum_[0].delta_l0 < 0.121f and leg_argum_[1].delta_l0 < 0.121f)
          {
            body_argum_.stair_phase = 1;
          }
          break;
        case 1:
          /* 阶段二已改由上方 LQR 分支控制；原自定义阶段二逻辑保留如下：
           * leg_argum_[0].delta_l0 = 0.12f;
           * leg_argum_[1].delta_l0 = 0.12f;
           * leg_argum_[0].target_theta =
           *     RampTowards(leg_argum_[0].target_theta, 0.0f, 0.01f);
           * leg_argum_[1].target_theta =
           *     RampTowards(leg_argum_[1].target_theta, 0.0f, 0.01f);
           * if (fabsf(leg_argum_[0].target_theta) < 0.015f and
           *     fabsf(leg_argum_[1].target_theta) < 0.015f)
           * {
           *   // 原逻辑：满足条件后进入 RESET。
           *   // SetMode(RESET);
           * }
           */
          break;
        default:
          break;
      }

      leg_argum_[0].tp = 15 * theta_pid_left_.Calculate(leg_argum_[0].target_theta,
                                                        leg_argum_[0].theta_before_zero, dt_);
      leg_argum_[1].tp = 15 * theta_pid_right_.Calculate(leg_argum_[1].target_theta,
                                                         leg_argum_[1].theta_before_zero, dt_);
      leg_argum_[0].f0 =
          1.5f * CalculateLegLengthPidLeft(leg_argum_[0].delta_l0, leg_argum_[0].l0,
                                               leg_argum_[0].d_l0, dt_);
      leg_argum_[1].f0 =
          1.5f * CalculateLegLengthPidRight(leg_argum_[1].delta_l0, leg_argum_[1].l0,
                                                leg_argum_[1].d_l0, dt_);

      auto result3 = vmc_left_->VMCinserve(-leg_argum_[0].phi1_, -leg_argum_[0].phi4_,
                                           -leg_argum_[0].tp,
                                           leg_argum_[0].f0 - leg_argum_[0].spring_force);  // - spring_force，弹簧力已注释
      leg_argum_[0].t1 = std::get<0>(result3);
      leg_argum_[0].t2 = std::get<1>(result3);

      auto result4 = vmc_right_->VMCinserve(
          -leg_argum_[1].phi1_, -leg_argum_[1].phi4_, -leg_argum_[1].tp,
          leg_argum_[1].f0 - leg_argum_[1].spring_force);  // - spring_force，弹簧力已注释
      leg_argum_[1].t1 = -std::get<0>(result4);
      leg_argum_[1].t2 = -std::get<1>(result4);

      hip_motor_out_[0] = leg_argum_[0].t1;
      hip_motor_out_[1] = leg_argum_[0].t2;
      hip_motor_out_[2] = leg_argum_[1].t1;
      hip_motor_out_[3] = leg_argum_[1].t2;
    }
  }

  /**
   * @brief 限幅关节力矩，并按当前模式向轮电机与关节电机下发命令。
   *        Limit the hip torques and send the commands to the wheel and hip motors
   *        according to the current mode.
   */
  void Control()
  {
    hip_motor_out_[0] = std::clamp(hip_motor_out_[0], -35.0f, 35.0f);
    hip_motor_out_[1] = std::clamp(hip_motor_out_[1], -35.0f, 35.0f);
    hip_motor_out_[2] = std::clamp(hip_motor_out_[2], -35.0f, 35.0f);
    hip_motor_out_[3] = std::clamp(hip_motor_out_[3], -35.0f, 35.0f);

    switch (current_mode_)
    {
      case RELAX:
        /* RELAX 下不产生任何反馈力矩：轮子放松、髋关节失能，
         * 同时把算出来的反馈量清零，避免残留值被下游或调试接口当成有效输出。 */
        leg_argum_[0].tw_adapt = 0.0f;
        leg_argum_[1].tw_adapt = 0.0f;
        wheel_motor_out_[0] = 0.0f;
        wheel_motor_out_[1] = 0.0f;
        this->wheel_motor_[0]->Relax();
        this->wheel_motor_[1]->Relax();
        this->hip_motor_[0]->Disable();
        this->hip_motor_[1]->Disable();
        this->hip_motor_[2]->Disable();
        this->hip_motor_[3]->Disable();

        break;

      // 零力矩模式（使能但不锁死、可以自由搬动）——暂不启用，实现保留在这里。
      // Enabled zero-torque mode (free to move) — disabled for now; the implementation is kept
      // here. 需要时恢复下面的 case FREE，并给 Mode/WheellegEvent 加上 FREE 和对应绑定。
      // Restore this case and add FREE to Mode/WheellegEvent (plus a binding) to re-enable it.
      //
      // case FREE:
      //   this->wheel_motor_[0]->Relax();
      //   this->wheel_motor_[1]->Relax();
      //   for (int i = 0; i < 4; i++)
      //   {
      //     dmmotor_cmd_[i].mode = Motor::ControlMode::MODE_MIT;
      //     dmmotor_cmd_[i].position = 0.0f;
      //     dmmotor_cmd_[i].velocity = 0.0f;
      //     dmmotor_cmd_[i].kp = 0.0f;
      //     dmmotor_cmd_[i].kd = 0.0f;
      //     dmmotor_cmd_[i].torque = 0.0f;
      //     if (this->hip_motor_[i]->GetFeedback().state == 1)
      //     {
      //       this->hip_motor_[i]->Control(dmmotor_cmd_[i]);
      //     }
      //     else
      //     {
      //       this->hip_motor_[i]->Enable();
      //     }
      //   }
      //   break;

      case STAND:
      case ROTOR:
      {
        bool hip_offline = false;
        for (int i = 0; i < 4; i++)
        {
          if (this->hip_motor_[i]->GetFeedback().state != 1)
          {
            hip_offline = true;
          }
        }

        if (!body_argum_.c620_ready_flag_ or hip_offline or
            (fabsf(leg_argum_[0].theta_before_zero) > 1.57f / 1.5f or
             fabsf(leg_argum_[1].theta_before_zero) > 1.57f / 1.5f) or
            fabsf(body_argum_.pitch_before_zero) > 1.0f)
        {
          this->wheel_motor_[0]->Relax();
          this->wheel_motor_[1]->Relax();
          this->hip_motor_[0]->Disable();
          this->hip_motor_[1]->Disable();
          this->hip_motor_[2]->Disable();
          this->hip_motor_[3]->Disable();
          /* 翻倒 / 关节未使能 / 掉线 → 进入自动起身。 */
          SetMode(RESET);
        }
        else
        {
          for (int i = 0; i < 2; i++)
          {
            this->rmmotor_cmd_[i].torque = wheel_motor_out_[i];
            this->wheel_motor_[i]->Control(rmmotor_cmd_[i]);
          }

          for (int i = 0; i < 4; i++)
          {
            dmmotor_cmd_[i].torque = hip_motor_out_[i];
            dmmotor_cmd_[i].kd = 0.0f;
            hip_motor_[i]->Control(dmmotor_cmd_[i]);
          }
        }

        break;
      }

      /* 翻倒起身的电机下发已注释；翻倒现在直接进 RELAX。
       * 恢复时删掉 #if 0 与 #endif。*/
      case RESET:
        this->wheel_motor_[0]->Relax();
        this->wheel_motor_[1]->Relax();

        /*上电时c620启动较慢 防止关节电机转动轮子导致c620自检失败*/
        if (body_argum_.c620_ready_flag_)
        {
          for (int i = 0; i < 4; i++)
          {
            if (this->hip_motor_[i]->GetFeedback().state == 1)
            {
              dmmotor_cmd_[i].torque = hip_motor_out_[i];
              dmmotor_cmd_[i].kd = 3.0f;
              hip_motor_[i]->Control(dmmotor_cmd_[i]);
            }
            else if (this->hip_motor_[i]->GetFeedback().state == 0)
            {
              this->hip_motor_[i]->Enable();
            }
            else
            {
              this->hip_motor_[i]->ClearError();
            }
          }
          if (fabsf(leg_argum_[0].theta_before_zero) < 0.10f and
              fabsf(leg_argum_[1].theta_before_zero) < 0.10f and
              leg_argum_[0].l0 < 0.17f and leg_argum_[1].l0 < 0.17f and
              body_argum_.pitch_before_zero < 1.0f and
              (this->hip_motor_[0]->GetFeedback().state == 1 and
               this->hip_motor_[1]->GetFeedback().state == 1 and
               this->hip_motor_[2]->GetFeedback().state == 1 and
               this->hip_motor_[3]->GetFeedback().state == 1))
          {
            SetMode(STAND);
          }
        }

        else
        {
          for (int i = 0; i < 4; i++)
          {
            dmmotor_cmd_[i].torque = 0;
            dmmotor_cmd_[i].kd = 3.0f;
            hip_motor_[i]->Disable();
          }
        }

        break;

      case STAIR:
        if (body_argum_.stair_phase == 1)
        {
          /* 阶段二使用 LQR 输出，轮子不再 Relax。 */
          for (int i = 0; i < 2; i++)
          {
            this->rmmotor_cmd_[i].torque = wheel_motor_out_[i];
            this->wheel_motor_[i]->Control(rmmotor_cmd_[i]);
          }
        }
        else
        {
          this->wheel_motor_[0]->Relax();
          this->wheel_motor_[1]->Relax();
        }
        for (int i = 0; i < 4; i++)
        {
          if (this->hip_motor_[i]->GetFeedback().state == 1)
          {
            dmmotor_cmd_[i].torque = hip_motor_out_[i];
            dmmotor_cmd_[i].kd = (body_argum_.stair_phase == 1) ? 0.0f : 3.0f;
            hip_motor_[i]->Control(dmmotor_cmd_[i]);
          }
          else if (this->hip_motor_[i]->GetFeedback().state == 0)
          {
            this->hip_motor_[i]->Enable();
          }
          else
          {
            this->hip_motor_[i]->ClearError();
          }
        }
        break;

      /* 跳跃模式下发轮和关节电机命令。 */
      case JUMP:
        for (int i = 0; i < 2; i++)
        {
          this->rmmotor_cmd_[i].torque = wheel_motor_out_[i];
          this->wheel_motor_[i]->Control(rmmotor_cmd_[i]);
        }

        for (int i = 0; i < 4; i++)
        {
          if (this->hip_motor_[i]->GetFeedback().state == 1)
          {
            dmmotor_cmd_[i].torque = hip_motor_out_[i];
            hip_motor_[i]->Control(dmmotor_cmd_[i]);
          }
          else if (this->hip_motor_[i]->GetFeedback().state == 0)
          {
            this->hip_motor_[i]->Enable();
          }
          else
          {
            this->hip_motor_[i]->ClearError();
          }
        }

        break;

      default:
        break;
    }
  }

  /**
   * @brief 按步骤轮流绘制客户端 UI，由 52 ms 周期的定时任务调用。
   *        Draw the client UI step by step in turn; called by the timer task with a
   *        period of 52 ms.
   */
  void InitUi()
  {
    const uint16_t id = referee_->GetRobotID();
    const uint16_t client = referee_->GetClientID(id);
    Referee::UIFigureOp ADD_OP = Referee::UIFigureOp::UI_OP_MODIFY;
    if (this->ui_dyn_step_ % 20 == 0)
    {
      ADD_OP = Referee::UIFigureOp::UI_OP_ADD;
      ui_dyn_step_ = 0;
    }

    switch (ui_step_)
    {
      case 0:
      {
        const char* mode_str = "RELX";
        switch (current_mode_)
        {
          case Mode::RELAX:
            mode_str = "RELX";
            break;
          case Mode::RESET:
            mode_str = "REST";
            break;
          case Mode::ROTOR:
            mode_str = "ROTO";
            break;
          case Mode::STAND:
            mode_str = "FOLW";
            break;
          case Mode::JUMP:
            mode_str = "JUMP";
            break;
          case Mode::STAIR:
            mode_str = "STAI";
            break;
          default:
            break;
        }
        if (current_mode_ != last_ui_mode_ or ADD_OP == Referee::UIFigureOp::UI_OP_ADD)
        {
          Referee::UICharacter char_fig{};
          referee_->FillCharacter(char_fig, "WM", ADD_OP, UI_LAYER_CHASSIS,
                                  Referee::UIColor::UI_COLOR_CYAN, 27, 2, 1345, 764,
                                  mode_str);
          referee_->SendUICharacter(id, client, char_fig);
          last_ui_mode_ = current_mode_;
        }
        break;
      }
      case 1:
      {
        uint16_t dot_x = static_cast<uint16_t>(1920 / 2 + 260 * sinf(body_argum_.yaw_));
        uint16_t dot_y = static_cast<uint16_t>(1080 / 2 + 260 * cosf(body_argum_.yaw_));
        Referee::UIFigure fig{};
        referee_->FillCircle(fig, "WY", ADD_OP, UI_LAYER_CHASSIS,
                             Referee::UIColor::UI_COLOR_CYAN, 7, dot_x, dot_y, 20);
        referee_->SendUIFigure(id, client, fig);
        break;
      }
      case 2:
      {
        constexpr uint16_t PIT_LEN = 120;
        uint16_t pit_cx =
            static_cast<uint16_t>(1690 - PIT_LEN * sinf(-body_argum_.pit_ - 1.57f));
        uint16_t pit_cy =
            static_cast<uint16_t>(480 + PIT_LEN * cosf(-body_argum_.pit_ - 1.57f));
        uint16_t pit_x2 =
            static_cast<uint16_t>(1690 + PIT_LEN * sinf(-body_argum_.pit_ - 1.57f));
        uint16_t pit_y2 =
            static_cast<uint16_t>(480 - PIT_LEN * cosf(-body_argum_.pit_ - 1.57f));

        Referee::UIFigure pit_fig{};
        referee_->FillLine(pit_fig, "WP", ADD_OP, UI_LAYER_CHASSIS,
                           Referee::UIColor::UI_COLOR_CYAN, 2, pit_cx, pit_cy, pit_x2,
                           pit_y2);
        referee_->SendUIFigure(id, client, pit_fig);
        break;
      }
      case 3:
      {
        uint16_t leg_x1 = 1690;
        uint16_t leg_y1 = 480;

        float leg_px = leg_argum_[0].l0 * 400;
        uint16_t leg_x2 =
            static_cast<uint16_t>(leg_x1 - leg_px * sinf(leg_argum_[0].theta));
        uint16_t leg_y2 =
            static_cast<uint16_t>(leg_y1 - leg_px * cosf(leg_argum_[0].theta));

        Referee::UIFigure leg_fig{};
        referee_->FillLine(leg_fig, "WL", ADD_OP, UI_LAYER_CHASSIS,
                           Referee::UIColor::UI_COLOR_ORANGE, 3, leg_x1, leg_y1, leg_x2,
                           leg_y2);
        referee_->SendUIFigure(id, client, leg_fig);

        break;
      }
      case 4:
      {
        uint16_t leg_x3 = 1700;
        uint16_t leg_y3 = 480;
        float leg_px1 = leg_argum_[1].l0 * 400;
        uint16_t leg_x4 =
            static_cast<uint16_t>(leg_x3 - leg_px1 * sinf(leg_argum_[1].theta));
        uint16_t leg_y4 =
            static_cast<uint16_t>(leg_y3 - leg_px1 * cosf(leg_argum_[1].theta));

        Referee::UIFigure leg_fig{};
        referee_->FillLine(leg_fig, "WR", ADD_OP, UI_LAYER_CHASSIS,
                           Referee::UIColor::UI_COLOR_GREEN, 3, leg_x3, leg_y3, leg_x4,
                           leg_y4);
        referee_->SendUIFigure(id, client, leg_fig);

        break;
      }
      case 5:
      {
        if (ADD_OP == Referee::UIFigureOp::UI_OP_ADD)
        {
          Referee::UIFigure line_fig{};
          referee_->FillLine(line_fig, "WSL", ADD_OP, UI_LAYER_CHASSIS,
                             Referee::UIColor::UI_COLOR_CYAN, 1, 0, 0, 560, 500);
          referee_->SendUIFigure(id, client, line_fig);
        }
        break;
      }
      case 6:
      {
        if (ADD_OP == Referee::UIFigureOp::UI_OP_ADD)
        {
          Referee::UIFigure line_fig{};
          referee_->FillLine(line_fig, "WSR", ADD_OP, UI_LAYER_CHASSIS,
                             Referee::UIColor::UI_COLOR_CYAN, 1, 1920, 0, 1360, 500);
          referee_->SendUIFigure(id, client, line_fig);
        }
        break;
      }
      case 7:
      {
        Referee::UIFigure spfig{};
        Referee::UIColor cap_state = Referee::UIColor::UI_COLOR_CYAN;
        if (body_argum_.cap_energy < 0.6f)
        {
          cap_state = Referee::UIColor::UI_COLOR_YELLOW;
        }
        if (body_argum_.cap_energy < 0.3f)
        {
          cap_state = Referee::UIColor::UI_COLOR_ORANGE;
        }

        referee_->FillLine(spfig, "SP", ADD_OP, UI_LAYER_CHASSIS, cap_state, 20, 400, 200,
                           static_cast<uint16_t>(400 + 1120 * body_argum_.cap_energy),
                           200);
        referee_->SendUIFigure(id, client, spfig);
        this->ui_dyn_step_ = (this->ui_dyn_step_ + 1) % 20;
      }
      default:
        break;
    }

    this->ui_step_ = (this->ui_step_ + 1) % 8;
  }

  /**
   * @brief 获取底盘事件处理器。
   *        Get the chassis event handler.
   *
   * @return 事件处理器的引用。
   *         Reference to the event handler.
   */
  LibXR::Event& GetEvent() { return event_handler_; }

  /**
   * @brief 事件处理函数，按 `WheellegEvent` 切换模式。
   *        Event handler that switches the mode according to `WheellegEvent`.
   *
   * @param event_id 触发的事件 ID。
   *                 Triggered event ID.
   */
  void EventHandler(uint32_t event_id)
  {
    switch (static_cast<WheellegEvent>(event_id))
    {
      case WheellegEvent::SET_MODE_RELAX:
        SetMode(Mode::RELAX);
        break;
      case WheellegEvent::SET_MODE_STAND:
        SetMode(Mode::STAND);
        break;
      case WheellegEvent::SET_MODE_ROTOR:
        SetMode(Mode::ROTOR);
        break;
      case WheellegEvent::SET_MODE_RESET:
        SetMode(Mode::RESET);
        break;
      /* 仅允许从站立模式触发跳跃。 */
      case WheellegEvent::SET_MODE_JUMP:
        if (current_mode_ != Mode::STAND)
        {
          break;
        }
        SetMode(Mode::JUMP);
        break;
      default:
        break;
    }
  }

  /**
   * @brief 切换运行模式；从 RELAX 或 RESET 进入其他模式时复位 PID、解算器和目标状态。
   *        Switch the run mode; entering another mode from RELAX or RESET resets the
   *        PIDs, the solvers and the target state.
   *
   * @param mode 目标模式。
   *             Target mode.
   */
  void SetMode(Mode mode)
  {

    if (mode == current_mode_)
    {
      return;
    }
    if (mode == STAND or mode == ROTOR)
    {
      this->event_handler_.Active(Wheellegmode::NOW_MODE_MOVE);
    }
    if (mode == RESET)
    {
      this->num++;
      this->event_handler_.Active(Wheellegmode::NOW_MODE_RESET);
    }
    if ((current_mode_ == RELAX or current_mode_ == RESET) and mode != RELAX)
    {
      vmc_left_->Reset();
      vmc_right_->Reset();
      leglength_pid_right_.Reset();
      leglength_pid_left_.Reset();
      theta_pid_left_.Reset();
      theta_pid_right_.Reset();
      roll_pid_.Reset();
      body_argum_.target_dot_x = 0.0f;
      body_argum_.xhat = 0.0f;
      body_argum_.x_dot_hat = 0.0f;
      leg_argum_[0].target_delta_l0 = 0.0f;
      leg_argum_[1].target_delta_l0 = 0.0f;
      body_argum_.stair_phase = 0;
      body_argum_.leg_change_time = 0;
    }
    if (mode == JUMP)
    {
      body_argum_.jump_start_time = LibXR::Timebase::GetMicroseconds();
    }
    if (mode == STAIR)
    {
      theta_pid_left_.Reset();
      theta_pid_right_.Reset();
    }
    leg_argum_[0].target_theta = leg_argum_[0].theta_before_zero;
    leg_argum_[1].target_theta = leg_argum_[1].theta_before_zero;
    current_mode_ = mode;
  }

  /**
   * @brief 获取超级电容能量比例。
   *        Get the supercapacitor energy ratio.
   *
   * @return `SuperPower::GetCapEnergy()` 的值，`superpower_` 为空时为 0。
   *         The value of `SuperPower::GetCapEnergy()`, 0 when `superpower_` is null.
   */
  float GetCapEnergy()
  {
    if (superpower_ != nullptr)
    {
      return superpower_->GetCapEnergy();
    }
    return 0;
  }

  /**
   * @brief 按轮速推算的偏航角速度和陀螺仪的偏差融合轮速与 IMU 加速度预测。
   *        Fuse wheel speed and acceleration prediction using yaw-rate disagreement.
   */
  float AdaptFilter(float wz, float gyro_z, float speed, float accl, float dt)
  {
    adaptfilter_argum_.xhatminus = adaptfilter_argum_.xhat + accl * dt;
    adaptfilter_argum_.error = fabs(wz - gyro_z);
    // The gain is already saturated at 2 rad/s; cap the input to avoid expf overflow.
    const float ERROR = std::min(adaptfilter_argum_.error, 2.0f);
    adaptfilter_argum_.k1 = std::clamp(3.3626e-10f * expf(11.0f * ERROR), 0.0f, 1.0f);
    adaptfilter_argum_.xhat =
        speed + adaptfilter_argum_.k1 * (adaptfilter_argum_.xhatminus - speed);
    return adaptfilter_argum_.xhat;
  }

  /**
   * @brief 把角度归一化到 [-pi, pi]。
   *        Normalize an angle to [-pi, pi].
   *
   * @param angle 输入角度，单位 rad。
   *              Input angle in rad.
   * @return 归一化后的角度。
   *         The normalized angle.
   */
  float RangeAnglePI(float angle)
  {
    while (angle > static_cast<float>(LibXR::PI))
    {
      angle -= static_cast<float>(LibXR::TWO_PI);
    }
    while (angle < -static_cast<float>(LibXR::PI))
    {
      angle += static_cast<float>(LibXR::TWO_PI);
    }
    return angle;
  }

  /**
   * @brief 以不超过 `max_step` 的步长从 `current` 向 `target` 逼近。
   *        Approach `target` from `current` with a step of at most `max_step`.
   *
   * @param current 当前值
   *                Current value.
   * @param target 目标值
   *               Target value.
   * @param max_step 最大步长
   *                 Maximum step.
   * @return 逼近一步后的值。
   *         The value after one step.
   */
  float RampTowards(float current, float target, float max_step)
  {
    float diff = target - current;
    if (diff > max_step)
    {
      return current + max_step;
    }
    if (diff < -max_step)
    {
      return current - max_step;
    }
    return target;
  }

  /**
   * @brief `current` 与 `target` 的差超过 `max_step` 时返回 `current - max_step`，
   *        否则返回 target。
   *        Return `current - max_step` when the difference between `current` and `target`
   *        exceeds `max_step`, otherwise return `target`.
   *
   * @param current 当前值
   *                Current value.
   * @param target 目标值
   *               Target value.
   * @param max_step 最大步长
   *                 Maximum step.
   * @return 计算结果
   *         The result.
   */
  float RampBack(float current, float target, float max_step)
  {
    float diff = fabsf(target - current);
    if (diff > max_step)
    {
      return current - max_step;
    }
    return target;
  }

  /**
   * @brief `current` 与 `target` 的差超过 `max_step` 时返回 `current + max_step`，
   *        否则返回 target。
   *        Return `current + max_step` when the difference between `current` and `target`
   *        exceeds `max_step`, otherwise return `target`.
   *
   * @param current 当前值
   *                Current value.
   * @param target 目标值
   *               Target value.
   * @param max_step 最大步长
   *                 Maximum step.
   * @return 计算结果
   *         The result.
   */
  float RampForaward(float current, float target, float max_step)
  {
    float diff = fabsf(target - current);
    if (diff > max_step)
    {
      return current + max_step;
    }
    return target;
  }

 private:
  float CalculateLegLengthPidLeft(float target, float feedback, float feedback_rate, float dt)
  {
    leglength_pid_out_left_ =
        leglength_pid_left_.Calculate(target, feedback, feedback_rate, dt);
    return leglength_pid_out_left_;
  }

  float CalculateLegLengthPidRight(float target, float feedback, float feedback_rate, float dt)
  {
    leglength_pid_out_right_ =
        leglength_pid_right_.Calculate(target, feedback, feedback_rate, dt);
    return leglength_pid_out_right_;
  }

  WheellegParam param_;
  Mode current_mode_ = RELAX;
  LibXR::Event event_handler_;

  LegVmc* vmc_left_;
  LegVmc* vmc_right_;
  LibXR::PID<float> leglength_pid_left_;
  LibXR::PID<float> leglength_pid_right_;
  LibXR::PID<float> theta_pid_left_;
  LibXR::PID<float> theta_pid_right_;
  LibXR::PID<float> roll_pid_;
  float tor1_, tor2_;
  float error_[2];

  struct
  {
    float single_x_dot;  /* 单侧轮速 */
    float phi1_, phi4_;                                     /*关节角度*/
    float omega1_, omega4_;                                 /*关节角速度*/
    float l0, d_l0;                                         /*腿长*/
    float theta, d_theta;  /* LQR 用的虚拟腿角和角速度 */
    float theta_before_zero;  /* VMC 几何和原模式阈值使用的腿角 */
    float tw, tp;                                           /*控制力矩*/
    float tw_dbg_[6];  /* 调试：轮力矩分项[移动/yaw/θ/dθ/pit+gyro/总] */
    float x_dot_pred, tw_adapt;  /* 防打滑 */
    float tw_yaw_lim, tp_yaw_lim, tw_s_lim, tp_s_lim;       /* 速度输出限制 */
    float f0, fn, f1;  /* 支持力正解 */
    float spring_force;                                     /*弹簧推力*/
    bool onground_flag_ = false;                            /*离地标志*/
    uint8_t airborne_count_ = 0;  /* 单腿离地防抖计数，范围 0～5 */
    float t1, t2;                                           /*关节输出*/
    float target_delta_l0, delta_l0 = 0, delta_tp, delta_f; /* 部分过渡项 */
    float target_theta;  /* 恢复模式腿角 */
  } leg_argum_[2];

  struct
  {
    /* 机体状态 */
    float yaw_, pit_, gyro_;
    float pitch_before_zero;  /* 起身、跳跃和保护阈值使用的原俯仰坐标 */
    float theta_k_offset_, pit_k_offset_;
    float roll_out;
    float target_dot_x;
    float s_k_offset = 0.0f;  /* xhat 的零点读数，单位 m */
    float target_x = 0.0f;  /* 校正坐标系内的目标位移 */
    float xhat = 0, x_dot_hat = 0;
    float x_dot = 0.0f;
    float expspeed = 0.0f;
    uint16_t limit_power = 0;
    /*旋转相关*/
    float wz = 0.0f;
    float target_yaw = 0.0f, target_yaw_dot = 0.0f;
    uint8_t yaw_switch_time = 0;
    bool yaw_switch_flag = false;
    /*离地相关*/
    bool stair_ready_flag = false; /*准备上台阶的标志*/
    uint16_t leg_change_time = 0;  /*腿长变换时间*/
    uint32_t jump_start_time = 0;
    uint32_t jump_time = 0;
    /*K反馈系数矩阵*/
    std::array<float, 40> lqr_k{};
    float est_power = 0.0f;
    bool c620_ready_flag_ = false;
    uint8_t stair_phase = 0;
    float cap_energy = 0.0f;
  } body_argum_;

  struct
  {
    float k1 = 0.0f;
    float error = 0.0f;
    float xhat = 0.0f;
    float xhatminus = 0.0f;
  } adaptfilter_argum_;

  /* ToF 测距结果（CAN 0x600） */
  static constexpr uint32_t TOF_CAN_ID = 0x600U;
  LibXR::CAN* tof_can_ = nullptr;
  LibXR::CAN::Callback tof_rx_cb_;
  volatile float tof_distance_m_ = 0.0f;   /*距离，单位 m，来自 data[0..3] float32 小端*/
  volatile uint16_t tof_distance_mm_ = 0;  /*距离，单位 mm，来自 data[4..5] uint16 小端*/
  volatile uint32_t tof_rx_count_ = 0;     /*收到的 0x600 帧计数，长时间不变说明没收到*/
  volatile uint32_t tof_last_id_ = 0;      /*最近一帧的 ID，便于确认帧类型*/

  static void OnTofRxStatic(bool in_isr, Wheelleg* self,
                            const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);
    if (self != nullptr)
    {
      self->OnTofRx(pack);
    }
  }

  void OnTofRx(const LibXR::CAN::ClassicPack& pack)
  {
    /* 只认标准帧 0x600，DLC 至少 6 */
    if (pack.id != TOF_CAN_ID or pack.dlc < 6)
    {
      return;
    }

    /* data[0..3]：float32 距离，小端，单位 m */
    uint32_t raw_m = static_cast<uint32_t>(pack.data[0]) |
                     (static_cast<uint32_t>(pack.data[1]) << 8) |
                     (static_cast<uint32_t>(pack.data[2]) << 16) |
                     (static_cast<uint32_t>(pack.data[3]) << 24);
    float m = 0.0f;
    memcpy(&m, &raw_m, sizeof(m));

    /* data[4..5]：uint16 距离，小端，单位 mm */
    uint16_t mm = static_cast<uint16_t>(static_cast<uint16_t>(pack.data[4]) |
                                        (static_cast<uint16_t>(pack.data[5]) << 8));

    this->tof_distance_m_ = m;
    this->tof_distance_mm_ = mm;
    this->tof_rx_count_++;
    this->tof_last_id_ = pack.id;
  }

  std::array<DMMotor*, 4> hip_motor_;
  std::array<RMMotor*, 2> wheel_motor_;
  std::array<float, 4> hip_motor_out_ = {0, 0, 0, 0};
  std::array<float, 2> wheel_motor_out_ = {0, 0};

  Motor::MotorCmd dmmotor_cmd_[4]{};
  Motor::MotorCmd rmmotor_cmd_[2]{};

  CMD::ChassisCMD chassis_cmd_;
  CMD* cmd_;
  Referee* referee_;
  SuperPower* superpower_;
  Euler eulr_ = {};
  Vector3 gyro_ = {};
  Vector3 accl_ = {};

  uint64_t now_ = 0;
  uint64_t last_wakeup_ = 0;
  float dt_ = 0.0f;

  uint64_t wheel_online_start_time_ = 0;
  uint16_t ui_step_ = 0;
  uint32_t ui_dyn_step_ = 0;
  Mode last_ui_mode_ = RELAX;

  LibXR::Mutex mutex_;
  const char* chassis_cmd_topic_name_ = nullptr;
  bool position_feedback_enabled_ = false;  /* STAND 且遥控杆回中时启用位置反馈 */
  LibXR::Thread thread_;
  uint64_t num=0;
};
