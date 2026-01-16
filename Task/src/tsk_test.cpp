/**
 ******************************************************************************
 * @file           : tsk_test.cpp
 * @brief          :
 *   拨弹测试台：DM2325 单发（π/4=1/8圈）+ 串级PID + 上电正转撞限位置零 + 卡弹检测自动解卡
 *   + 2×M3508 摩擦轮（软启动，校准阶段强制停止）
 *   + DR16 遥控控制（参考靶车代码的 UART ReceiveToIdle DMA 用法）
 *
 * 控制映射：
 * - 左拨杆：
 *   UP      : 开摩擦轮 + 允许拨弹
 *   MIDDLE  : 只开摩擦轮
 *   DOWN    : 全关（摩擦轮停、拨弹禁用）
 * - 右拨杆：
 *   随意的跳变事件：触发单发一次
 ******************************************************************************
 */

#include "dvc_motor.hpp"
#include "dvc_remotecontrol.hpp"
#include "alg_pid.hpp"
#include "drv_can.h"
#include "drv_uart.h"
#include "cmsis_os.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* ==================== DR16 ==================== */
static Dr16RemoteControl dr16(0.05f);

/* DR16 一帧为 18 字节；drv_uart 使用 ReceiveToIdle，Size 可能是 18 或 36(两帧拼接)等
 * 因为 Dr16RemoteControl::receiveRxDataFromISR 只保存指针不校验长度，
 * 所以这里取“最后 18 字节”作为最新一帧，保证稳健。
 */
static void dr16RxCallback(uint8_t *buffer, uint16_t length)
{
    if (buffer == nullptr) {
        return;
    }
    if (length < 18) {
        return;
    }

    const uint8_t *latestFrame = buffer + (length - 18);
    dr16.receiveRxDataFromISR(latestFrame);
}

/* ==================== 单发参数（8 弹位） ==================== */
static constexpr fp32 revStep  = 0.125f; // 1/8 圈 = π/4
static constexpr fp32 revEps   = 0.010f; // 到位圈数误差
static constexpr fp32 speedEps = 0.6f;   // 到位速度阈值 rad/s

/* ==================== 上电校准零点（正转撞限位） ==================== */
static constexpr fp32 calibTorque        = +20.0f; // openloopControl控制值
static constexpr fp32 calibSpeedTh       = 0.4f;   // “卡住”速度阈值
static constexpr uint32_t calibHoldTicks = 200;    // 200ms@1kHz
static fp32 zero_angle                   = 0.0f;

/* ==================== 卡弹检测与解卡 ==================== */
static constexpr fp32 jamSpeedTh       = 0.4f;
static constexpr fp32 jamTorqueRatioTh = 0.85f;
static constexpr uint32_t jamHoldTicks = 120;

static constexpr fp32 unjamTorque    = -1.2f; // 解卡反转
static constexpr uint32_t unjamTicks = 80;

/* ==================== 摩擦轮（3508） ==================== */
static constexpr fp32 fricTargetSpeed = 600.0f;
static constexpr fp32 fricRampStep    = 30.0f;

/* ==================== 2006 串级 PID ==================== */
static CascadePID::PIDParam feederOuterParam = {
    .Kp = 8.0f, .Ki = 0.0f, .Kd = 0.0f,
    .outputLimit    = 20.0f, // 外环输出：目标角速度 rad/s
    .intergralLimit = 0.0f};

static CascadePID::PIDParam feederInnerParam = {
    .Kp = 0.35f, .Ki = 0.0f, .Kd = 0.0f,
    .outputLimit    = 5.0f, // 内环输出：扭矩 Nm（应 <= dm2325Tmax）
    .intergralLimit = 0.0f};

static CascadePID feederCascade(feederOuterParam, feederInnerParam);

/* ==================== 3508 PID ==================== */
static SimplePID::PIDParam pid3508Param = {
    .Kp = 40.0f, .Ki = 5.0f, .Kd = 0.0f, .outputLimit = 8000.0f, .intergralLimit = 2000.0f};

static SimplePID pid3508L(SimplePID::PID_POSITION, pid3508Param);
static SimplePID pid3508R(SimplePID::PID_POSITION, pid3508Param);

/* ==================== 电机对象 ==================== */
/* 注意：dm2325Tmax 必须与你达妙助手里 TMAX 配置一致 */

static MotorM2006 motor2006(7, &feederCascade, 0, 1);
static MotorM3508 motor3508L(6, &pid3508L, 0, 1);
static MotorM3508 motor3508R(7, &pid3508R, 0, 1);

/* ==================== 状态机 ==================== */
enum ShootState : uint8_t {
    stateCalibrating = 0,
    stateIdle,
    stateFeeding,
    stateUnjamming
};

static ShootState shootState = stateCalibrating;

/* ==================== 运行变量==================== */
static fp32 feederTargetRev = 0.0f;
static fp32 fricCmdSpeed    = 0.0f;

static bool frictionOn    = false;
static bool feederEnabled = false;

static uint32_t calibCounter = 0;
static uint32_t jamCounter   = 0;
static uint32_t unjamCounter = 0;

static fp32 lastTorqueCmd = 0.0f;

extern "C" void can1RxCallback(can_rx_message_t *msg);

/* ==================== FreeRTOS Task ==================== */
extern "C" void test_task(void *argument)
{
    CAN_Init(&hcan1, can1RxCallback);

    /* 参考靶车：rxDataLimit 设为 36，避免偶发两帧拼接时丢失；回调取最后18字节 */
    UART_Init(&huart3, dr16RxCallback, 36);

    TickType_t last = xTaskGetTickCount();

    while (1) {

        /* 更新拨杆/按键跳变事件（建议每个控制周期只调用一次） */
        dr16.updateEvent();

        /* 掉线保护：100ms 未更新就认为断连（dvc_remotecontrol.cpp 内部判定） */
        bool isDr16Connected = dr16.isDr16RemoteControlConnected();
        if (!isDr16Connected) {
            frictionOn    = false;
            feederEnabled = false;
        } else {
            auto leftSwitch = dr16.getLeftSwitchStatus();
            if (leftSwitch == Dr16RemoteControl::SWITCH_ERROR) {
                leftSwitch = Dr16RemoteControl::SWITCH_DOWN;
            }
            frictionOn    = (leftSwitch != Dr16RemoteControl::SWITCH_DOWN);
            feederEnabled = (leftSwitch == Dr16RemoteControl::SWITCH_UP);
        }

        bool singleShotTrigger = false;
        if (isDr16Connected) {
            singleShotTrigger =
                (dr16.getRightSwitchEvent() == Dr16RemoteControl::SWITCH_TOGGLE_MIDDLE_DOWN ||
                 dr16.getRightSwitchEvent() == Dr16RemoteControl::SWITCH_TOGGLE_UP_MIDDLE ||
                 dr16.getRightSwitchEvent() == Dr16RemoteControl::SWITCH_TOGGLE_MIDDLE_UP ||
                 dr16.getRightSwitchEvent() == Dr16RemoteControl::SWITCH_TOGGLE_DOWN_MIDDLE);
        }

        /* ==================== 摩擦轮软启动（校准阶段强制停止） ==================== */
        fp32 fricTarget = 0.0f;
        if (shootState != stateCalibrating) {
            fricTarget = frictionOn ? fricTargetSpeed : 0.0f;
        }

        if (fricCmdSpeed < fricTarget) {
            fricCmdSpeed += fricRampStep;
            if (fricCmdSpeed > fricTarget) fricCmdSpeed = fricTarget;
        } else if (fricCmdSpeed > fricTarget) {
            fricCmdSpeed -= fricRampStep;
            if (fricCmdSpeed < fricTarget) fricCmdSpeed = fricTarget;
        }

        motor3508L.angularVelocityClosedloopControl(+fricCmdSpeed);
        motor3508R.angularVelocityClosedloopControl(-fricCmdSpeed);

        /* ==================== 2325 状态机 ==================== */
        switch (shootState) {

            case stateCalibrating: {
                /* 上电校准：正转推限位；摩擦轮目标已强制为0 */
                motor2006.openloopControl(calibTorque);
                lastTorqueCmd = calibTorque;

                fp32 currentSpeed = motor2006.getCurrentAngularVelocity();
                if (fabsf(currentSpeed) < calibSpeedTh)
                    calibCounter++;
                else
                    calibCounter = 0;

                /* 连续低速 -> 撞限位 -> 置零 */
                if (calibCounter >= calibHoldTicks) {
                    //zero_angle = motor2006.getCurrentAngle();
                    motor2006.resetCurrentRevolutionsToZero();
                    feederTargetRev = 0.0f;

                    calibCounter = 0;
                    jamCounter   = 0;
                    unjamCounter = 0;

                    shootState = stateIdle;
                }
            } break;

            case stateIdle: {
                jamCounter    = 0;
                lastTorqueCmd = 0.0f;

                /* 未允许拨弹或摩擦轮未开：拨弹轮停止 */
                if (!feederEnabled || !frictionOn) {
                    motor2006.openloopControl(0.0f);
                    break;
                }

                /* 单发触发：目标加 1/8 圈（供弹方向为正） */
                if (singleShotTrigger) {
                    feederTargetRev += (+revStep);
                    shootState = stateFeeding;
                } else {
                    motor2006.openloopControl(0.0f);
                }
            } break;

            case stateFeeding: {
                /* 串级闭环：输入目标圈数，输出扭矩指令 */
                fp32 torqueCmd = motor2006.revolutionsClosedloopControl(feederTargetRev);
                lastTorqueCmd  = torqueCmd;

                fp32 currentRev   = motor2006.getCurrentRevolutions();
                fp32 currentSpeed = motor2006.getCurrentAngularVelocity();
                fp32 revError     = feederTargetRev - currentRev;

                /* 到位判定：位置误差小 + 速度低 */
                if (fabsf(revError) < revEps && fabsf(currentSpeed) < speedEps) {
                    shootState = stateIdle;
                    jamCounter = 0;
                    break;
                }

                /* 卡弹检测：低速 + 扭矩指令接近上限（近似） */
                bool jamCond = (fabsf(currentSpeed) < jamSpeedTh) &&
                               (fabsf(lastTorqueCmd) > (jamTorqueRatioTh * feederInnerParam.outputLimit));

                if (jamCond)
                    jamCounter++;
                else
                    jamCounter = 0;

                if (jamCounter >= jamHoldTicks) {
                    jamCounter   = 0;
                    unjamCounter = 0;
                    shootState   = stateUnjamming;
                }
            } break;

            case stateUnjamming:
            default: {
                /* 解卡：反向推一段时间，再回去继续完成这发 */
                motor2006.openloopControl(unjamTorque);
                lastTorqueCmd = unjamTorque;

                unjamCounter++;
                if (unjamCounter >= unjamTicks) {
                    unjamCounter = 0;
                    shootState   = stateFeeding;
                }
            } break;
        }

        /* ==================== CAN 发送 ==================== */

        /* 2006 独立发送 */
        {
            uint32_t mb2006;
            HAL_CAN_AddTxMessage(
                &hcan1,
                motor2006.getMotorControlHeader(),
                motor2006.getMotorControlData(),
                &mb2006);
        }

        /* 两个 3508 合并发送（依赖 operator+ 的实现：同一帧装入两个电机电流） */
        {
            auto combined3508 = motor3508L + motor3508R;
            uint32_t mb3508;
            HAL_CAN_AddTxMessage(
                &hcan1,
                combined3508.getMotorControlHeader(),
                combined3508.getMotorControlData(),
                &mb3508);
        }

        vTaskDelayUntil(&last, 1); // 1ms 控制周期
    }
}

/* CAN 接收回调：更新电机反馈 */
extern "C" void can1RxCallback(can_rx_message_t *msg)
{
    motor2006.decodeCanRxMessageFromISR(msg);
    motor3508L.decodeCanRxMessageFromISR(msg);
    motor3508R.decodeCanRxMessageFromISR(msg);
}
