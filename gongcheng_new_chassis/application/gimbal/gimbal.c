#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "hc05.h"
#include "dmmotor.h"
#include "crc_ref.h"
#include "referee_UI.h"
#include "remote_control.h"

#define custom_robot_HEAD 0XA5
#define custom_robot_DATA_LENGTH 30

static uint32_t hc05_last_time = 0;
static uint32_t hc05_interval = 0;   // 两次发送间隔(ms)

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *pitch_motor;
static DJIMotorInstance *yaw_motor;
static HC05 *hc05_msg;
// static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
// static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
static float speed_forward;
static float rotate_compensator;
static DMMotorInstance *steering_motor_3;
uint16_t temp1,temp2;
uint8_t temp[12]; 
static uint8_t count = 0;

uint16_t get_pitch_motor_ecd(void)
{
    return pitch_motor->measure.ecd;
}
uint16_t get_yaw_motor_ecd(void)
{
    return yaw_motor->measure.ecd;
}
uint16_t get_3_motor_ecd(void)
{
    return 2000*steering_motor_3->measure.position;
}
void convert_to_hex_and_store(uint16_t value1,uint16_t value2,uint16_t value3,uint16_t value4,uint8_t temp[12]) {
    // 将16位数值拆分成两个8位字节存储
    int i =4;
    temp[0+i] = (value1 >> 8) & 0xFF;  // 高8位
    temp[1+i] = value1 & 0xFF;         // 低8位
    temp[2+i] = (value2 >> 8) & 0xFF;  // 高8位
    temp[3+i] = value2 & 0xFF;         // 低8位
    temp[4+i] = (value3 >> 8) & 0xFF;  // 高8位
    temp[5+i] = value3 & 0xFF;         // 低8位
    temp[6+i] = (value4 >> 8) & 0xFF;  // 高8位
    temp[7+i] = value4 & 0xFF;         // 低8位

 
}

void convert_16bit_to_bytesarray(uint16_t *rawdata, uint8_t *temp)
{
    // 假设 rawdata 是一个指向 uint16_t 数组的指针，且长度已知
    int data_length = 7;  // 计算元素的数量

    // 遍历 rawdata 数组，将每个 16 位数值转换为两个字节并存储到 temp 数组
    for (int i = 0; i < data_length; i++) {
        temp[i * 2] = (rawdata[i] >> 8) & 0xFF;  // 高8位
        temp[i * 2 + 1] = rawdata[i] & 0xFF;     // 低8位
    }

    // 填充其余字节为0，假设 temp 数组大小为 30
    for (int i = data_length * 2; i < 30; i++) {
        temp[i] = 0x00;
    }
}

void GimbalInit()
{
    hc05_msg= HC05Init(&huart10);
    //hc05_msg_7 = HC07Init(&huart7);
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    /*
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 4,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 50, // 50
                .Ki = 0,
                .Kd = 4,  //4
                .DeadBand = 0.05, 
                .Derivative_LPF_RC = 0.003,
                .Output_LPF_RC = 0.02,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
                .MaxOut_ = -500
            },
            .speed_PID = {
                .Kp = 35, // 50
                .Ki = 200, // 200
                .Kd = 70,
                .Output_LPF_RC = 0.005,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit = 3000,
                .MaxOut = 30000,
                .MaxOut_ = -20000
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2], //&rotate_compensator,
            // .speed_feedforward_ptr = &chassis_fetch_data.real_wz
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = SPEED_FEEDFORWARD,
        },
        .motor_type = GM6020};

    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },   
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 34, // 10
                .Ki = 0,
                .Kd = 0.26,
                .Derivative_LPF_RC = 0.2,
                .Output_LPF_RC = 0.13,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 500,
                .MaxOut_ = -500
            },
            .speed_PID = {
                .Kp = 100,  // 50
                .Ki = 350, // 350
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 25000,
                .MaxOut_ = -25000
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
            .speed_feedforward_ptr = &speed_forward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .feedforward_flag = SPEED_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_REVERSE
        },
        .motor_type = GM6020,
    };
      Motor_Init_Config_s steering_motor_config = {
        .can_init_config.can_handle = &hcan1,

        .controller_param_init_config = {
            .angle_PID={
                .Kp = 0,
                .Kp_big=0,
                .Kp_small=0,
                .Ki = 0, // 0.013
                .Kd = 0,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 0,
                .DeadBand = 5,
            },
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM6220,
    };
   steering_motor_config.can_init_config.tx_id = 0x01;
   steering_motor_config.can_init_config.rx_id = 0x05;
   steering_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
   steering_motor_3 = DMMotorInit(&steering_motor_config);
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
     yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
    */
    // chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}
static void change_spd_ford()
{
    if(pitch_motor->motor_controller.angle_PID.Err > 0)
        speed_forward = pitch_motor->motor_controller.angle_PID.Err > 0.5 ? (5 * cos(gimba_IMU_data->Pitch*PI/360) + 10) : 0;
    else
        speed_forward = pitch_motor->motor_controller.angle_PID.Err < -0.5 ? (5 * cos(gimba_IMU_data->Pitch*PI/360) - 10) : 0;
}
/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */

void GimbalTask()
{

    //temp1 = rc_ctrl[0].rc.dial;
    //temp2 =0;
    //convert_to_hex_and_store(temp1,temp2,temp);  // 或 convert_to_hex_string_and_store(temp1, temp);
    temp[0] = gimbal_cmd_recv.motor_claw_state;
    temp[1] = gimbal_cmd_recv.motor_custom_state;
    temp[2] = gimbal_cmd_recv.motor_remote_ctl_1;
    temp[3] = gimbal_cmd_recv.motor_remote_ctl_2;
    //将遥控器摇杆值转为发送temp；
    temp[4] = (gimbal_cmd_recv.remote_l_ >> 8) & 0xFF;  // 高8位
    temp[5] = gimbal_cmd_recv.remote_l_ & 0xFF;         // 低8位
    temp[6] = (gimbal_cmd_recv.remote_l1 >> 8) & 0xFF;  // 高8位
    temp[7] = gimbal_cmd_recv.remote_l1 & 0xFF;         // 低8位
    temp[8] = (gimbal_cmd_recv.remote_r_ >> 8) & 0xFF;  // 高8位
    temp[9] = gimbal_cmd_recv.remote_r_ & 0xFF;         // 低8位
    temp[10] = (gimbal_cmd_recv.remote_r1 >> 8) & 0xFF;  // 高8位
    temp[11] = gimbal_cmd_recv.remote_r1 & 0xFF;         // 低8位

    //convert_to_hex_and_store(gimbal_cmd_recv.remote_l_,gimbal_cmd_recv.remote_l1,gimbal_cmd_recv.remote_r_,gimbal_cmd_recv.remote_r1,temp);
    HC05_SendData(temp,12);
        //HC07_SendData(temp,30);
    


    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    // SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
    // change_spd_ford();
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref 


/*
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        // DJIMotorStop(yaw_motor);
        DJIMotorStop(pitch_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        // DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        // DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        // DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
        // DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        // DJIMotorEnable(yaw_motor);
        DJIMotorEnable(pitch_motor);
        // DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
        // DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
        DJIMotorOuterLoop(pitch_motor, SPEED_LOOP);
        DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, MOTOR_FEED);
        // DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
        DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch_v);
        break;
    case GIMBAL_DEBUG_MODE:
        // DJIMotorStop(yaw_motor);
        //yaw_motor->stop_flag = MOTOR_DEBUG;
        break;
    case GIMBAL_NAV_MODE:
        
        break;
    default:
        break;
    }
*/
    // 在合适的地方添加pitch重力补偿前馈力矩
    // 根据IMU姿态/pitch电机角度反馈计算出当前配重下的重力矩
    // ...
    // DJIMotorStop(yaw_motor);
    // DJIMotorStop(pitch_motor);
    // 设置反馈数据,主要是imu和yaw的ecd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    // gimbal_feedback_data.yaw_motor_single_round_angle = yaw_motor->measure.angle_single_round;

    // 推送消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
    
}