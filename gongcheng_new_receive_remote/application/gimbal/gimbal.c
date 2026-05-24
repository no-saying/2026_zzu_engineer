#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "hc05.h"
#include "rm_referee.h"
extern  referee_info_t referee_info;			  // 裁判系统数据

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
 static uint8_t error_flag = 0;
static uint16_t temp1;
static uint8_t temp[12];  // 确保已定义此数组
static uint16_t receive_data[7];
uint8_t remote_data[12] = {0}; // 0-motor_claw_state 1-motor_custom_state 2-motor_remote_ctl_1 3-motor_remote_ctl_2
 int16_t remote_joystick_data[4];
float rec_so_data[7] = {0.0f,0.0f,0.0f,0.0f,0.0f,0.0f,200.0f};
static float zero_rec_offset = 0.36;
static uint8_t zero_count = 0;

static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}


uint16_t get_pitch_motor_ecd(void)
{
    return pitch_motor->measure.ecd;
}

void HC05_ParseHexToInteger(referee_info_t* referee_instance, int16_t* output_array, uint8_t array_size) {
    // 确保输出数组足够大以容纳所有转换后的数据
    for (int i = 0; i < array_size && i < 14 / 2; i++) {
        // 低位字节在后，高位字节在前
        uint8_t low_byte = referee_instance->custom_robotInfo.data[2*i+1];
        uint8_t high_byte = referee_instance->custom_robotInfo.data[2*i];
        
        // 组合成16位整数（注意符号扩展）
        output_array[i] = (int16_t)((high_byte << 8) | low_byte);
    }
}

void Remote_ParseHexToInteger(uint8_t * temp, int16_t* output_array, uint8_t array_size) {
    // 确保输出数组足够大以容纳所有转换后的数据
    for (int i = 0; i < array_size ; i++) {
        // 低位字节在后，高位字节在前
        uint8_t low_byte = temp[2*i+5];
        uint8_t high_byte = temp[2*i+4];
        
        // 组合成16位整数（注意符号扩展）
        int16_t output_array_test = ((high_byte << 8) | low_byte) -671;

        if(fabs(output_array_test) < 100)
        {
            output_array[i] = 0;
        }
        else if(output_array_test > 100)
        {
            output_array[i] = output_array_test -100;
        }
        else if(output_array_test < -100)
        {
            output_array[i] = output_array_test +100;
        }
        
    }
}


void HC05_receivetodata(HC05 *hc05_msg,uint8_t *output_array,uint8_t array_size)
{
    for (int i = 0; i < array_size ; i++) {
        output_array[i] = hc05_msg->recv_data[i];
    }
}

void process_data(uint16_t* receive_data, float* rec_so_data) {
    // 使用给定的公式计算 rec_so_data 数组中的值
    if((receive_data[0]==0 && receive_data[1]==0 && receive_data[2] == 0))
    {
        for(int i = 0;i++;i<6)
        rec_so_data[i] = 0; 
        rec_so_data[6] = 200.0f;
    }
    else if((fabs(receive_data[0] * (2.0 * PI / 8192.0f)) - PI) > 1.5 || fabs(((receive_data[1] * (2.0 * PI / 8192.0f)) - PI)) > 1.5  && error_flag == 0)
    {
        rec_so_data[0] = 0;
        receive_data[1] = 0; 
    }
    else
    {
    rec_so_data[0] = (receive_data[0] * (2.0 * PI / 8192.0f)) - PI;
    rec_so_data[1] = -((receive_data[1] * (2.0 * PI / 8192.0f)) - PI);
    rec_so_data[2] = -uint_to_float(receive_data[2], -PI, PI, 16) - zero_rec_offset;
    rec_so_data[3] = uint_to_float(receive_data[3], -PI, PI, 16);
    rec_so_data[4] = uint_to_float(receive_data[4], -PI, PI, 16);
    rec_so_data[5] = uint_to_float(receive_data[5], -PI, PI, 16);
    rec_so_data[6] = receive_data[6];
    error_flag = 1;
    }

}
void GimbalInit()
{
    hc05_msg= HC05Init(&huart10);
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
   /*
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 3, // 50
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
            .can_handle = &hcan2,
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
    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    // SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
    // change_spd_ford();
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref 
    HC05_ParseHexToInteger(&referee_info,(int16_t*)receive_data,7);
    //HC05_receivetodata(hc05_msg,remote_data,12);
    /*
    remote_data[0] = hc05_msg->recv_data[0];
    remote_data[1] = hc05_msg->recv_data[1];
    remote_data[2] = hc05_msg->recv_data[2];
    remote_data[3] = hc05_msg->recv_data[3];
*/
    memcpy(remote_data, hc05_msg->recv_data, sizeof(remote_data));        
    //解算自定义控制器传过来的数据
    process_data(receive_data, rec_so_data);    
    //解算遥控器控制代码
    //remote_joystick_data[0] = 
    Remote_ParseHexToInteger(remote_data,remote_joystick_data,4);
    /*
    if(++ zero_count > 10)
    {
        zero_count = 0;
        if(zero_rec_offset< 0.36)
        {
        zero_rec_offset  = zero_rec_offset + 0.01;
        }
        else
        {
            zero_rec_offset = 0.36;
        }
    }
*/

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