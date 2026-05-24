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
#include "module_key.h"

#define custom_robot_HEAD 0XA5
#define custom_robot_DATA_LENGTH 30

static uint32_t hc05_last_time = 0;
static uint32_t hc05_interval = 0;   // 两次发送间隔(ms)

static attitude_t *gimba_IMU_data; // 云台IMU数据
static DJIMotorInstance *pitch_motor;
static DJIMotorInstance *yaw_motor;
static HC05 *hc05_msg;
static HC05 *hc05_msg_7;
// static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
// static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等
static float speed_forward;
static float rotate_compensator;
static DMMotorInstance *steering_motor_1,*steering_motor_2,*steering_motor_4,*steering_motor_5;

static int16_t temp1, temp2,temp3,temp4,temp5,temp6,temp7;
uint16_t motor_rawtemp[7];
uint8_t temp[30];  // 确保已定义此数组
static uint8_t count = 0;
static float motor_test_180[7]; 
static float K_d_pitch = 0.05f; // 阻尼系数，可调
float k_d_3510 = 0.005f;
float damping_2 = 0;
GravityCompensationData gravity_comp_data;
DampedOutputData damped_output_data;


float angle_t[6];
static float kg_f[6] = {0,0,0,0,0,0};
static float theta_offset_t[6];
static float offset_angle;
static float angle_test;

static KeyInstance key1,key2; // key
static KeyFlagState key1_state,key2_state;

static int key_flag_short_1 = 0;
static int key_flag_long_1 = 0;
static int key_flag_double_1 = 0;

static int key_flag_short_2 = 0;
static int key_flag_long_2 = 0;
static int key_flag_double_2 = 0;
static int key_count_1 = 0;
static int key_count_2 = 0;
static uint16_t motor_2006_reverse_flag = 200; 

//4670 
static float gravity_vector[3] = {0, 0, -9.81};  // 重力加速度9.81 m/s
 DH_Parameters    dh1 = {0, 0.05, 0 , PI/2};  // 第一个关节
  DH_Parameters   dh2 = {0, -0.02,0.16, 0};        
  DH_Parameters   dh3 = {-PI/2, 0, 0, -PI/2};       
DH_Parameters  dh4 = {0, 0, 0, PI/2};       

// 关节角度（由编码器提供）
// 连杆偏移量
// 连杆长度
// 连杆扭转角度


// 机械臂连杆的质量和重心位置
// 第二个关节
// 第三个关节
Link link1 = {1.0, 0.16, 0.12};  // 第一个连杆，质量1kg，长度1m，重心到关节的距离0.
Link link2 = {0.8, 0.08, 0.05};  // 第二个连杆，质量1kg，长度1m，重心到关节的距离0.
Link link3 = {0.6, 0.08, 0.05};  // 第三个连杆，质量1kg，长度1m，重心到关节的距离0
Link link4 = {0.6, 0.07, 0.04};  // 第三个连杆，质量1kg，长度1m，重心到关节的距离0
float T1[4][4], T2[4][4], T3[4][4],T4[4][4];
    // 计算旋转矩阵和位移矩阵
float moment1, moment2, moment3,moment4;
void DH_Transform(DH_Parameters dh, double T[4][4]) {
double cos_theta = cos(dh.theta);
double sin_theta = sin(dh.theta);
double cos_alpha = cos(dh.alpha);
double sin_alpha = sin(dh.alpha);
// DH变换矩阵计算
    T[0][0] = cos_theta;
    T[0][1] = -sin_theta * cos_alpha;
    T[0][2] = sin_theta * sin_alpha;
    T[0][3] = dh.a * cos_theta;
    T[1][0] = sin_theta;
    T[1][1] = cos_theta * cos_alpha;
    T[1][2] = -cos_theta * sin_alpha;
    T[1][3] = dh.a * sin_theta;
    T[2][0] = 0;
    T[2][1] = sin_alpha;
    T[2][2] = cos_alpha;
    T[2][3] = dh.d;
    T[3][0] = 0;
    T[3][1] = 0;
    T[3][2] = 0;
    T[3][3] = 1;
}

// 计算每个关节的重力矩（考虑后续连杆的影响）
void calculate_gravity_moment(Link link, double T[4][4], double gravity_vector[3],float *moment)
{// 重力矢量
double cg[3] = {link.cg, 0, 0}; // 连杆的重心位置，假设沿X轴
// 计算每个关节的重力矩： 力矩 = r x F
double r[3] = {T[0][3] + cg[0], T[1][3] + cg[1], T[2][3] + cg[2]}; // 连杆的重
    *moment = r[0] * gravity_vector[1] - r[1] * gravity_vector[0];  // 使用2D叉积简
// 累加总力矩
    //*total_moment += *moment;
}
// 


float angle_offset_change( float ecd ,float ecd_zero, float ecd_max) 
{
    float diff = ecd - ecd_zero;
    if (diff > ecd_max / 2) diff -= ecd_max;
    else if (diff < -ecd_max / 2) diff += ecd_max;

    float angle = (float)diff * 2 * PI / (float)ecd_max;
    return angle;
}

float ecd_remap_to_center(float ecd, float center_ecd, float ecd_max) 
{
    // 1. 计算输入值相对于中心点的差值（环形）
    float diff = ecd - center_ecd;
    
    // 2. 处理环形溢出，将差值限制在[-ecd_max/2, ecd_max/2]
    if (diff > ecd_max / 2) {
        diff -= ecd_max;
    } else if (diff < -ecd_max / 2) {
        diff += ecd_max;
    }
    
    // 3. 将差值映射到0-8192范围（中心点4096对应差值0）
    float output = diff + ecd_max / 2;
    
    // 4. 确保输出值在0-8192范围内（处理边界误差）
    if (output < 0) output = 0;
    if (output > ecd_max) output = ecd_max;
    
    return output;
}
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

int16_t get_djmotor_ecd(DJIMotorInstance *motor)
{
    return motor->measure.ecd;
}
int16_t get_dmmotor_ecd(DMMotorInstance *motor)
{
    uint16_t position_ecd =  float_to_uint(motor->measure.position,DM_P_MIN,DM_P_MAX,16);
    return position_ecd;

}
void convert_to_hex_and_store(uint16_t value1,uint16_t value2,uint16_t value3,uint16_t value4,uint16_t value5,uint16_t value6,uint16_t value7,uint8_t temp[30]) {
    // 将16位数值拆分成两个8位字节存储
    temp[0] = (value1 >> 8) & 0xFF;  // 高8位
    temp[1] = value1 & 0xFF;         // 低8位
    temp[2] = (value2 >> 8) & 0xFF;  // 高8位
    temp[3] = value2 & 0xFF;         // 低8位
    temp[4] = (value3 >> 8) & 0xFF;  // 高8位
    temp[5] = value3 & 0xFF;         // 低8位
    temp[6] = (value4 >> 8) & 0xFF;  // 高8位
    temp[7] = value4 & 0xFF;         // 低8位
    temp[8] = (value5 >> 8) & 0xFF;  // 高8位
    temp[9] = value5 & 0xFF;         // 低8位
    temp[10] = (value6 >> 8) & 0xFF;  // 高8位
    temp[11] = value6 & 0xFF;         // 低8位
    temp[12] = (value7 >> 8) & 0xFF;  // 高8位
    temp[13] = value7 & 0xFF;         // 低8位


    // 填充其余字节为0
    for(int i = 14; i < 30; i++) {
        temp[i] = 0x00;
    }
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
void calculate_gravity_compensation(float angles[MAX_AXES], float Kg[MAX_AXES], float theta_offset[MAX_AXES], int num_axes) {
    // 从 motor[5] 到 motor[0] 计算重力补偿
    for (int i = num_axes - 1; i >= 0; i--) {  // 逆向循环
        gravity_comp_data.gravity_torques[i] = 0.0f;
        
        // 从 motor[i] 
        offset_angle = angles[i] + theta_offset[i];
        float gravity_torques_max = Kg[i]  * 2;
       gravity_comp_data.gravity_torques[i] = Kg[i] * cosf(offset_angle);
       /* if(fabs( Kg[i] ) >=fabs(gravity_torques_max * cosf(offset_angle)) )
            gravity_comp_data.gravity_torques[i] = Kg[i] * cosf(offset_angle);
        else 
        {
            if( cosf(offset_angle)> 0)
            gravity_comp_data.gravity_torques[i] = Kg[i] ;
            else if(cosf(offset_angle) < 0)
            gravity_comp_data.gravity_torques[i] = -1*Kg[i] ;
        }
            */
    }
}
void GimbalInit()
{
    hc05_msg= HC05Init(&huart10);
    //hc05_msg_7 = HC07Init(&huart7);
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源
    
    key_init_config_t key_config_1 = {
        .GPIO = GPIOE,
        .GPIO_PIN = GPIO_PIN_9,
        .Press_Level = GPIO_PIN_SET};
    Key_Init(&key1, &key_config_1);
    key_init_config_t key_config_2 = {
        .GPIO = GPIOE,
        .GPIO_PIN = GPIO_PIN_13,
        .Press_Level = GPIO_PIN_SET};
    Key_Init(&key2, &key_config_2);
    
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 4,
        },
        .controller_param_init_config = {
            .current_PID = {
                .Kp = 10, // 50
                .Ki = 0.1, // 200
                .Kd = 1,
                .Output_LPF_RC = 0.005,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement | PID_OutputFilter,
                .IntegralLimit = 3000,
                .MaxOut = 10000,
                .MaxOut_ = -10000
            },

            //.other_angle_feedback_ptr = &gravity_comp_data,
            //.other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2], //&rotate_compensator,
            // .speed_feedforward_ptr = &chassis_fetch_data.real_wz
            //.current_feedforward_ptr =  &gravity_comp_data,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .motor_type = GM6020};

    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
        },   
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10, // 10
                .Ki = 0.1,
                .Kd = 0.05,
                .Derivative_LPF_RC = 0.2,
                .Output_LPF_RC = 0.13,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 150,
                .MaxOut = 50,
                .MaxOut_ = -150
            },
            .speed_PID = {
                .Kp = 20,  // 50
                .Ki = 0.5, // 350
                .Kd = 0.1,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2500,
                .MaxOut = 7000,
                .MaxOut_ = -7000
            },
            //.other_angle_feedback_ptr = &gimba_IMU_data->Pitch,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            //.other_speed_feedback_ptr = (&gimba_IMU_data->Gyro[0]),
            //.speed_feedforward_ptr = &speed_forward,
        },
        .controller_setting_init_config = {
        .angle_feedback_source = MOTOR_FEED,
        .speed_feedback_source = MOTOR_FEED,
        .outer_loop_type = SPEED_LOOP,
        .close_loop_type = ANGLE_LOOP | SPEED_LOOP,       
     },
        .motor_type = GM6020,
    };
      Motor_Init_Config_s steering_motor_config_1 = {
        .can_init_config.can_handle = &hcan2,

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
             .feedforward=1,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM3510,
    };
      Motor_Init_Config_s steering_motor_config_2 = {
        .can_init_config.can_handle = &hcan2,

        .controller_param_init_config = {
             .speed_PID = {
                .Kp = 0,//0.18,  // 50
                .Ki = 0,//0.0008, // 350
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 0.1,
                .MaxOut = 0.2,
                .MaxOut_ = -0.2,
                .DeadBand = 0.1
            },


            .feedforward=-1,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP ,
        },

        .motor_type =  DM3510,
    };
      Motor_Init_Config_s steering_motor_config_4 = {
        .can_init_config.can_handle = &hcan2,

        .controller_param_init_config = {
            .angle_PID={
                .Kp = 0.01,
                .Ki = 0, // 0.013
                .Kd = 0,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 0,
                .DeadBand = 0.001,
            },
            .feedforward=4,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
        },

        .motor_type =  DM3510,
    };
      Motor_Init_Config_s steering_motor_config_5 = {
        .can_init_config.can_handle = &hcan2,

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
            .feedforward=0,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },
        

        .motor_type =  DM3510,
    };

   steering_motor_config_1.can_init_config.tx_id = 0x01;
   steering_motor_config_1.can_init_config.rx_id = 0x05;
   steering_motor_config_1.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
   steering_motor_1 = DMMotorInit(&steering_motor_config_1);

   steering_motor_config_2.can_init_config.tx_id = 0x02;
   steering_motor_config_2.can_init_config.rx_id = 0x06;
   steering_motor_config_2.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
   steering_motor_2 = DMMotorInit(&steering_motor_config_2);

   steering_motor_config_4.can_init_config.tx_id = 0x03;
   steering_motor_config_4.can_init_config.rx_id = 0x07;
   steering_motor_config_4.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
   steering_motor_4 = DMMotorInit(&steering_motor_config_4);

    steering_motor_config_5.can_init_config.tx_id = 0x04;
   steering_motor_config_5.can_init_config.rx_id = 0x08;
   steering_motor_config_5.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
   steering_motor_5 = DMMotorInit(&steering_motor_config_5);

    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
     yaw_motor = DJIMotorInit(&yaw_config);
    pitch_motor = DJIMotorInit(&pitch_config);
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
     // 关节角度（由编码器提供）
// 连杆偏移量 d
// 连杆长度 a
// 连杆扭转角度 
        static int flag_init = 0;
    if(flag_init < 10 )
        {
            flag_init ++ ;
            //ChassisInit();
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_2);
       }

    damped_output_data.damped_torques[1] = -steering_motor_2->measure.velocity * k_d_3510;

    //angle_offset_change((float)steering_motor_4->measure.position,-0.46495,PI2);
    //angle_t[4] = steering_motor_4->measure.position;
    angle_t[4] = angle_offset_change((float)steering_motor_4->measure.position,-0.46495,PI2);
    angle_t[1] = steering_motor_1->measure.position;

    angle_t[0] = angle_offset_change((float)yaw_motor->measure.ecd,4670,8192);
    angle_test  =  angle_t[0] *180 /PI;
    calculate_gravity_compensation(angle_t,kg_f,theta_offset_t,6);
    gravity_comp_data.gravity_torques[1] =0;
    /*
    dh1.alpha = angle_t[0];
    dh2.alpha = angle_t[1];
    dh4.alpha = angle_t[4] + PI;
*/
    // 计算变换矩阵
    /*
    DH_Transform(dh1, T1);
    DH_Transform(dh2, T2);
    DH_Transform(dh3, T3);
    DH_Transform(dh4, T4);
    // 计算每个关节的重力矩
    calculate_gravity_moment(link3, T3, gravity_vector, &moment3);
    calculate_gravity_moment(link2, T2, gravity_vector, &moment2);
    calculate_gravity_moment(link1, T1, gravity_vector, &moment1);
    calculate_gravity_moment(link4, T4, gravity_vector, &moment4);
    */
    motor_rawtemp[0] = (uint16_t)ecd_remap_to_center((float)pitch_motor->measure.ecd,1332 ,8192);
    motor_rawtemp[1] = (uint16_t)ecd_remap_to_center((float)yaw_motor->measure.ecd,5270,8192);
    motor_rawtemp[2] = get_dmmotor_ecd(steering_motor_1);
    motor_rawtemp[3] = get_dmmotor_ecd(steering_motor_2);
    motor_rawtemp[4] = get_dmmotor_ecd(steering_motor_4);
    motor_rawtemp[5] = get_dmmotor_ecd(steering_motor_5);
    motor_rawtemp[6] = motor_2006_reverse_flag;

    motor_test_180[0] = motor_rawtemp[0] / 8192.0f * 360 - 180;
    motor_test_180[1] = motor_rawtemp[1] / 8192.0f * 360 - 180;
    motor_test_180[2] = uint_to_float(motor_rawtemp[2],-PI,PI,16) / PI * 180;
    motor_test_180[3] = uint_to_float(motor_rawtemp[3],-PI,PI,16) / PI *180;
    motor_test_180[4] = uint_to_float(motor_rawtemp[4],-PI,PI,16) / PI *180;
    motor_test_180[5] = uint_to_float(motor_rawtemp[5],-PI,PI,16) / PI *180;



    //motor_rawtemp[6]= get_dmmotor_ecd(steering_motor_);

    //convert_to_hex_and_store(temp1,temp2,temp3,temp4,temp5,temp6,temp7, temp);  // 或 convert_to_hex_string_and_store(temp1, temp);
    convert_16bit_to_bytesarray(motor_rawtemp,temp);
    uint32_t nows = HAL_GetTick();

    if(nows - hc05_last_time >=34)
    {
        hc05_interval = nows - hc05_last_time;  // 记录间隔
        hc05_last_time = nows;

        HC05_SendData(temp,30);
        //HC07_SendData(temp,30);
    }

    /*按键扫描*/
    
        Key_Scan(&key1);
        Key_Scan(&key2);
        /*
  if((key1.Key_Short_Press[0]==1 || key1.Key_Long_Press[0]==1) &&(key2.Key_Short_Press[0] == 0) && (key2.Key_Long_Press[0] == 0)) 
  {
       motor_2006_reverse_flag = 3; 

  }
  else if((key2.Key_Short_Press[0]==1 || key2.Key_Long_Press[0]==1) &&(key1.Key_Short_Press[0] == 0) && (key1.Key_Long_Press[0] == 0))
  {
       motor_2006_reverse_flag = 1; 
  }
  else{
    motor_2006_reverse_flag = 2;
  }
  */
        
    if (key1.Key_Short_Press[0])
    {
        key_flag_short_1++;
        if((key_count_1 - key_count_2)<=6)
            key_count_1 ++;
    }
    else if(key1.Key_Long_Press[0])
    {
        if((key_count_1 - key_count_2)<=6)
             key_count_1+=2;
    }
    else if (key1.Key_Repeat_Press)
    {
        key_flag_double_1++;
    }


    if (key2.Key_Short_Press[0])
    {
        key2_state.key_flag_short++;
        if((key_count_2 - key_count_1)<=6)
            key_count_2++;
    }
    else if(key2.Key_Long_Press[0])
    {
        if((key_count_2 - key_count_1)<=6)
        key_count_2+=2;
    }
    else if (key2.Key_Repeat_Press)
    {
        key2_state.key_flag_double++;
    }
    motor_2006_reverse_flag = (key_count_1 - key_count_2 + 200);

    // 获取云台控制数据
    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    // SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
    // change_spd_ford();
    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref 

    
        DJIMotorEnable(pitch_motor);
        DJIMotorEnable(yaw_motor);
        DMMotorEnable(steering_motor_1);
        DMMotorEnable(steering_motor_2);
        DMMotorEnable(steering_motor_4);
        DMMotorEnable(steering_motor_5);

       DJIMotorSetRef(yaw_motor,gravity_comp_data.gravity_torques[0]);  // 期望力矩对应电流值
        
       DJIMotorSetRef(pitch_motor, -K_d_pitch * pitch_motor->measure.speed_aps);

        static float vel_filt_2 = 0;
        float alpha = 0.05f; 
        float vel = steering_motor_2->measure.velocity;
          vel_filt_2 = alpha * vel + (1-alpha) * vel_filt_2;

        // 死区
        if (fabs(vel_filt_2) < 0.05f) vel_filt_2 = 0;

        // 放大阻尼
                static float ramp = 0;
        ramp += 0.0001; // 每循环慢慢加
        if (ramp > k_d_3510) ramp = k_d_3510;
             damping_2  = -k_d_3510 * 1.0f  * vel_filt_2;
        //DMMotorSetRef(steering_motor_2, damping_2);

      //  DMMotorSetRef(steering_motor_2, -k_d_3510 *steering_motor_2->measure.velocity);
        //DMMotorSetRef(steering_motor_2, 0);

    // switch (gimbal_cmd_recv.gimbal_mode)
    // {
    // // 停止
    // case GIMBAL_ZERO_FORCE:
    //     // DJIMotorStop(yaw_motor);
    //     DJIMotorStop(pitch_motor);
    //     break;
    // // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    // case GIMBAL_GYRO_MODE: // 后续只保留此模式
    //     // DJIMotorEnable(yaw_motor);
    //     DJIMotorEnable(pitch_motor);
    //     // DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
    //     // DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
    //     DJIMotorChangeFeed(pitch_motor, ANGLE_LOOP, OTHER_FEED);
    //     DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, OTHER_FEED);
    //     // DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
    //     DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch);
    //     break;
    // // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    // case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
    //     // DJIMotorEnable(yaw_motor);
    //     DJIMotorEnable(pitch_motor);
    //     // DJIMotorChangeFeed(yaw_motor, ANGLE_LOOP, OTHER_FEED);
    //     // DJIMotorChangeFeed(yaw_motor, SPEED_LOOP, OTHER_FEED);
    //     DJIMotorOuterLoop(pitch_motor, SPEED_LOOP);
    //     DJIMotorChangeFeed(pitch_motor, SPEED_LOOP, MOTOR_FEED);
    //     // DJIMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw); // yaw和pitch会在robot_cmd中处理好多圈和单圈
    //     DJIMotorSetRef(pitch_motor, gimbal_cmd_recv.pitch_v);
    //     break;
    // case GIMBAL_DEBUG_MODE:
    //     // DJIMotorStop(yaw_motor);
    //     //yaw_motor->stop_flag = MOTOR_DEBUG;
    //     break;
    // case GIMBAL_NAV_MODE:
        
    //     break;
    // default:
    //     break;
    // }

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