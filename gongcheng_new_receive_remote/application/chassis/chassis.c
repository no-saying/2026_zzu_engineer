/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为x正方向;横向运动的右侧为y正方向
 *
 * @version 0.1
 * @date 2022-12-04
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "super_cap.h"
#include "message_center.h"
#include "referee_task.h"
#include "controller.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"
#include "gimbal.h"


/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长
#include "can_comm.h"

/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "ins_task.h"

static CANCommInstance *chasiss_can_comm; // 双板通信CAN comm


attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static  Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据

static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI

static SuperCapInstance *cap;                                       // 超级电容
static DMMotorInstance *steering_motor_0,*steering_motor_1, *steering_motor_2, *steering_motor_3, *steering_motor_4,*steering_motor_5;
static float theta_0, theta_1, theta_2, theta_3, theta_4, theta_5,theta_6;
static float vt_2006;
static DJIMotorInstance *motor_2006;
CANComm_Init_Config_s comm_conf ;
GravityCompensationData gravity_comp_data;
float theta_test;
static float remote_ctl_data[6] = {0};
/* 用于自旋变速策略的时间变量 */
// static float t;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */
 float chassis_vx, chassis_vy;     // 将云台系的速度投影到底盘
 float chassis_rv;
static float fb_position_180;

float measure_test;
int16_t count_1th = 0,count_2th = 0,count_3th = 0,count_4th = 0;
int8_t flag_1th = 0,flag_2th = 0,flag_3th = 0,flag_4th = 0;
int count_2006 = 4000;
static float angle_t[6] ={0}; 
static float kg_f[6] = {0,-2,1,0,0,0};
static float theta_offset_t[6] = {0,0.44f,2.2515f,0,0,0};
float offset_angle;

// 2 - -120; theta_offset_t[2] = 120 /180 * pi;  

static float motor_2006_target_angle = 0.0f;
static float motor_2006_target_angle_change=0;
static uint8_t sa_last = 2;
static uint8_t target_inited = 0;
static float motor_2006_target_angle_ref = 0.0f;

static float err = 0;
static float err_1 = 0;
static float zero_offset = -0.36;
static uint8_t claw_flag = 0;
static float remote_ctl_data_two= -0.36;
float angle_offset_change( float angle) 
{
    while (angle > PI)
     {
        angle -= 2 * PI;  // 超过PI时，将其减去2PI
    }
    while (angle < -PI) 
    {
        angle += 2 * PI;  // 小于-PI时，将其加上2PI
    }    return angle;
}

float v_limit(  float v,float max)
{
    if(v > max)
    {
        v = max;
    }
    if(v<-max)
    {
        v= -max;
    }
    return v;
}
 

void calculate_gravity_compensation(float angles[MAX_AXES], float Kg[MAX_AXES], float theta_offset[MAX_AXES], int num_axes) {
    // 从 motor[5] 到 motor[0] 计算重力补偿
    for (int i = num_axes - 1; i >= 0; i--) {  // 逆向循环
        gravity_comp_data.gravity_torques[i] = 0.0f;
        
        // 从 motor[i] 
        offset_angle = angle_offset_change(angles[i] + theta_offset[i]);
            gravity_comp_data.gravity_torques[i] = Kg[i] * cosf(offset_angle);
    }
}

void ChassisInit()
{


      Motor_Init_Config_s chassis_motor_config = {
        .can_init_config.can_handle = &hcan1,

        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 3.0f,
                .Ki = 0.0f,
                .Kd = 0.2f,
                .IntegralLimit = 2000,
                .MaxOut = 3000,     // 位置环输出给速度环，所以这个值表示“目标速度上限”
                .DeadBand = 5.0f,
            },
            /*
            .speed_PID = {
                .Kp = 2, // 4.5
                .Ki = 0,  // 0
                .Kd = 0.02,  // 0
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .DeadBand = 0.15,
                .MaxOut = 8800,
            },
            */
            .current_PID = {
                .Kp = 1.2, // 0.4
                .Ki = 0,   // 0
                .Kd = 0,
                .IntegralLimit = 3000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 10000,
                .DeadBand = 10,
            },

        },
    
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP  |CURRENT_LOOP,

        },
        .motor_type = M2006,
    };

     chassis_motor_config.can_init_config.tx_id = 1;
    chassis_motor_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    motor_2006 = DJIMotorInit(&chassis_motor_config);

    
    Motor_Init_Config_s steering_motor_config_0 = {
        .can_init_config.can_handle = &hcan2,
        
        .controller_param_init_config = {
            .angle_PID={
                .Kp = 25,
                .Kp_big=20,
                .Kp_small=30,
                .Ki = 0.013, // 0.013
                .Kd = 0.3,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 18,
                .DeadBand = 0.002,
                
            },
            .feedforward=7,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM6220,
    };

      Motor_Init_Config_s steering_motor_config_1 = {
        .can_init_config.can_handle = &hcan2,

        .controller_param_init_config = {
            .angle_PID={
                 .Kp = 25,
                .Kp_big=23,
                .Kp_small=30,
                .Ki = 0.013, // 0.013
                .Kd = 0.35,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 16,
                .DeadBand = 0.003,
            },
             .feedforward = 1,

        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM8009,
    };
        Motor_Init_Config_s steering_motor_config_2 = {
        .can_init_config.can_handle = &hcan2,

        .controller_param_init_config = {
            .angle_PID={
                .Kp = 42,
                .Kp_big=47,
                .Kp_small=52,
                .Ki = 0.013,
                .Kd = 0.3,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 16,
                .DeadBand = 0.003,
            },
            .feedforward = 2,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM8009,
    
    };

        Motor_Init_Config_s steering_motor_config_3 = {
        .can_init_config.can_handle = &hcan1,

        .controller_param_init_config = {
            .angle_PID={
                .Kp =30 ,
                .Kp_big=20,
                .Kp_small=40,
                .Ki = 0.020,
                .Kd = 0.3,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 12,
                .DeadBand = 0.003,
            },
            .feedforward = 7,
        },
    
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM6220,
    };
 Motor_Init_Config_s steering_motor_config_4 = {
        .can_init_config.can_handle = &hcan1,

        .controller_param_init_config = {
            .angle_PID={
                .Kp = 40,
                .Kp_big=30,
                .Kp_small= 50,
                .Ki = 0.020,
                .Kd = 0.3,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 10,
                .DeadBand = 0.003,
            },
            .feedforward = 4,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM6220,
    };
     Motor_Init_Config_s steering_motor_config_5 = {
        .can_init_config.can_handle = &hcan1,
        .controller_param_init_config = {
            .angle_PID={
                .Kp = 15,//15
                .Kp_big=10,//10
                .Kp_small=24,//24
                .Ki = 0.013,
                .Kd = 0.3,
                .IntegralLimit = 6,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_DerivativeFilter,
                .MaxOut = 8,
                .DeadBand = 0.003,
            },
            .feedforward = 6,
        },

        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },

        .motor_type =  DM6220,
    };

    steering_motor_config_0.can_init_config.tx_id = 0x03;
    steering_motor_config_0.can_init_config.rx_id = 0x08;
    steering_motor_config_0.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    steering_motor_0 = DMMotorInit(&steering_motor_config_0);

    steering_motor_config_1.can_init_config.tx_id = 0x01;
    steering_motor_config_1.can_init_config.rx_id = 0x06;
    steering_motor_config_1.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    steering_motor_1 = DMMotorInit(&steering_motor_config_1);

    steering_motor_config_2.can_init_config.tx_id = 0x02;
    steering_motor_config_2.can_init_config.rx_id = 0x07;
    steering_motor_config_2.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    steering_motor_2 = DMMotorInit(&steering_motor_config_2);
    
    steering_motor_config_3.can_init_config.tx_id = 0x02;
    steering_motor_config_3.can_init_config.rx_id = 0x06;
    steering_motor_config_3.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    steering_motor_3 = DMMotorInit(&steering_motor_config_3);

    steering_motor_config_4.can_init_config.tx_id = 0x03;
    steering_motor_config_4.can_init_config.rx_id = 0x07;
    steering_motor_config_4.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    steering_motor_4 = DMMotorInit(&steering_motor_config_4);

    steering_motor_config_5.can_init_config.tx_id = 0x04;
    steering_motor_config_5.can_init_config.rx_id = 0x08;
    steering_motor_config_5.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    steering_motor_5 = DMMotorInit(&steering_motor_config_5);


    referee_data = UITaskInit(&huart1, &ui_data); // 裁判系统初始化,会同时初始化UI
/*
    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x302, // 超级电容默认接收id
            .rx_id = 0x301, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化
*/
    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD

    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
    };
    chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
    
#endif                                          // CHASSIS_BOARD

#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}

#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
/**
 * @brief 计算每个轮毂电机的输出,正运动学解算
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */

 static float calculate_angle_delta(float new_angle, float old_angle) {
    float delta = new_angle - old_angle;
    
    // 处理角度跨越边界的情况
    if(delta > M_PI) {
        delta -= 2 * M_PI;  // 跨越上边界
    } else if(delta < -M_PI) {
        delta += 2 * M_PI;  // 跨越下边界
    }
    
    return delta;
}

static void MecanumCalculate()
{
    /*
    float theta = atan(1.0 / 1.0);
    if(fabs(chassis_vy) > 100 || fabs(chassis_vx) > 100)
    theta_1= atan2((-chassis_vy),
                (chassis_vx ));
    else{
        theta_1 = 0;
    }
        */
    remote_ctl_data[2] = remote_ctl_data_two +0.36;
    //theta_test = steering_motor_1->measure.position / PI * 180;
        if(remote_data[1] == 3 || remote_data[1] == 0)
        {
                theta_0 = angle_offset_change(angle_offset_change(rec_so_data[0] * 44.0f / 33.0f) +remote_ctl_data[0]);
                theta_1 =angle_offset_change( angle_offset_change(rec_so_data[1] * 44.0f/27.0f) +remote_ctl_data[1] );
                theta_2 = angle_offset_change(rec_so_data[2]+remote_ctl_data[2]);
                theta_3 = angle_offset_change(rec_so_data[3]+remote_ctl_data[3]);
                theta_4 = angle_offset_change(rec_so_data[4]+remote_ctl_data[4]);
                theta_5 = angle_offset_change(rec_so_data[5]+remote_ctl_data[5]);
          
          //err =  (theta_3 - rec_so_data[3] ) / PI *180;
          //err_1 = (theta_3 - steering_motor_3->measure.position) / PI * 180;
                /*
            
                theta_0 = angle_offset_change(rec_so_data[0] * 44.0f / 33.0f);
            theta_1 = angle_offset_change(rec_so_data[1] * 44.0f/27.0f);
                theta_2 = rec_so_data[2];
                theta_3 = rec_so_data[3];
                theta_4 = rec_so_data[4];
                theta_5 = rec_so_data[5];
            */
        }

//遥控器控制大臂
if(remote_data[1] == 1)
{
    remote_ctl_data[0] = theta_0;
    remote_ctl_data[1] = theta_1;
    remote_ctl_data[2] = theta_2;
    remote_ctl_data[3] = theta_3;
    remote_ctl_data[4] = theta_4;
    remote_ctl_data[5] = theta_5;

    if(remote_data[2] == 1 && remote_data[3] == 1)
    {
        remote_ctl_data[1] = angle_offset_change((-remote_joystick_data[1] * REMOTE_TIME) + theta_1);
        remote_ctl_data[2] = angle_offset_change(remote_joystick_data[3] * REMOTE_TIME + theta_2);
    }
    else if(remote_data[2] == 2 && remote_data[3] == 2)
    {
        remote_ctl_data[3] = angle_offset_change(remote_joystick_data[0] * REMOTE_TIME + theta_3);
        remote_ctl_data[4] = angle_offset_change(remote_joystick_data[3] * REMOTE_TIME + theta_4);
    }
    else if(remote_data[2] == 3 && remote_data[3] == 3)
    {
        remote_ctl_data[0] = angle_offset_change(remote_joystick_data[0] * REMOTE_TIME + theta_0);
        remote_ctl_data[5] = angle_offset_change(remote_joystick_data[2] * REMOTE_TIME + theta_5);
    }
    theta_0 = remote_ctl_data[0];
    theta_1 = remote_ctl_data[1];
    theta_2 = remote_ctl_data[2];
    theta_3 = remote_ctl_data[3];
    theta_4 = remote_ctl_data[4];
    theta_5 = remote_ctl_data[5];
    remote_ctl_data_two = remote_ctl_data[2];
    
}
    
    //夹爪 按键
    //if(++claw_flag > 10)
    //{
        if (!target_inited)
        {
            motor_2006_target_angle = motor_2006->measure.total_angle;
            motor_2006_target_angle_ref = motor_2006_target_angle;
            target_inited = 1;
        }
      //  claw_flag = 200;
    //}
    //remote_data[0] --SE 
    if (remote_data[1] == 3 ||remote_data[1] == 0 )
    {
        if(fabs(rec_so_data[6] - 200) <= 6)
        {
            motor_2006_target_angle = M2006_INC_TURN_DEG * (rec_so_data[6] - 200) + motor_2006_target_angle_ref;
        }
        else if(rec_so_data[6] - 200 > 6)
        {
            motor_2006_target_angle = M2006_INC_TURN_DEG * 6 + motor_2006_target_angle_ref;
        }
        else if(rec_so_data[6] - 200 < -6)
        {
            motor_2006_target_angle = M2006_INC_TURN_DEG * (-6) + motor_2006_target_angle_ref;
        }
       // motor_2006_target_angle_change =  motor_2006_target_angle - motor_2006_target_angle_ref;
    }
    //遥控器控制夹爪
    if(remote_data[1] == 1)
    {
         //遥控器拨杆SE
        if (remote_data[0] != sa_last)
        {
            if (remote_data[0] == 1 && fabs(motor_2006_target_angle_ref - motor_2006_target_angle) <= (40.0f * 36 *6))
            {
                motor_2006_target_angle -= M2006_INC_TURN_DEG;
            }
            else if (remote_data[0] == 3)
            {
                motor_2006_target_angle += M2006_INC_TURN_DEG;
            }

            sa_last = remote_data[0];
        }
        
    }
        
}

/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 *
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;



    // 完成功率限制后进行电机参考输入设定
    //DJIMotorSetRef(motor_2006, vt_2006);
    
    DJIMotorSetRef(motor_2006, motor_2006_target_angle );


    DMMotorSetRef(steering_motor_0, theta_0);
    DMMotorSetRef(steering_motor_1, theta_1);
    DMMotorSetRef(steering_motor_2, theta_2);
    DMMotorSetRef(steering_motor_4, theta_4);
    DMMotorSetRef(steering_motor_5, theta_5);
    DMMotorSetRef(steering_motor_3, theta_3);

}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static void EstimateSpeed()
{
    // 根据电机速度和陀螺仪的角速度进行解算,还可以利用加速度计判断是否打滑(如果有)
    // chassis_feedback_data.vx vy wz =
    //  ...
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{

        angle_t[4] = steering_motor_4->measure.position;
        angle_t[2] = steering_motor_2->measure.position;

    calculate_gravity_compensation(angle_t,kg_f,theta_offset_t,6);
    //后续增加没收到消息的处理(双板的情况)
    static int flag_init = 0;
    if(flag_init < 10 )
        {
            flag_init ++ ;
            //ChassisInit();
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_0);
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_1);
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_2);
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_3);
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_4);
            DMMotorSetMode(DM_CMD_MOTOR_MODE,steering_motor_5);
           // chasiss_can_comm = CANCommInit(&comm_conf); // can comm初始化
       }
    
    // 获取新的控制信息

#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chasiss_can_comm);
#endif // CHASSIS_BOARD


    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        /*DJIMotorStop(motor_lf);
        DJIMotorStop(motor_rf);
        DJIMotorStop(motor_lb);
        DJIMotorStop(motor_rb);

        DMMotorStop(steering_motor_lf);
        DMMotorStop(steering_motor_rf);
        DMMotorStop(steering_motor_lb);
        DMMotorStop(steering_motor_rb);*/
        DJIMotorEnable(motor_2006);
      

        DMMotorEnable(steering_motor_1);
        DMMotorEnable(steering_motor_2);
        DMMotorEnable(steering_motor_3);
        DMMotorEnable(steering_motor_4);
        DMMotorEnable(steering_motor_5);
        DMMotorEnable(steering_motor_0);
    }
    else
    { // 正常工作
          DJIMotorEnable(motor_2006);


        DMMotorEnable(steering_motor_1);
        DMMotorEnable(steering_motor_2);
        DMMotorEnable(steering_motor_3);
        DMMotorEnable(steering_motor_4);
        DMMotorEnable(steering_motor_5);
        DMMotorEnable(steering_motor_0);
    }

    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
        //chassis_cmd_recv.wz = 0;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,不单独设置pid,以误差角度平方为速度输出
        // chassis_cmd_recv.wz = -1.5f * chassis_cmd_recv.offset_angle * abs(chassis_cmd_recv.offset_angle);
        //chassis_cmd_recv.wz = 1000;
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;当前wz维持定值,后续增加不规则的变速策略
        //chassis_cmd_recv.wz = 1000;
        break;
    default:
        break;
    }

    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为x,采用右手系(x指向正北时y在正东)
    //static float sin_theta, cos_theta;
    //cos_theta = arm_cos_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    //sin_theta = arm_sin_f32(chassis_cmd_recv.offset_angle * DEGREE_2_RAD);
    // chassis_vx = chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta;
    // chassis_vy = chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
    chassis_vx = chassis_cmd_recv.vx;
    chassis_vy = chassis_cmd_recv.vy;
    chassis_rv = chassis_cmd_recv.rv;

    //vt_2006 = (chassis_cmd_recv.SA -2) * 1000;

    
    chassis_feedback_data.yaw_motor_single_round_angle = 10;
    // 根据控制模式进行正运动学解算,计算底盘输出
    MecanumCalculate();

    // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
    LimitChassisOutput();

    // 根据电机的反馈速度和IMU(如果有)计算真实速度
    EstimateSpeed();

    // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
    // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
    // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
    // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
    // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;

    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chasiss_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}