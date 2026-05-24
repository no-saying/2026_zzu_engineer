#ifndef GIMBAL_H
#define GIMBAL_H


extern float motor1;
extern int mode;
extern int mode1;
/**
 * @brief 初始化云台,会被RobotInit()调用
 * 
 */
void GimbalInit();

/**
 * @brief 云台任务
 * 
 */
void GimbalTask();
//uint16_t receive_data[6];
extern float rec_so_data[7];
extern unsigned char remote_data[12];
extern short int remote_joystick_data[4];
#endif // GIMBAL_H