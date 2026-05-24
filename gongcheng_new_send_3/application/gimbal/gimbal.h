#ifndef GIMBAL_H
#define GIMBAL_H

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

// DH参数结构体
typedef struct {
float theta;   
float d;       
float a;       
float alpha;   
} DH_Parameters;
// 关节角度（由编码器提供）
// 连杆偏移量
// 连杆长度
// 连杆扭转角度

// 机械臂连杆的质量和重心位置
typedef struct {
float m;  // 质量
float l;  // 连杆长度
float cg; // 重心到关节的距离（质量分布中心）
} Link;


#endif // GIMBAL_H