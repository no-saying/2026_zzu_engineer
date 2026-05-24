#include "HC05.h"
#include "bsp_usart.h"
#include "crc_ref.h"
#include "referee_UI.h"

#define HC05_BUFFERSIZE  HC05_DATASIZE+9  // HC05发送和接收数据buffer大小，不得大于256

#define FRAME_HEAD  0XAA    // 帧头
#define custom_robot_HEAD 0XA5
#define custom_robot_DATA_LENGTH 30

#define FRAME_END   0X55    // 帧尾
static HC05 hc05_msg;   // HC05通信数据
static HC05 hc05_msg_7;
static USARTInstance *hc05_usart_instance;    // HC05串口通信实例
static USARTInstance *hc05_usart_instance_7;    // HC05串口通信实例
static uint8_t hc05_init_flag = 0;  // HC05初始化标志位
uint8_t rx_flag = 0;
uint32_t enter_flag = 0;
static uint32_t interrupt_start_time = 0;
static uint32_t interrupt_duration = 0;
static int16_t test;
static uint8_t custom_robot_seq;
static uint16_t CRC16_Check_Sum;

// *hc05_usart_instance串口回调函数
static void HC05RxCallback()
{
    // 记录中断开始时的SysTick值
    interrupt_start_time = SysTick->VAL; // 获取当前SysTick计数值

    uint8_t *rxbuff;
    rxbuff = hc05_usart_instance->recv_buff;
    enter_flag++;   

    // 帧头帧尾判断
     if((rxbuff[3] == FRAME_HEAD||rxbuff[0] == FRAME_HEAD) && (rxbuff[13] == FRAME_END || rxbuff[16] == FRAME_END))
     {
        for(int i = 0; i < HC05_DATASIZE; i++)
            hc05_msg.recv_data[i] = (uint8_t)rxbuff[i+1];
        rx_flag = 1;
        
     }
     else{
        rx_flag = 0;
     }
     test = hc05_msg.recv_data[0]<<8 | hc05_msg.recv_data[1];
    uint32_t interrupt_end_time = SysTick->VAL;
    if (interrupt_end_time <= interrupt_start_time) {
        interrupt_duration = interrupt_start_time - interrupt_end_time;
    } else {
        // 处理计数器溢出情况
        interrupt_duration = interrupt_start_time + (SysTick->LOAD - interrupt_end_time);
    }
    
    return;
}
// HC05串口接收初始化
HC05 *HC05Init(UART_HandleTypeDef *hc05_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = HC05RxCallback;
    conf.usart_handle = hc05_usart_handle;
    conf.recv_buff_size = HC05_BUFFERSIZE;
    hc05_usart_instance = USARTRegister(&conf);

    hc05_init_flag = 1;
    return (HC05*)&hc05_msg;
}

// HC05串口发送函数，一次最多发送HC05_DATASIZE个数据
void HC05_SendData(uint8_t *data, uint8_t data_num)
{

    // 发送数据中加入帧头和帧尾
    hc05_msg.send_data[0] = custom_robot_HEAD;
    hc05_msg.send_data[1] = (uint8_t)(custom_robot_DATA_LENGTH & 0xff);
    hc05_msg.send_data[2] = (uint8_t)(custom_robot_DATA_LENGTH>> 8) & 0xFF;
    hc05_msg.send_data[3] = custom_robot_seq;
    hc05_msg.send_data[4] = Get_CRC8_Check_Sum((uint8_t * )&hc05_msg.send_data, 4, 0xFF);
    hc05_msg.send_data[5] = 0x02;//低八位
    hc05_msg.send_data[6] = 0x03;//高八位

   // for (int i = 0; i < data_num; i++)
     //   hc05_msg.send_data[i+7] = data[i];
    memcpy(&hc05_msg.send_data[7],data,30);

    CRC16_Check_Sum = Get_CRC16_Check_Sum((uint8_t * )&hc05_msg.send_data, 37, 0xFFFF);
    
    hc05_msg.send_data[HC05_BUFFERSIZE - 2] = CRC16_Check_Sum & 0xFF;
    hc05_msg.send_data[HC05_BUFFERSIZE - 1] = (CRC16_Check_Sum >> 8) & 0xFF;;

    // 发送数据
    USARTSend(hc05_usart_instance, hc05_msg.send_data, data_num+9, USART_TRANSFER_DMA); 
    custom_robot_seq++;
}

static void HC07RxCallback()
{

    return;
}
// HC05串口接收初始化
HC05 *HC07Init(UART_HandleTypeDef *hc07_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = HC07RxCallback;
    conf.usart_handle = hc07_usart_handle;
    conf.recv_buff_size = HC05_BUFFERSIZE;
    hc05_usart_instance = USARTRegister(&conf);

    hc05_init_flag = 1;
    return (HC05*)&hc05_msg_7;
}

// HC05串口发送函数，一次最多发送HC05_DATASIZE个数据
void HC07_SendData(uint8_t *data, uint8_t data_num)
{

    // 发送数据中加入帧头和帧尾
    hc05_msg_7.send_data[0] = custom_robot_HEAD;
    hc05_msg_7.send_data[1] = (uint8_t)(custom_robot_DATA_LENGTH & 0xff);
    hc05_msg_7.send_data[2] = (uint8_t)(custom_robot_DATA_LENGTH>> 8) & 0xFF;
    hc05_msg_7.send_data[3] = custom_robot_seq;
    hc05_msg_7.send_data[4] = Get_CRC8_Check_Sum((uint8_t * )&hc05_msg_7.send_data, 4, 0xFF);
    hc05_msg_7.send_data[5] = 0x02;//低八位
    hc05_msg_7.send_data[6] = 0x03;//高八位

   // for (int i = 0; i < data_num; i++)
     //   hc05_msg_7.send_data[i+7] = data[i];
    memcpy(&hc05_msg_7.send_data[7],data,30);

    CRC16_Check_Sum = Get_CRC16_Check_Sum((uint8_t * )&hc05_msg_7.send_data, 37, 0xFFFF);
    
    hc05_msg_7.send_data[HC05_BUFFERSIZE - 2] = CRC16_Check_Sum & 0xFF;
    hc05_msg_7.send_data[HC05_BUFFERSIZE - 1] = (CRC16_Check_Sum >> 8) & 0xFF;;

    // 发送数据
    USARTSend(hc05_usart_instance_7, hc05_msg_7.send_data, data_num+9, USART_TRANSFER_IT); 
    custom_robot_seq++;
}