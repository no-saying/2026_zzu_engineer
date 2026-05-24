/**
 * @file rm_referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define RE_RX_BUFFER_SIZE 255u // 裁判系统接收缓冲区大小

static USARTInstance *referee_usart_instance; // 裁判系统串口实例
static DaemonInstance *referee_daemon;		  // 裁判系统守护进程
 referee_info_t referee_info;			  // 裁判系统数据

uint32_t hc05_last_time = 0;
uint32_t hc05_interval_re = 0;   // 两次发送间隔(ms)
uint32_t hc05_interval_callback = 0;

/**
 * @brief  读取裁判数据,中断中读取保证速度
 * @param  buff: 读取到的裁判系统原始数据
 * @retval 是否对正误判断做处理
 * @attention  在此判断帧头和CRC校验,无误再写入数据，不重复判断帧头
 */
static void JudgeReadData(uint8_t *buff, uint16_t len)
{
    uint16_t i = 0;

    while (i < len)
    {
        /* 找帧头 */
        /*if (buff[i] != 0xA5 && buff[i] != 0xA9)
        {
            i++;
            continue;
        }
*/
		if(buff[i] != 0xA5)
		{
            i++;
            continue;
		}
        /* 至少要有完整header */
        if (i + LEN_HEADER > len)
            return;

        /* CRC8验证 */
        if (Verify_CRC8_Check_Sum(&buff[i], LEN_HEADER) != TRUE)
        {
            i++;
            continue;
        }

        /* 解析数据长度 */
        uint16_t data_len = buff[i+1] | (buff[i+2]<<8);

        uint16_t frame_len =
            LEN_HEADER +
            LEN_CMDID +
            data_len +
            LEN_TAIL;

        if (i + frame_len > len)
            return;

        /* CRC16验证 */
        if (Verify_CRC16_Check_Sum(&buff[i], frame_len) != TRUE)
        {
            i++;
            continue;
        }

        /* 获取CMDID */
        referee_info.CmdID =
            buff[i+5] |
            (buff[i+6]<<8);

        uint8_t *data = &buff[i + DATA_Offset];

        switch(referee_info.CmdID)
        {

        case ID_custom_robot_data:
        {
            uint32_t now = HAL_GetTick();
            hc05_interval_re = now - hc05_last_time;
            hc05_last_time = now;
            memcpy(&referee_info.custom_robotInfo,
                   data,	
                   LEN_custom_robot_data_t);
        }
        break;

        case ID_game_state:
            memcpy(&referee_info.GameState,data,LEN_game_state);
        break;

        case ID_game_result:
            memcpy(&referee_info.GameResult,data,LEN_game_result);
        break;

        case ID_game_robot_survivors:
            memcpy(&referee_info.GameRobotHP,data,LEN_game_robot_HP);
        break;

        case ID_event_data:
            memcpy(&referee_info.EventData,data,LEN_event_data);
        break;

        case ID_referee_warning:
            memcpy(&referee_info.RefereeWarning,data,LEN_referee_warning);
        break;

        case ID_dart_info:
            memcpy(&referee_info.DartInfo,data,LEN_dart_info);
        break;

        case ID_game_robot_state:
            memcpy(&referee_info.GameRobotState,data,LEN_game_robot_state);
        break;

        case ID_power_heat_data:
            memcpy(&referee_info.PowerHeatData,data,LEN_power_heat_data);
        break;

        case ID_game_robot_pos:
            memcpy(&referee_info.GameRobotPos,data,LEN_game_robot_pos);
        break;

        case ID_buff_musk:
            memcpy(&referee_info.Buff,data,LEN_buff_musk);
        break;

        case ID_aerial_robot_energy:
            memcpy(&referee_info.AerialRobotEnergy,data,LEN_aerial_robot_energy);
        break;

        case ID_robot_hurt:
            memcpy(&referee_info.RobotHurt,data,LEN_robot_hurt);
        break;

        case ID_shoot_data:
            memcpy(&referee_info.ShootData,data,LEN_shoot_data);
        break;

        case ID_projectile_allowance:
            memcpy(&referee_info.ProjectileAllowance,data,LEN_projectile_allowance);
        break;

        case ID_rfid_status:
            memcpy(&referee_info.RfidStatus,data,LEN_rfid_status);
        break;

        case ID_dart_client_cmd:
            memcpy(&referee_info.DartClientCmd,data,LEN_dart_client_cmd);
        break;

        case ID_ground_robot_position:
            memcpy(&referee_info.GroundRobotPosition,data,LEN_ground_robot_position);
        break;

        case ID_radar_mark_progress:
            memcpy(&referee_info.RadarMarkProgress,data,LEN_radar_mark_progress);
        break;

        case ID_sentry_info:
            memcpy(&referee_info.SentryInfo,data,LEN_sentry_info);
        break;

        case ID_radar_info:
            memcpy(&referee_info.RadarInfo,data,LEN_radar_info);
        break;

        case ID_student_interactive:
            memcpy(&referee_info.ReceiveData,data,LEN_receive_data);
        break;
        }

        /* 跳到下一帧 */
        i += frame_len;
    }
}

/*裁判系统串口接收回调函数,解析数据 */
static void RefereeRxCallback()
{
	//uint32_t now = HAL_GetTick();
	DaemonReload(referee_daemon);
	/* if (hc05_last_time != 0)
    {
        hc05_interval_callback = now - hc05_last_time;  // 更新接收间隔
    }
    hc05_last_time = now;
*/
	JudgeReadData(referee_usart_instance->recv_buff,referee_usart_instance->recv_len);
}
// 裁判系统丢失回调函数,重新初始化裁判系统串口
static void RefereeLostCallback(void *arg)
{
	USARTServiceInit(referee_usart_instance);
	LOGWARNING("[rm_ref] lost referee data");
}

/* 裁判系统通信初始化 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
	USART_Init_Config_s conf;
	conf.module_callback = RefereeRxCallback;
	conf.usart_handle = referee_usart_handle;
	conf.recv_buff_size = RE_RX_BUFFER_SIZE; // mx 255(u8)
	referee_usart_instance = USARTRegister(&conf);

	Daemon_Init_Config_s daemon_conf = {
		.callback = RefereeLostCallback,
		.owner_id = referee_usart_instance,
		.reload_count = 30, // 0.3s没有收到数据,则认为丢失,重启串口接收
	};
	referee_daemon = DaemonRegister(&daemon_conf);

	return &referee_info;
}

/**
 * @brief 裁判系统数据发送函数
 * @param
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
	USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
	osDelay(115);
}
