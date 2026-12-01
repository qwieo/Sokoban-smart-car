

/**
 * @file art.c
 * @brief ART 视觉串口初始化、地图解包与接收中断。
 * @details UART1 接收地图、运动目标和阶段标志；UART4 接收识别结果。
 * 接收缓冲区及握手标志由中断更新，主循环消费，调用方需协调访问。
 */
#include "art.h"
char uart_buffer[RAW_DATA_LEN];
uint8_t cmd_buffer[CMD_DATA_LEN];
uint8_t crc_received = 0;
uint8_t calc_crc;

RxState_t rx_state = STATE_WAIT_HEADER;
RxState_t rx_state_rec = STATE_WAIT_HEADER;

volatile uint8_t frame_ready = 0;
volatile uint8_t cmd_received; 

extern	uint16_t	target_x;
extern	uint16_t	target_y;
extern float target_angle;

extern	volatile uint16_t camera_x_raw ;
extern	volatile uint16_t camera_y_raw ;
extern 	volatile uint8_t camera_new_frame;

extern char art1sendvariety;
extern char variety;
extern volatile char art0ack;
extern volatile char regpoint;
extern volatile char level_passed;
extern volatile char back_home;

/** @brief 以 115200 波特率初始化 UART1/UART4，启用优先级为 1 的接收中断。 */
void ART_init(void)
{

	 uart_init (UART_1,115200, UART1_TX_B12, UART1_RX_B13);																					
	 interrupt_set_priority(LPUART1_IRQn, 1);
	 uart_rx_interrupt(UART_1,1);	
	 uart_init (UART_4,115200, UART4_TX_C16, UART4_RX_C17);																						
	 interrupt_set_priority(LPUART4_IRQn, 1);
	 uart_rx_interrupt(UART_4,1);
}

/**
 * @brief 计算初值为 0、多项式为 0x31、高位优先的 CRC-8。
 * @param[in] data 至少包含 length 字节的有效缓冲区。
 * @param[in] length 校验字节数。
 * @return 无最终异或处理的 8 位校验值。
 */
uint8_t cal_crc8(const char *data, uint16_t length)
{
    uint8_t crc = 0x00; 
    const uint8_t POLY = 0x31; 

    for (uint16_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x80)
            {
                crc = (crc << 1) ^ POLY;
            }
            else
            {
                crc <<= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief 查找字符串长度，最多检查 1000 字节。
 * @param[in] arr 有效字符数组，终止符之前的字节必须可读。
 * @return 首个零字节下标；前 1000 字节无零时返回 1000。
 * @warning 不接收实际容量，不能用于不足 1000 字节且未终止的数组。
 */
uint16_t get_length_to_zero(char *arr) 
{
    uint16_t length = 0;
    
    while (length < 1000 && arr[length] != 0) {
        length++;
    }    
    return length;
}

/**
 * @brief 将接收数据按行复制为 12x16 地图。
 * @param[out] map 完整地图存储区，每行不额外追加终止符。
 * @param[in] buffer 已完成接收和校验的连续 192 字节数据。
 */
void update_map_from_uart(char map[12][16], char *buffer) {
    int buf_index = 0;

    for (int i = 0; i < 12; i++) {
        for (int j = 0; j < 16; j++) { 
            
            map[i][j] = buffer[buf_index];
            buf_index++;
        }
        
    }
}

/**
 * @brief UART1 单字节接收状态机，发布地图、坐标和阶段握手标志。
 * @details 地图帧验证 CRC；命令帧按大端解析坐标并清除 cmd_received。
 * @note 在中断上下文执行；命令帧和标志帧没有地图帧的 CRC 校验步骤。
 */
void LPUART1_IRQHandler(void)
{
		static uint8_t temp = 0;
    static uint16_t data_index = 0;
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
        uart_query_byte(UART_1, &temp);
        switch (rx_state)
        {
             case STATE_WAIT_HEADER:
                if (temp == FRAME_HEADER)
                {
                    data_index = 0;
                    rx_state = STATE_RECEIVE_DATA; 
                }
                else if (temp == FRAME_HEADER_CMD)
                {
                    data_index = 0;
                    rx_state = STATE_RECEIVE_CMD_DATA; 
                }
								else if	(temp == FRAME_HEADER_FLAG)
								{
									data_index = 0;
                    rx_state = STATE_RECEIVE_FLAG; 
								}
                break;

            case STATE_RECEIVE_DATA:
                uart_buffer[data_index++] = temp;
                if (data_index >= RAW_DATA_LEN)
                {
                    rx_state = STATE_WAIT_CRC;     
                }
                break;

            case STATE_WAIT_CRC:
                crc_received = temp;
                rx_state = STATE_WAIT_TAIL;        
                break;

            case STATE_WAIT_TAIL:
                if (temp == FRAME_TAIL)
                {
                     calc_crc = cal_crc8(uart_buffer, RAW_DATA_LEN);
                     if(calc_crc == crc_received) { 
                         frame_ready = 1;
                    }
										 else
                    {
                        frame_ready = 0;
                    }
                    
                }
                rx_state = STATE_WAIT_HEADER;
                break;
            case STATE_RECEIVE_CMD_DATA:
                cmd_buffer[data_index++] = temp;
                if (data_index >= CMD_DATA_LEN) 
                {
									rx_state = STATE_WAIT_CMD_TAIL;
                }
                break;

            case STATE_WAIT_CMD_TAIL:
                if (temp == FRAME_TAIL_CMD) 
                {
									

									target_x= ((uint16_t)cmd_buffer[0] << 8) | cmd_buffer[1];
									target_y=((uint16_t)cmd_buffer[2] << 8) | cmd_buffer[3];
									camera_x_raw=((uint16_t)cmd_buffer[4] << 8) | cmd_buffer[5];
									camera_y_raw=((uint16_t)cmd_buffer[6] << 8) | cmd_buffer[7];
									target_angle=(PI/2)*(cmd_buffer[8]-128);
									
                  if (cmd_received == 1)
                  {
										cmd_received = 0;
                  }
									camera_new_frame=1;
                }
                rx_state = STATE_WAIT_HEADER; 
                break;
						case STATE_RECEIVE_FLAG:
								if(temp==196)
								{	
									art0ack=0;
									regpoint=0;
								}
								else if(temp==233)
								regpoint=1;
								else if(temp==247)
								level_passed=1;
								else if(temp==248)
								back_home=1;
								rx_state = STATE_WAIT_FLAG_TAIL;
							 break;
						case STATE_WAIT_FLAG_TAIL:
							 if (temp == FRAME_TAIL_FLAG) 
								rx_state = STATE_WAIT_HEADER; 
							  
						 default:
                rx_state = STATE_WAIT_HEADER;
                break;
        }
    }
        
    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);    
}




/**
 * @brief 处理 UART4 识别接收状态，尾字节匹配后发布 art1sendvariety。
 * @note 当前 WAIT_HEADER 没有 break，会继续进入 RECEIVE_DATA；
 * 此处记录现有流程，不改变协议处理行为。
 */
void LPUART4_IRQHandler(void)
{
    static uint8_t temp = 0;

    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
        uart_query_byte(UART_4, &temp); 

        switch (rx_state_rec)
        {
            case STATE_WAIT_HEADER: 
                if (temp == FRAME_HEAD_REC)
                {
                    rx_state_rec = STATE_RECEIVE_DATA; 
                }
//								else if
//                break;

            case STATE_RECEIVE_DATA: 
                variety = temp;     
                rx_state_rec = STATE_WAIT_TAIL;     
                break;

            case STATE_WAIT_TAIL: 
                if (temp == FRAME_TAIL_REC)
                {
                    art1sendvariety = 1; 
                }
                else
                {
                    art1sendvariety = 0; 
                }
                rx_state_rec = STATE_WAIT_HEADER; 
                break;

            default:
                rx_state_rec = STATE_WAIT_HEADER;
                break;
        }
    }
		
    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);  
}