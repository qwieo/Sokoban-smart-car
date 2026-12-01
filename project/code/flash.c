

/**
 * @file flash.c
 * @brief 保存和恢复箱数、位置环增益及加速度触发阈值。
 * @details 使用块 127 的 FLASH_PAGE_7，槽位 0..6 读写布局必须一致；
 * 本模块不提供版本、CRC 或参数有效性检查。
 */
#include "flash.h"
extern uint8  num_box2;
extern uint8 reg_times2;
extern uint8  num_box3;
extern uint8 reg_times3;
extern float ACCEL_LIMIT_TRIGGER_DMPS;
/**
 * @brief 读取七个参数槽，按 2*num_box-1 更新两关识别次数。
 * @pre Flash 已初始化且指定页中含有布局兼容的有效参数。
 * @note 覆盖全局配置，并阻塞延时 100 ms。
 */
void Flash_Read(void)
{

	flash_buffer_clear();	
	flash_read_page_to_buffer(127, FLASH_PAGE_7);
	num_box2	= flash_union_buffer[0].uint8_type;
	X.kp  	=	flash_union_buffer[1].float_type;
	X.kd		=	flash_union_buffer[2].float_type;
	Y.kp		=	flash_union_buffer[3].float_type;
	Y.kd	  =	flash_union_buffer[4].float_type;
	num_box3	= flash_union_buffer[5].uint8_type;
	ACCEL_LIMIT_TRIGGER_DMPS	= flash_union_buffer[6].float_type;
	reg_times2=2*num_box2-1;
	reg_times3=2*num_box3-1;
	system_delay_ms(100);
}

/**
 * @brief 保存全局配置，必要时先擦除固定参数页。
 * @pre Flash 已初始化，调用期间不得并发使用 flash_union_buffer。
 * @note 更新识别次数，包含擦写和 100 ms 延时，供菜单退出后调用。
 */
void Write_Flash(void)
{
	flash_buffer_clear();
	flash_union_buffer[0].uint8_type = num_box2;
	flash_union_buffer[1].float_type = X.kp;
	flash_union_buffer[2].float_type = X.kd;
	flash_union_buffer[3].float_type = Y.kp;
	flash_union_buffer[4].float_type = Y.kd;
	flash_union_buffer[5].uint8_type = num_box3;
	flash_union_buffer[6].float_type = ACCEL_LIMIT_TRIGGER_DMPS;
	reg_times2=2*num_box2-1;
	reg_times3=2*num_box3-1;
	if(flash_check(127, FLASH_PAGE_7)) 
	flash_erase_page(127, FLASH_PAGE_7);
	flash_write_page_from_buffer(127,FLASH_PAGE_7);
	system_delay_ms(100);
}