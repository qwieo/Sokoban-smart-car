

/**
 * @file flash.h
 * @brief 参数持久化接口，页布局和调用前提见 flash.c。
 */
#ifndef _FLASH_H_
#define _FLASH_H_
#include "motor&motion.h"

void Write_Flash(void);
void Flash_Read(void);

#endif