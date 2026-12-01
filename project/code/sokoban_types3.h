/**
 * @file sokoban_types3.h
 * @brief 第三关栅格坐标、箱目标配对及炸弹容量。
 * @details x 为列、y 为行，容量配置统一来自 sokoban_config.h。
 */
#ifndef SOKOBAN_TYPES3_H
#define SOKOBAN_TYPES3_H

#include <stdint.h>
#include <stdbool.h>
#include "sokoban_config.h"

#define MAX_BOXES3 SOKOBAN_BOX_CAPACITY
#define MAX_BOMBS3 SOKOBAN_LEVEL3_BOMB_CAPACITY

typedef struct {
    int x;
    int y;
} Pos3;

typedef struct {
    char lable; /**< 类别标签；保留既有字段拼写以兼容调用方。 */
    Pos3 box_pos;
    Pos3 target_pos;
} BoxTargetPair3;

#endif
