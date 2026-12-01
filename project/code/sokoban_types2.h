/**
 * @file sokoban_types2.h
 * @brief 第二关坐标及带识别标签的动态对象类型。
 * @details x 为列、y 为行；箱子使用大写标签，目标使用对应小写标签。
 */
#ifndef SOKOBAN_TYPES2_H
#define SOKOBAN_TYPES2_H
#include <stdint.h>
#include <stdbool.h>
#include "sokoban_config.h"
#define MAX_BOXES2 SOKOBAN_BOX_CAPACITY
/** @brief 整数栅格坐标；正常地图范围为 x=0..15、y=0..11。 */
typedef struct { int x, y; } Pos2;
/** @brief 标签与坐标组合，标签用于箱子和目标的类别匹配。 */
typedef struct { char label; Pos2 pos; } DynObj2;
#endif
