/**
 * @file sokoban.h
 * @brief 三关推箱规划器的统一应用接口。
 * @details 地图为 12x16 的按行数组，坐标 x 为列、y 为行。
 * 各关复用静态工作区和输出缓冲区，规划、读取及复位必须串行进行。
 */
#ifndef SOKOBAN_H
#define SOKOBAN_H

#include <stdint.h>

#define SOKOBAN_MAP_ROWS 12
#define SOKOBAN_MAP_COLS 16

typedef enum {
    SOKOBAN_LEVEL_1 = 1,
    SOKOBAN_LEVEL_2 = 2,
    SOKOBAN_LEVEL_3 = 3
} SokobanLevelId;

typedef enum {
    SOKOBAN_STAGE_PREPARE = 0,
    SOKOBAN_STAGE_PUSH = 1
} SokobanStage;

/* Run the planner for the requested level and stage.
 * The return value is the level-specific error code, or zero on success. */
/**
 * @brief 为指定关卡及阶段执行同步规划。
 * @param[in] level 关卡 1..3。
 * @param[in] stage PREPARE 生成准备路线，PUSH 生成推箱路线。
 * @param[in,out] map 有效地图；第三关准备阶段可能回写炸墙后的地图。
 * @return 关卡错误码；非法关卡或空地图返回 -1。
 * @note 第一关忽略 stage；第二、三关非 PREPARE 值沿用 PUSH 分支。
 * 第二关无解时可能仅表现为无输出，应同时检查命令及计划模式。
 */
int sokoban_plan(SokobanLevelId level,
                 SokobanStage stage,
                 char map[SOKOBAN_MAP_ROWS][SOKOBAN_MAP_COLS]);

/* Return the null-terminated command buffer produced by the requested stage. */
/**
 * @brief 获取最近一次规划的零终止命令缓冲区。
 * @param[in] level 关卡编号。
 * @param[in] stage 所需输出阶段，第一关忽略此参数。
 * @return 模块持有的缓冲区；非法关卡返回空串，不返回 NULL。
 * @note 不可释放；后续规划或复位可覆盖内容，应用层应只读使用。
 */
char *sokoban_commands(SokobanLevelId level, SokobanStage stage);

/* Apply recognition bytes to the targets collected by the prepare stage. */
/**
 * @brief 将已识别标签按准备阶段生成的目标顺序写回地图。
 * @param[in] level 第二或第三关，其他值不操作。
 * @param[in,out] map 待更新地图，NULL 时不操作。
 * @param[in] vision_stream 至少含 vision_count 个有效字节，NULL 时不操作。
 * @param[in] vision_count 已收到标签数，超过期望数的部分忽略。
 * @note 忽略越界目标坐标；本接口不验证标签字符是否合法。
 */
void sokoban_apply_vision(SokobanLevelId level,
                          char map[SOKOBAN_MAP_ROWS][SOKOBAN_MAP_COLS],
                          const char *vision_stream,
                          uint8_t vision_count);

/* Return the number of recognition targets currently waiting for labels. */
/**
 * @brief 查询准备阶段输出的识别目标数量。
 * @param[in] level 关卡编号。
 * @return 第二、三关的目标数；第一关或非法关卡返回 0。
 */
int sokoban_expected_count(SokobanLevelId level);

/* Return the most recent level-specific error code. */
/**
 * @brief 查询最近一次规划的关卡错误码。
 * @param[in] level 关卡编号。
 * @return 无错误标志为 0，非法关卡为 -1，其他值按各关定义解释。
 */
int sokoban_error(SokobanLevelId level);

/* Clear planner state and all level-owned command/recognition buffers. */
/**
 * @brief 清空指定关卡结果和共享临时工作区。
 * @param[in] level 关卡编号，非法值不操作。
 * @pre 所有关卡均未在执行规划，且待清除的命令已经消费完毕。
 */
void sokoban_reset(SokobanLevelId level);

#endif
