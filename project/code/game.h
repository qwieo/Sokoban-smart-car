

/**
 * @file game.h
 * @brief 关卡编号、运行阶段与运动目标声明。
 * @details Idle 等待地图，Explore/Feedback 收集识别，Upload 规划推箱，
 * Start_push 等待执行完成，Completed 切换关卡或结束任务。
 * @note 现有 Game_level/Game_phase 在本头文件中定义，沿用工程链接方式。
 */
#ifndef __GAME_H__
#define __GAME_H__
extern float auto_target_y;
extern float auto_target_x;
extern float target_angle;

enum {
	Game1=1,
	Game2,
	Game3
}Game_level;

enum {
	Idle=0,
	Explore,
	Feedback,
	Upload,
	Start_push,
	Completed
}Game_phase;

#endif