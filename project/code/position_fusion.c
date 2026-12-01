

/**
 * @file position_fusion.c
 * @brief 将编码器里程计预测和相机位置观测融合为平面位置。
 * @details 预测先行、观测校正随后；首次有效观测建立位置基准。
 * 世界 Y 更新取负号以配合相机图像坐标方向。
 */
#include "position_fusion.h" 
#include <math.h> 
#include <string.h> 
 
/**
 * @brief 清零融合状态，启用相机并设置校正权重和异常观测阈值。
 * @param[out] fusion 状态实例，NULL 时直接返回。
 */
void PositionFusion_Init(PositionFusion_t *fusion) 
{ 
    if (fusion == 0) 
    { 
        return; 
    } 
 
    memset(fusion, 0, sizeof(PositionFusion_t)); 
		fusion->camera_enable = 1; 
    fusion->alpha_normal = 0.707f; 
    fusion->alpha_slip = 1.00f; 
    fusion->slip_threshold = 3.f; 
    fusion->max_camera_jump = 3.0f; 
    fusion->max_reject_count = 3; 
    fusion->initialized = 0; 
} 
 


    float residual_x; 
    float residual_y; 
 
/**
 * @brief 用相机观测校正位置，连续异常达到阈值时重新建立基准。
 * @param[in,out] fusion 非空且已初始化的状态实例。
 * @param[in] camera_x 相机 X 坐标，单位与融合位置一致。
 * @param[in] camera_y 相机 Y 坐标。
 * @return 1 表示已采纳观测，0 表示相机禁用或本次观测被拒绝。
 * @warning 当前实现先读取 camera_enable 再检查指针，调用方不能传 NULL。
 */
uint8_t PositionFusion_CorrectCamera( 
    PositionFusion_t *fusion, 
    int16_t camera_x, 
    int16_t camera_y) 
{ 
	 
		if(!fusion->camera_enable) 
    { 
        return 0; 
    } 
		 
    float measurement_x; 
    float measurement_y; 
 
    float residual_distance; 
 
    float alpha; 
 
    if (fusion == 0) 
    { 
        return 0; 
    } 
 
    measurement_x = (float)camera_x; 
    measurement_y = (float)camera_y; 
 
    if (!fusion->initialized) 
    { 
        fusion->x = measurement_x; 
        fusion->y = measurement_y; 
 
        fusion->reject_count = 0; 
        fusion->initialized = 1; 
 
        return 1; 
    } 
 
    residual_x = measurement_x - fusion->x; 
    residual_y = measurement_y - fusion->y; 
 
    residual_distance = sqrtf( 
        residual_x * residual_x + 
        residual_y * residual_y); 
 
    

    if (residual_distance > fusion->max_camera_jump) 
    { 
        fusion->reject_count++; 
 
        if (fusion->reject_count >= fusion->max_reject_count) 
        { 
            fusion->x = measurement_x; 
            fusion->y = measurement_y; 
 
            fusion->reject_count = 0; 
 
            return 1; 
        } 
 
        return 0; 
    } 
 
    fusion->reject_count = 0; 
 
    if (residual_distance > fusion->slip_threshold) 
    { 
        alpha = fusion->alpha_slip; 
    } 
    else 
    { 
        alpha = fusion->alpha_normal; 
    } 
 
    fusion->x += alpha * residual_x; 
    fusion->y += alpha * residual_y; 
 
    return 1; 
} 
 
 
 
 
/**
 * @brief 将四轮增量转换为车体位移，再旋转到世界坐标系。
 * @param[in,out] fusion 融合状态；NULL 或尚未建立观测基准时不更新位置。
 * @param[in] cnt1 第 1 轮本周期编码器增量。
 * @param[in] cnt2 第 2 轮本周期编码器增量。
 * @param[in] cnt3 第 3 轮本周期编码器增量。
 * @param[in] cnt4 第 4 轮本周期编码器增量。
 * @param[in] gyro 偏航角，弧度；不是角速度。
 * @note 使用 ENCODER_COUNT_PER_PIXEL 和 ODOM_SCALE_X/Y 完成单位换算。
 */
void PositionFusion_UpdateOdometry( 
    PositionFusion_t *fusion, 
    int16_t cnt1, 
    int16_t cnt2, 
    int16_t cnt3, 
    int16_t cnt4, 
    float gyro) 
{ 
    float d1; 
    float d2; 
    float d3; 
    float d4; 
 
    float dx_robot; 
    float dy_robot; 
 
 
    float delta_x_world; 
    float delta_y_world; 
 
    float cos_gyro; 
    float sin_gyro; 
 
    if (fusion == 0) 
    { 
        return; 
    } 
 
    

    d1 = (float)cnt1 / ENCODER_COUNT_PER_PIXEL; 
    d2 = (float)cnt2 / ENCODER_COUNT_PER_PIXEL; 
    d3 = (float)cnt3 / ENCODER_COUNT_PER_PIXEL; 
    d4 = (float)cnt4 / ENCODER_COUNT_PER_PIXEL; 
 
    dy_robot = 
        (d1 + d2 + d3 + d4) * 0.25f; 
 
    dx_robot = 
        (-d1 + d2 - d3 + d4) * 0.25f; 
		 
		dx_robot*=ODOM_SCALE_X; 
		dy_robot*=ODOM_SCALE_Y; 
    cos_gyro = cosf(gyro); 
    sin_gyro = sinf(gyro); 
 
    delta_x_world = 
        dx_robot * cos_gyro - 
        dy_robot * sin_gyro; 
 
    delta_y_world = 
        dx_robot * sin_gyro + 
        dy_robot * cos_gyro; 
				 
				 
		    if (!fusion->initialized) 
    { 
        return; 
    } 
 
    fusion->x += delta_x_world; 
    fusion->y -= delta_y_world; 

} 