

/**
 * @file motor&motion.c
 * @brief 四轮编码器采样、麦克纳姆轮速度分配和位置姿态串级控制。
 * @details 位置与视觉坐标一致，姿态使用弧度，平移指令使用 dm/s。
 * 周期由 CONTROL_DT 定义，速度环使用本周期的编码器增量。
 */
#include "motor&motion.h"
#define Kw 1.9f
#define MAX_ANGLE_SPEED  2*PI   // rad/s
#define CONTROL_DT       0.005f  // 5 ms，对应 200 Hz 控制更新。
extern volatile char back_home;
float ACCEL_LIMIT_TRIGGER_DMPS =8.f;
int16 M1,M2,M3,M4;
float max_step = MAX_ANGLE_SPEED * CONTROL_DT;
Odometry_t robot_pos = {0, 0, 0};

uint16_t	target_x;
uint16_t	target_y;

float vel_x_robot;
float vel_y_robot;
float vel_w_cmd;

extern  fuzzy_pd_t fuzzy_x;
extern  fuzzy_pd_t fuzzy_y;

//
/**
 * @brief 将数值约束到闭区间。
 * @param[in] x 原始值。
 * @param[in] low 下限。
 * @param[in] up 上限，调用方保证不小于 low。
 * @return 限幅后的数值。
 */
float fclip(float x,float low,float up)
	{
    return x > up ? up : x < low ? low : x;
	}

/**
 * @brief 获取有限浮点数的符号。
 * @param[in] x 待判断值。
 * @return 正数为 1，负数为 -1，零为 0。
 */
int signf(float x)
{
    return (x > 0.0f) - (x < 0.0f);
}

/**
 * @brief 将角度舍入到最近的 PI/2 整数倍并归一化。
 * @param[in] angle 输入角，弧度。
 * @return atan2 表示范围内的直角方向，弧度。
 */
static float quantize_angle_90(float angle)
{
    float q = roundf(angle / HALF_PI_F) * HALF_PI_F;

    return atan2f(sinf(q), cosf(q));
}




/**
 * @brief 对超过触发阈值的加速请求限制速度向量变化量。
 * @param[in] current_x 当前 X 速度，dm/s。
 * @param[in] current_y 当前 Y 速度，dm/s。
 * @param[in] target_x 目标 X 速度，dm/s。
 * @param[in] target_y 目标 Y 速度，dm/s。
 * @param[in] max_accel_dmps2 允许加速度，dm/s^2。
 * @param[in] dt 更新周期，秒。
 * @param[out] output_x 非空 X 速度输出。
 * @param[out] output_y 非空 Y 速度输出。
 * @note 减速及速度模变化未超过触发阈值的请求直接通过。
 */
static void limit_translation_acceleration(
    float current_x, float current_y,
    float target_x, float target_y,
    float max_accel_dmps2, float dt,
    float *output_x, float *output_y)
{
    float current_speed;
    float target_speed;
    float speed_change;
    float delta_x;
    float delta_y;
    float delta_speed;
    float max_delta_speed;
    float scale;
    current_speed = sqrtf(current_x * current_x +
                          current_y * current_y);
    target_speed = sqrtf(target_x * target_x +
                         target_y * target_y);
    speed_change = fabsf(target_speed - current_speed);
    if (target_speed <= current_speed ||
        speed_change <= ACCEL_LIMIT_TRIGGER_DMPS)
    {
        *output_x = target_x;
        *output_y = target_y;
        return;
    }
    delta_x = target_x - current_x;
    delta_y = target_y - current_y;

    delta_speed = sqrtf(delta_x * delta_x +
                        delta_y * delta_y);
    max_delta_speed = max_accel_dmps2 * dt;

    if (delta_speed <= max_delta_speed)
    {
        *output_x = target_x;
        *output_y = target_y;
        return;
    }
    scale = max_delta_speed / delta_speed;
    *output_x = current_x + delta_x * scale;
    *output_y = current_y + delta_y * scale;
}




/**
 * @brief 更新角度环和位置环，生成车体坐标系速度指令。
 * @param[in] raw_target_y 世界坐标系目标 Y，与 curr_y 同单位、同方向。
 * @param[in] raw_target_x 世界坐标系目标 X。
 * @param[in] raw_target_angle 目标偏航角，弧度。
 * @param[in] curr_y 当前世界 Y 坐标。
 * @param[in] curr_x 当前世界 X 坐标。
 * @param[in] curr_angle 当前偏航角，弧度。
 * @note 角误差未进入 0.08 rad 容差时平移输出为零；输出写入
 * vel_x_robot/vel_y_robot/vel_w_cmd，需另调用 mecanum_basic 驱动电机。
 */
void mecanum_cascade_control(
    float raw_target_y,
    float raw_target_x,
    float raw_target_angle,
    float curr_y,
    float curr_x,
    float curr_angle)
{
    static float smoothed_target_angle = 0.0f;
    static float transform_angle = 0.0f;
    static int is_first_run = 1;
    static float filtered_vel_x_robot = 0.0f;
    static float filtered_vel_y_robot = 0.0f;

    static float last_curr_angle = 0.0f;
    static float curr_angle_unwrapped = 0.0f;

    float quantized_target_angle;
    float angle_err;
    float smooth_err;
    float angle_step_limit;
    float step;
    float delta_angle;

    float vel_y_world;
    float vel_x_world;

    float cos_theta;
    float sin_theta;

    float raw_vel_x_robot;
    float raw_vel_y_robot;

    quantized_target_angle =quantize_angle_90(raw_target_angle);

    if (is_first_run)
    {
        last_curr_angle =curr_angle;
        curr_angle_unwrapped =curr_angle;

        smoothed_target_angle =curr_angle_unwrapped;
        transform_angle =quantized_target_angle;

        is_first_run =0;
    }
    else
    {
        delta_angle =atan2f(sinf(curr_angle-last_curr_angle),
                            cosf(curr_angle-last_curr_angle));

        curr_angle_unwrapped +=delta_angle;
        last_curr_angle =curr_angle;
    }

    angle_err =raw_target_angle-curr_angle_unwrapped;

    if (fabsf(angle_err) <0.08f)
    {
        smoothed_target_angle =raw_target_angle;
        transform_angle =quantized_target_angle;
    }
    else
    {
        smooth_err =raw_target_angle-smoothed_target_angle;

        angle_step_limit =MAX_ANGLE_SPEED*CONTROL_DT;

        step =smooth_err*0.2f;

        step =fclip(step,
                   -angle_step_limit,
                   angle_step_limit);

        smoothed_target_angle +=step;
    }

    vel_w_cmd =PidLocCtrl(&gyro,
                          curr_angle_unwrapped,
                          smoothed_target_angle);

    if (fabsf(angle_err) >=0.08f)
    {
        filtered_vel_x_robot =0.0f;
        filtered_vel_y_robot =0.0f;

        vel_x_robot =0.0f;
        vel_y_robot =0.0f;

//        FuzzyPosPD_Reset(&fuzzy_x);
//        FuzzyPosPD_Reset(&fuzzy_y);

        return;
    }

//    vel_y_world =FuzzyPosPD_Update(&fuzzy_y,
//                                   raw_target_y-curr_y);
//
//    vel_x_world =FuzzyPosPD_Update(&fuzzy_x,
//                                   raw_target_x-curr_x);

    vel_y_world =PidLocCtrl(&Y,
                            curr_y,
                            raw_target_y);

    vel_x_world =PidLocCtrl(&X,
                            curr_x,
                            raw_target_x);

        vel_y_world =fclip(vel_y_world,
                           -8.9f,
                           8.9f);

        vel_x_world =fclip(vel_x_world,
                           -8.9f,
                           8.9f);


    cos_theta =cosf(transform_angle);
    sin_theta =sinf(transform_angle);

    raw_vel_x_robot =
        vel_x_world*cos_theta+
        vel_y_world*sin_theta;

    raw_vel_y_robot =
        -vel_x_world*sin_theta+
        vel_y_world*cos_theta;

    if (fabsf(raw_vel_x_robot) <
            TRANSLATION_STOP_EPS_DMPS &&
        fabsf(raw_vel_y_robot) <
            TRANSLATION_STOP_EPS_DMPS)
    {
        filtered_vel_x_robot =0.0f;
        filtered_vel_y_robot =0.0f;
    }
    else
    {
        limit_translation_acceleration(
            filtered_vel_x_robot,
            filtered_vel_y_robot,
            raw_vel_x_robot,
            raw_vel_y_robot,
            MAX_TRANSLATION_ACCEL_DMPS2,
            CONTROL_DT,
            &filtered_vel_x_robot,
            &filtered_vel_y_robot);
    }

    vel_x_robot =
        filtered_vel_x_robot;

    vel_y_robot =
        filtered_vel_y_robot;
}




/**
 * @brief 分解车体速度并执行四路增量 PID，更新 PWM 和方向引脚。
 * @param[in] y 车体 Y 平移速度，dm/s。
 * @param[in] x 车体 X 平移速度，dm/s。
 * @param[in] w 转向控制量，通过 Kw 换算为轮速差。
 * @pre 电机和编码器已初始化，M1..M4 已更新为本周期增量。
 */
void mecanum_basic(float y,float x,float w)
{

	float i=PidIncCtrl(&w1,M1,ENCODER_PER_dM*(y-x+w*Kw));
	float j=PidIncCtrl(&w2,M2,ENCODER_PER_dM*(y+x-w*Kw));
	float k=PidIncCtrl(&w3,M3,ENCODER_PER_dM*(y-x-w*Kw));
	float l=PidIncCtrl(&w4,M4,ENCODER_PER_dM*(y+x+w*Kw));
	if(i>=0)
	{
		pwm_set_duty(mo1,(int)i);
		gpio_set_level(D0,0);
	}
	else
	{
		pwm_set_duty(mo1,-(int)i);
		gpio_set_level(D0,1);
	}


	if(j>=0)
	{
		pwm_set_duty(mo2,(int)j);
		gpio_set_level(D1,1);
	}
	else
	{
		pwm_set_duty(mo2,-(int)j);
		gpio_set_level(D1,0);
	}


	if(k>=0)
	{
		pwm_set_duty(mo3,(int)k);
		gpio_set_level(C8,1);
	}
	else
	{
		pwm_set_duty(mo3,-(int)k);
		gpio_set_level(C8,0);
	}
	if(l>=0)
	{
		pwm_set_duty(mo4,(int)l);
		gpio_set_level(C6,0);
	}
	else
	{
		pwm_set_duty(mo4,-(int)l);
		gpio_set_level(C6,1);
	}
}




/** @brief 初始化四路 17 kHz 电机 PWM 和方向 GPIO，初始占空比为零。 */
void Motor_Init(void)
{
		pwm_init(mo1, 17000, 0);
		gpio_init(D0,GPO,GPIO_LOW,GPO_PUSH_PULL);
		pwm_init(mo2, 17000, 0);
    gpio_init(D1,GPO,GPIO_LOW,GPO_PUSH_PULL);
		pwm_init(mo3, 17000, 0);
		gpio_init(C8,GPO,GPIO_LOW,GPO_PUSH_PULL);
		pwm_init(mo4, 17000, 0);
		gpio_init(C6,GPO,GPIO_LOW,GPO_PUSH_PULL);
}

/** @brief 按当前板级引脚映射初始化四路方向编码器。 */
void encoder_init(void)
{
	encoder_dir_init(QTIMER1_ENCODER1,QTIMER1_ENCODER1_CH1_C0,QTIMER1_ENCODER1_CH2_C1);
	encoder_dir_init(QTIMER2_ENCODER1,QTIMER2_ENCODER1_CH1_C3,QTIMER2_ENCODER1_CH2_C25);//M3
	encoder_dir_init(QTIMER1_ENCODER2,QTIMER1_ENCODER2_CH1_C2,QTIMER1_ENCODER2_CH2_C24);//M2
	encoder_dir_init(QTIMER3_ENCODER2,QTIMER3_ENCODER2_CH1_B18,QTIMER3_ENCODER2_CH2_B19);//M1
}



/**
 * @brief 读取并清零四路编码器，统一轮子方向后保存至 M1..M4。
 * @return 四轮本周期增量的整数平均值，单位为编码器计数。
 * @note 读取后硬件计数清零，采样周期应与控制换算系数保持一致。
 */
int16 get_encoder(void)
{
	M1=encoder_get_count(QTIMER2_ENCODER1);
	encoder_clear_count(QTIMER2_ENCODER1);
	M2=-encoder_get_count(QTIMER3_ENCODER2);
	encoder_clear_count(QTIMER3_ENCODER2);
	M3=-encoder_get_count(QTIMER1_ENCODER1);
	encoder_clear_count(QTIMER1_ENCODER1);
	M4=encoder_get_count(QTIMER1_ENCODER2);
	encoder_clear_count(QTIMER1_ENCODER2);
	return (M1+M2+M3+M4)/4;
}
