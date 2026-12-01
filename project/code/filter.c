#include "zf_common_headfile.h"


/**
 * @file filter.c
 * @brief 陀螺仪滤波、安装姿态补偿、四元数积分及识别位姿去重。
 * @details 角速度输入使用度/秒，姿态输出使用弧度；滤波采样率为 200 Hz。
 */
#include "filter.h"
#include <float.h> 
#include <string.h>

Vector3u16 history[MAX_RECORD];

Vector3f Processed_gyro;

extern float gyrox,gyroy,gyroz;

uint8_t hist_cnt = 0;
float Gx,Gy,Gz;
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
float	gyrox_bias,gyroy_bias,gyroz_bias;
float install_roll,install_pitch;

/**
 * @brief 清零二阶低通滤波器的输入和输出历史。
 * @param[out] f 非空滤波器实例。
 */
void GyroLPF2_Init(GyroLPF2_t *f)
{
    f->x1 = 0.0f;
    f->x2 = 0.0f;
    f->y1 = 0.0f;
    f->y2 = 0.0f;
}

GyroLPF2_t gyro_lpf_x;
GyroLPF2_t gyro_lpf_y;
GyroLPF2_t gyro_lpf_z;
/*
 * Butterworth 
 * Fs = 200 Hz
 * Fc = 20 Hz
 */
/**
 * @brief 执行一次 200 Hz 采样、20 Hz 截止的二阶低通滤波。
 * @param[in,out] f 非空历史状态，每轴应使用独立实例。
 * @param[in] x 当前采样值。
 * @return 滤波结果，单位与输入一致。
 */
float GyroLPF2_Update(GyroLPF2_t *f, float x)
{
    const float b0 = 0.06745527f;
    const float b1 = 0.13491055f;
    const float b2 = 0.06745527f;
    const float a1 = -1.14298050f;
    const float a2 = 0.41280160f;
    float y =
          b0 * x
        + b1 * f->x1
        + b2 * f->x2
        - a1 * f->y1
        - a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}



/**
 * @brief 用位级初值和一次牛顿迭代近似计算倒数平方根。
 * @param[in] x 大于零的平方模。
 * @return 1/sqrt(x) 的近似值。
 * @note 现有实现依赖目标平台的 32 位 long 和 float 表示。
 */
float invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/**
 * @brief 由欧拉角初始化全局四元数 q0..q3。
 * @param[in] roll 横滚角，弧度。
 * @param[in] pitch 俯仰角，弧度。
 * @param[in] yaw 偏航角，弧度。
 * @note 不复位 Quaternion_Update 内部的偏航展开历史。
 */
void Quaternion_Init(float roll, float pitch, float yaw) 
{
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);

    q0 = cr * cp * cy + sr * sp * sy;
    q1 = sr * cp * cy - cr * sp * sy;
    q2 = cr * sp * cy + sr * cp * sy;
    q3 = cr * cp * sy - sr * sp * cy;
}



/**
 * @brief 积分三轴角速度，归一化四元数并连续展开偏航角。
 * @param[in] gx X 轴角速度，度/秒。
 * @param[in] gy Y 轴角速度，度/秒。
 * @param[in] gz Z 轴角速度，度/秒。
 * @param[in] dt 采样周期，秒。
 * @note 修改全局四元数及 gyrox/gyroy/gyroz，不支持并发调用。
 */
void Quaternion_Update(float gx, float gy, float gz, float dt)
{
    float wx = gx * (PI / 180.0f);
    float wy = gy * (PI / 180.0f);
    float wz = gz * (PI / 180.0f);

    float q0_old = q0;
    float q1_old = q1;
    float q2_old = q2;
    float q3_old = q3;

    float half_dt = 0.5f * dt;
    q0 += half_dt * (-q1_old * wx - q2_old * wy - q3_old * wz);
    q1 += half_dt * ( q0_old * wx + q2_old * wz - q3_old * wy);
    q2 += half_dt * ( q0_old * wy - q1_old * wz + q3_old * wx);
    q3 += half_dt * ( q0_old * wz + q1_old * wy - q2_old * wx);

    float norm = invSqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    q0 *= norm;
    q1 *= norm;
    q2 *= norm;
    q3 *= norm;

    gyrox = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)); 
    gyroy = asinf(2.0f * (q0 * q2 - q3 * q1));                                    
    
    float raw_yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)); 

    static float prev_raw_yaw = 0.0f;
    static int is_initialized = 0;

    if (!is_initialized) {
        gyroz = raw_yaw;
        prev_raw_yaw = raw_yaw;
        is_initialized = 1;
    } else {
        float delta_yaw = raw_yaw - prev_raw_yaw;
        
        if (delta_yaw < -PI) {
            delta_yaw += 2.0f * PI;  
        } else if (delta_yaw > PI) {
            delta_yaw -= 2.0f * PI;  
        }
        
        gyroz += delta_yaw;
        prev_raw_yaw = raw_yaw;
    }
}




//
/**
 * @brief 将接近直角方向的姿态角量化为识别方向。
 * @param[in] angle 有限角度值，弧度。
 * @return 0/1/2/3 对应 0、PI/2、正负 PI、-PI/2；超出容差返回 -1。
 */
int8_t quantize_direction(float angle)
{
    while (angle >= PI)  angle -= 2.0f * PI;
    while (angle < -PI) angle += 2.0f * PI;

    if (fabsf(angle) < ANGLE_TOL)
        return 0;
    if (fabsf(angle - PI_2) < ANGLE_TOL)
        return 1;
    if (fabsf(fabsf(angle) - PI) < ANGLE_TOL)
        return 2;
    if (fabsf(angle + PI_2) < ANGLE_TOL)
        return 3;
    return -1;
}



/**
 * @brief 查询同方向且 X/Y 距离均在容差内的历史位姿。
 * @param[in] x 地图 X 坐标。
 * @param[in] y 地图 Y 坐标。
 * @param[in] dir 离散方向 0..3。
 * @return 存在匹配记录时为 true。
 */
bool is_same_as_history(uint16_t x, uint16_t y, int8_t dir)
{
    for (uint8_t i = 0; i < hist_cnt; i++)
    {
        int32_t dx = (int32_t)x - (int32_t)history[i].x;
        int32_t dy = (int32_t)y - (int32_t)history[i].y;

        if (abs(dx) <= POSE_DISTANCE_TOLERANCE &&
            abs(dy) <= POSE_DISTANCE_TOLERANCE &&
            history[i].z == dir)
        {
            return true;
        }
    }

    return false;
}

/**
 * @brief 追加识别位姿，历史已满时忽略本次记录。
 * @param[in] x 地图 X 坐标。
 * @param[in] y 地图 Y 坐标。
 * @param[in] dir 已通过量化检查的方向 0..3。
 */
void record_pose(uint16_t x, uint16_t y, int8_t dir)
{
    if (hist_cnt < MAX_RECORD)
    {
        history[hist_cnt].x = x;
        history[hist_cnt].y = y;
        history[hist_cnt].z = dir;
        hist_cnt++;
    }
}


/** @brief 清空识别历史和计数，供切换关卡时调用。 */
void clear_pose_history(void)
{
    memset(history, 0, sizeof(history));
    hist_cnt = 0;
}



/**
 * @brief 根据全局偏航角和历史记录判断是否允许新识别。
 * @param[in] x 当前地图 X 坐标。
 * @param[in] y 当前地图 Y 坐标。
 * @param[out] dir_out 非空方向输出指针，仅成功时写入。
 * @return 朝向满足容差且位姿不重复时为 true。
 */
bool allow_recognition(uint16_t x,uint16_t y,int8_t *dir_out)
{

    int8_t dir = quantize_direction(gyroz);
    if (dir < 0)
        return false;
    if (is_same_as_history(x, y, dir))
        return false;
    *dir_out = dir;
    return true;
}


/**
 * @brief 根据校准安装角，对三轴向量执行原地旋转补偿。
 * @param[in,out] vector 非空三轴向量，转换前后单位不变。
 */
void Posture_Transition(Vector3f * vector)
	{
		float cos_p = cosf(install_roll);
    float sin_p = sinf(install_roll);
    float cos_r = cosf(install_pitch);
    float sin_r = sinf(install_pitch);

    float x = vector->x;
    float y = vector->y;
    float z = vector->z;

    vector->x = x * cos_p+ z * sin_p;
    vector->y = x * sin_r * sin_p + y * cos_r - z * sin_r * cos_p;
    vector->z = -x * cos_r * sin_p + y * sin_r + z * cos_r * cos_p;
	}	
	


/**
 * @brief 静止采样估计安装角和陀螺仪零偏，再初始化单位四元数。
 * @pre IMU 已初始化且车体静止，累加全局量处于启动初值。
 * @note 两轮各采样 400 次、间隔 5 ms，阻塞约 4 秒加读取耗时。
 */
void calibrate(void)
{
	for(uint16_t i=0;i<400;i++)
	{
		imu660rb_get_acc();
		Gx+=imu660rb_acc_transition(imu660rb_acc_x);
		Gy+=imu660rb_acc_transition(imu660rb_acc_y);
		Gz+=imu660rb_acc_transition(imu660rb_acc_z);
		system_delay_ms(5);
	}
	Gx/=400;
	Gy/=400;
	Gz/=400;
	install_roll  = atan2(Gy, Gz); 
	install_pitch = atan2(-Gx, sqrt(Gy*Gy + Gz*Gz)); 
	for(uint16_t i=0;i<400;i++)
	{
		imu660rb_get_gyro();
		Processed_gyro.x=imu660rb_gyro_transition(imu660rb_gyro_x);
		Processed_gyro.y=imu660rb_gyro_transition(imu660rb_gyro_y);
		Processed_gyro.z=imu660rb_gyro_transition(imu660rb_gyro_z);
		Posture_Transition(&Processed_gyro);
		gyrox_bias +=Processed_gyro.x;
		gyroy_bias +=Processed_gyro.y;
		gyroz_bias +=Processed_gyro.z;
		system_delay_ms(5);
	}
		gyrox_bias /= 400;
		gyroy_bias /= 400;
		gyroz_bias /= 400;
		Quaternion_Init(0.0f,0.0f,0.0f);

}
