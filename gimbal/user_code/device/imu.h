#ifndef IMU_H
#define IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h" // For FDCAN_RxHeaderTypeDef

// =================================================================
//          范围常量 
// =================================================================
#define ACCEL_CAN_MAX   (58.8f)
#define ACCEL_CAN_MIN   (-58.8f)
#define GYRO_CAN_MAX    (34.88f)
#define GYRO_CAN_MIN    (-34.88f)
#define PITCH_CAN_MAX   (90.0f)
#define PITCH_CAN_MIN   (-90.0f)
#define ROLL_CAN_MAX    (180.0f)
#define ROLL_CAN_MIN    (-180.0f)
#define YAW_CAN_MAX     (180.0f)
#define YAW_CAN_MIN     (-180.0f)
#define QUATERNION_MIN  (-1.0f)
#define QUATERNION_MAX  (1.0f)


// =================================================================
//          外部可见的数据结构
// =================================================================

typedef struct
{
    // 欧拉角 (单位: 度)
    float pitch, roll, yaw;
    // 角速度 (单位: rad/s)
    float gyro_x, gyro_y, gyro_z;
    // 加速度 (单位: m/s^2)
    float accel_x, accel_y, accel_z;
    // 四元数
    float q_w, q_x, q_y, q_z;

} imu_data_t;


// =================================================================
//          外部唯一需要调用的四个接口函数
// =================================================================

/**
 * @brief 初始化IMU模块（包括硬件上电）
 */
void imu_init(void);

/**
 * @brief 更新IMU模块
 */
void imu_update(void);

/**
 * @brief 获取IMU数据
 * @return 指向IMU数据结构体的只读指针
 */
const imu_data_t* get_imu_data(void);

/**
 * @brief 处理CAN消息（应在CAN中断回调中调用）
 * @param rx_header CAN消息头指针
 * @param rx_data CAN数据指针
 */
void imu_message_process(const FDCAN_RxHeaderTypeDef* rx_header, const uint8_t* rx_data);


#ifdef __cplusplus
}
#endif

#endif // IMU_H
