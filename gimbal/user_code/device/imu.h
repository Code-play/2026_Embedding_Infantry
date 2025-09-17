#ifndef IMU_H
#define IMU_H

#include <cstdint>
#include "main.h"
#include "fdcan.h"
#include <cstring> // 用于 memcpy
#include <string.h>

//宏定义 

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

//数据结构 
struct imu_data_t
{
    // 欧拉角 (单位: 度)
    float pitch, roll, yaw;
    // 角速度 (单位: rad/s)
    float gyro_x, gyro_y, gyro_z;
    // 加速度 (单位: m/s^2)
    float accel_x, accel_y, accel_z;
    // 四元数
    float q_w, q_x, q_y, q_z;
    
};


//类定义 
class Imu
{
public:

    //数据包-->欧拉角--角速度--加速度--四元数
    //对应关系同imu_data_t结构体定义顺序：euler[0] pitch...
      fp32 euler[3];
      fp32 gyro[3];
      fp32 accel[3];
      fp32 quat[4];
     
   //构造函数 指向IMU所连接的FDCAN总线句柄的指针
    Imu(FDCAN_HandleTypeDef* hfdcan, uint16_t imu_can_id, uint16_t imu_master_id);

    //任务流程函数
    
    void init(); //初始化IMU模块（当前为空，为未来扩展保留）


    void update();//更新函数，用于轮询发送数据请求 应被高频周期性调用

     //处理接收到的CAN消息，由外部CAN接收回调函数调用
    void process_message(const FDCAN_RxHeaderTypeDef& rx_header, const uint8_t* rx_data);
  
     //获取IMU数据  指向IMU数据结构体的只读引用
    const imu_data_t& get_data() const;

private:
    // 功能性函数 

    //将CAN总线接收的无符号整数转换为对应的浮点数
    static float uint_to_float(int x_int, float x_min, float x_max, int bits);

  
    //向IMU发送数据请求
    void request_data(uint8_t reg);

    // 数据更新函数 
    void update_accel(const uint8_t* pData);
    void update_gyro(const uint8_t* pData);
    void update_euler(const uint8_t* pData);
    void update_quaternion(const uint8_t* pData);

    // 类成员变量 
    FDCAN_HandleTypeDef* const hfdcan_;   // FDCAN句柄指针
    const uint16_t imu_can_id_;           // IMU的CAN ID
    const uint16_t imu_master_id_;         // IMU模块的MASTER ID
    imu_data_t imu_data_{};               // 存储IMU数据的结构体
    uint32_t last_request_tick_ = 0;      // 用于轮询请求的时间戳
    uint8_t request_sequence_ = 0;        // 用于轮询不同数据的序列号
};

#endif // IMU_H

