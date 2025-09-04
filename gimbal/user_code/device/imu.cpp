#include "imu.h"
#include <cstring>
#include "fdcan.h" 
#include "gpio.h"// 包含 gpio.h 以获取 GPIO_5V_PowerOn 的声明

extern FDCAN_HandleTypeDef hfdcan3; // 外部CAN句柄



//  C++驱动类的完整实现
class ImuDriver
{
public:
    ImuDriver(FDCAN_HandleTypeDef* hfdcan, uint16_t imu_can_id);
    void init();
    void update();
    void process_message(const FDCAN_RxHeaderTypeDef& rx_header, const uint8_t* rx_data);
    const imu_data_t& get_data() const;

private:

    static float uint_to_float(int x_int, float x_min, float x_max, int bits);    //浮点数转换
    void request_data(uint8_t reg);                                               // 请求数据
    void update_accel(const uint8_t* pData);                                      // 更新加速度
    void update_gyro(const uint8_t* pData);                                       // 更新陀螺仪
    void update_euler(const uint8_t* pData);                                      // 更新欧拉角           
    void update_quaternion(const uint8_t* pData);                                 // 更新四元数
    
   
    FDCAN_HandleTypeDef* const hfdcan_;   // FDCAN句柄指针
    const uint16_t imu_can_id_;           // IMU的CAN ID
    imu_data_t imu_data_{};               // 存储IMU数据的结构体
    uint32_t last_request_tick_ = 0;      // 用于轮询请求的时间戳
    uint8_t request_sequence_ = 0;        // 用于轮询不同数据的序列号
};

// --- C++驱动类的函数实现 ---
ImuDriver::ImuDriver(FDCAN_HandleTypeDef* hfdcan, uint16_t imu_can_id)
    : hfdcan_(hfdcan), imu_can_id_(imu_can_id) {}

void ImuDriver::init()
{
    GPIO_5V_PowerOn(); // 在这里完成硬件上电
}

void ImuDriver::update()
{   
    // 使用HAL_GetTick()作为时间基准，实现1ms间隔的轮询调度
    uint32_t current_tick = HAL_GetTick();
    if (current_tick != last_request_tick_)
    {   
         // 依次请求加速度、陀螺仪、欧拉角、四元数
        // 序列号范围 1-4
        last_request_tick_ = current_tick;
        request_sequence_ = (request_sequence_ % 4) + 1;
        request_data(request_sequence_);
    }
}

void ImuDriver::process_message(const FDCAN_RxHeaderTypeDef& rx_header, const uint8_t* rx_data)
{   // 检查CAN ID是否为本IMU的ID，以及数据长度是否正确
    // 假设IMU回复的ID就是它自身的CAN ID
    if (rx_header.Identifier == imu_can_id_ && rx_header.DataLength == FDCAN_DLC_BYTES_8)
    {    
        // 根据数据帧的第一个字节判断数据类型
        switch (rx_data[0]) {
            case 1: update_accel(rx_data);      break;
            case 2: update_gyro(rx_data);       break;
            case 3: update_euler(rx_data);      break;
            case 4: update_quaternion(rx_data); break;
            default: break;
        }
    }
}

const imu_data_t& ImuDriver::get_data() const { return imu_data_; }

float ImuDriver::uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

void ImuDriver::request_data(uint8_t reg)
{
    FDCAN_TxHeaderTypeDef tx_header;
    uint8_t cmd[4] = {
        (uint8_t)(imu_can_id_ & 0xFF), // CAN ID 低字节
        (uint8_t)(imu_can_id_ >> 8),   // CAN ID 高字节
        reg,                          // 请求的数据寄存器
        0xCC                          // 固定命令字节
    };

    tx_header.Identifier = 0x6FF; // 固定广播请求ID
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = FDCAN_DLC_BYTES_4;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    // 发送前检查TX FIFO是否有空闲空间
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan_) > 0)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_, &tx_header, cmd);
    }
}

void ImuDriver::update_accel(const uint8_t* pData)
{
    int16_t raw_data[3];
    // 从pData[2]开始拷贝6个字节到raw_data数组
    std::memcpy(raw_data, &pData[2], sizeof(raw_data));

    imu_data_.accel_x = uint_to_float(raw_data[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    imu_data_.accel_y = uint_to_float(raw_data[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    imu_data_.accel_z = uint_to_float(raw_data[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

void ImuDriver::update_gyro(const uint8_t* pData)
{
    int16_t raw_data[3];
    std::memcpy(raw_data, &pData[2], sizeof(raw_data));
    
    imu_data_.gyro_x = uint_to_float(raw_data[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    imu_data_.gyro_y = uint_to_float(raw_data[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    imu_data_.gyro_z = uint_to_float(raw_data[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
}

void ImuDriver::update_euler(const uint8_t* pData)
{
    int16_t raw_data[3];
    std::memcpy(raw_data, &pData[2], sizeof(raw_data));

    imu_data_.pitch = uint_to_float(raw_data[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    imu_data_.yaw   = uint_to_float(raw_data[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
    imu_data_.roll  = uint_to_float(raw_data[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

void ImuDriver::update_quaternion(const uint8_t* pData)
{
    
    int w = (pData[1] << 6) | ((pData[2] & 0xF8) >> 2);
    int x = ((pData[2] & 0x03) << 12) | (pData[3] << 4) | ((pData[4] & 0xF0) >> 4);
    int y = ((pData[4] & 0x0F) << 10) | (pData[5] << 2) | ((pData[6] & 0xC0) >> 6);
    int z = ((pData[6] & 0x3F) << 8) | pData[7];

    imu_data_.q_w = uint_to_float(w, QUATERNION_MIN, QUATERNION_MAX, 14);
    imu_data_.q_x = uint_to_float(x, QUATERNION_MIN, QUATERNION_MAX, 14);
    imu_data_.q_y = uint_to_float(y, QUATERNION_MIN, QUATERNION_MAX, 14);
    imu_data_.q_z = uint_to_float(z, QUATERNION_MIN, QUATERNION_MAX, 14);
}

// =================================================================
//          创建静态的IMU模块实例
// =================================================================

static ImuDriver imu_instance(&hfdcan3, 0x01); // 假设ID为0x01 后续补充增加


// =================================================================
//          实现暴露给外部的C接口函数
// =================================================================
void imu_init(void)
{
    imu_instance.init();
}

void imu_update(void)
{
    imu_instance.update();
}

const imu_data_t* get_imu_data(void)
{
    return &imu_instance.get_data();
}

void imu_message_process(const FDCAN_RxHeaderTypeDef* rx_header, const uint8_t* rx_data)
{
    // C++的引用不能直接暴露给C，这里进行转换
    if (rx_header && rx_data) {
        imu_instance.process_message(*rx_header, rx_data);
    }
}

