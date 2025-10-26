#include "imu.h"


//目前按照 IMU模块运行逻辑 排版 --创建实例--初始化--更新--中断处理--获取数据
//谨记IMU模块的输出配置以及ID配置需要在上位机软件进行确认与写入
//目前上位机已经配置：CAN_ID:0X01 MASTER_ID:0X11
//即在创建对象的时候传入0X01 0X11

//类成员函数实现 
// 构造函数体，目前所有成员都在声明时初始化
Imu::Imu(FDCAN_HandleTypeDef* hfdcan, uint16_t imu_can_id, uint16_t imu_master_id)
    : hfdcan_(hfdcan), imu_can_id_(imu_can_id), imu_master_id_(imu_master_id){}

// IMU模块初始化
// void Imu::init()
// {
//     //配置CAN过滤器，只接收来自本IMU ID的消息
//     FDCAN_FilterTypeDef filter_config;
//     filter_config.IdType = FDCAN_STANDARD_ID;
//     filter_config.FilterIndex = 0; // 选择一个过滤器索引 
//     filter_config.FilterType = FDCAN_FILTER_MASK;
//     filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 将通过的消息存入FIFO0
//     filter_config.FilterID1 = imu_can_id_; // 设置要匹配的ID
//     filter_config.FilterID2 = 0x7FF; // 掩码0x7FF表示ID必须完全匹配

//     if (HAL_FDCAN_ConfigFilter(hfdcan_, &filter_config) != HAL_OK)
//     {
//         Error_Handler(); // 如果配置失败，进入错误处理
//     }

//     //激活接收FIFO0新消息通知
//     if (HAL_FDCAN_ActivateNotification(hfdcan_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
//     {
//         Error_Handler();
//     }

//     //启动FDCAN外设
//     if (HAL_FDCAN_Start(hfdcan_) != HAL_OK)
//     {
//         Error_Handler();
//     }
// }
//现在觉得init完全没有必要 后续这些初始化会全部写在can_receive.cpp的can_bsp_init()中
//因为所有CAN设备都在同一个CAN总线上 只需要初始化一次CAN外
//校准和恒温操作都可在上位机进行

//分发消息 写在全局CAN回调函数中
void Imu::process_message(const FDCAN_RxHeaderTypeDef& rx_header, const uint8_t* rx_data)
{
    // 检查IMU模块的master id 是否同上位机设置，以及数据长度是否正确
    if (rx_header.Identifier == imu_master_id_ && rx_header.DataLength == FDCAN_DLC_BYTES_8)
    {
        // 根据数据帧的第一个字节判断数据类型
        switch (rx_data[0]) 
        {
            case 1: update_accel(rx_data);      break;
            case 2: update_gyro(rx_data);       break;  
            case 3: update_euler(rx_data);      break;
            case 4: update_quaternion(rx_data); break;
            default: break;
        }
    }
}

//向IMU发送数据请求 获取IMU测量值对应寄存器地址
void Imu::request_data(uint8_t reg)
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
    tx_header.MessageMarker = 0x00;

    // 发送前检查TX FIFO是否有空闲空间
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan_) > 2)
    {
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_, &tx_header, cmd);
    }
}

//将CAN总线接收的无符号整数转换为对应的浮点数
float Imu::uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1) + offset;
}

//加速度数据解包
void Imu::update_accel(const uint8_t* pData)
{
    int16_t raw_data[3];
    // 使用memcpy保证内存对齐安全
    memcpy(raw_data, &pData[2], sizeof(accel));

    imu_data_.accel_x = uint_to_float(accel[0], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    imu_data_.accel_y = uint_to_float(accel[1], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    imu_data_.accel_z = uint_to_float(accel[2], ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
}

//角速度数据解包
void Imu::update_gyro(const uint8_t* pData)
{
    
    memcpy(gyro, &pData[2], sizeof(gyro));

    imu_data_.gyro_x = uint_to_float(gyro[0], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    imu_data_.gyro_y = uint_to_float(gyro[1], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    imu_data_.gyro_z = uint_to_float(gyro[2], GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
}

//欧拉角数据解包
void Imu::update_euler(const uint8_t* pData)
{
   
    memcpy(euler, &pData[2], sizeof(euler));

    imu_data_.pitch = uint_to_float(euler[0], PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    imu_data_.yaw   = uint_to_float(euler[1], YAW_CAN_MIN, YAW_CAN_MAX, 16);
    imu_data_.roll  = uint_to_float(euler[2], ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
}

//四元数数据解包
void Imu::update_quaternion(const uint8_t* pData)
{
    // int w = (pData[1] << 6) | ((pData[2] & 0xF8) >> 2);
    // int x = ((pData[2] & 0x03) << 12) | (pData[3] << 4) | ((pData[4] & 0xF0) >> 4);
    // int y = ((pData[4] & 0x0F) << 10) | (pData[5] << 2) | ((pData[6] & 0xC0) >> 6);
    // int z = ((pData[6] & 0x3F) << 8) | pData[7];
    //yyh 会修改的 这是yyh的锅

    memcpy(quat, &pData[2], sizeof(quat));

    // imu_data_.q_w = uint_to_float(quat[0], QUATERNION_MIN, QUATERNION_MAX, 14);
    // imu_data_.q_x = uint_to_float(quat[1], QUATERNION_MIN, QUATERNION_MAX, 14);
    // imu_data_.q_y = uint_to_float(quat[3], QUATERNION_MIN, QUATERNION_MAX, 14);
    // imu_data_.q_z = uint_to_float(quat[4], QUATERNION_MIN, QUATERNION_MAX, 14);
    //yyh 会修改的 这是yyh的锅

}

//更新函数，用于轮询发送数据请求 目前看来需要重写内部逻辑
void Imu::update()
{
    // 使用HAL_GetTick()作为时间基准，实现1ms间隔的轮询调度
    uint32_t current_tick = HAL_GetTick();
    if (current_tick != last_request_tick_)
    {
    // 依次请求加速度、陀螺仪、欧拉角、四元数 (序列号1-4)
        last_request_tick_ = current_tick;
        request_sequence_ = (request_sequence_ % 4) + 1;
        request_data(request_sequence_);
    }
}

//获取IMU数据  指向IMU数据结构体的只读引用
const imu_data_t& Imu::get_data() const
{
    return imu_data_;
}

