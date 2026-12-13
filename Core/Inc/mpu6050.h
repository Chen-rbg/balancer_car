#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"

/* ==================== 器件地址 ==================== */

#define MPU_ADDR (0x68 << 1) /* 7 位地址 0x68 左移，HAL 要 8 位格式 */
#define MPU_I2C_TIMEOUT 100 /* 单次传输超时，单位 ms */

/* ==================== 寄存器地址 ==================== */

#define MPU_REG_SMPLRT_DIV 0x19 /* 采样率分频 */
#define MPU_REG_CONFIG 0x1A /* 数字低通滤波 DLPF */
#define MPU_REG_GYRO_CFG 0x1B /* 陀螺仪量程 */
#define MPU_REG_ACCEL_CFG 0x1C /* 加速度量程 */
#define MPU_REG_INT_STATUS 0x3A /* 中断状态 */
#define MPU_REG_ACCEL_XOUT 0x3B /* 加速度起始地址，连续 14 字节 */
#define MPU_REG_TEMP_OUT 0x41 /* 温度，2 字节 */
#define MPU_REG_GYRO_XOUT 0x43 /* 角速度起始地址 */
#define MPU_REG_PWR_MGMT_1 0x6B /* 电源管理，控制睡眠 */
#define MPU_REG_WHO_AM_I 0x75 /* 器件 ID */

/* ==================== 位定义 ==================== */

#define MPU_PWR_SLEEP 0x40 /* PWR_MGMT_1 的 bit6，1 = 睡眠 */

/* ==================== 唤醒写入值 ==================== */

#define MPU_WAKE_INT_OSC 0x00 /* 唤醒 + 内部 8MHz 时钟 */
#define MPU_WAKE_PLL_X 0x01 /* 唤醒 + PLL(X轴陀螺) 时钟，更稳 */

/* ==================== ACCEL_CONFIG (0x1C) 加速度量程 ==================== */

#define MPU_ACCEL_FS_2G 0x00 /* ±2g → 16384 LSB/g */
#define MPU_ACCEL_FS_4G 0x08 /* ±4g → 8192 LSB/g */
#define MPU_ACCEL_FS_8G 0x10 /* ±8g → 4096 LSB/g */
#define MPU_ACCEL_FS_16G 0x18 /* ±16g → 2048 LSB/g */

/* ==================== GYRO_CONFIG (0x1B) 角速度量程 ==================== */

#define MPU_GYRO_FS_250 0x00 /* ±250 °/s → 131 LSB/(°/s) */
#define MPU_GYRO_FS_500 0x08 /* ±500 °/s → 65.5 LSB/(°/s) */
#define MPU_GYRO_FS_1000 0x10 /* ±1000 °/s → 32.8 LSB/(°/s) */
#define MPU_GYRO_FS_2000 0x18 /* ±2000 °/s → 16.4 LSB/(°/s) */

/* ==================== CONFIG (0x1A) 数字低通滤波 DLPF ==================== */

#define MPU_DLPF_260HZ 0x00 /* 加速度 260Hz / 陀螺 256Hz */
#define MPU_DLPF_184HZ 0x01 /* 184Hz / 188Hz */
#define MPU_DLPF_94HZ 0x02 /* 94Hz / 98Hz */
#define MPU_DLPF_44HZ 0x03 /* 44Hz / 42Hz ← 本项目用 */
#define MPU_DLPF_21HZ 0x04 /* 21Hz / 20Hz */
#define MPU_DLPF_10HZ 0x05 /* 10Hz / 10Hz */
#define MPU_DLPF_5HZ 0x06 /* 5Hz / 5Hz */

/* ==================== SMPLRT_DIV (0x19) 采样率分频 ==================== */

#define MPU_SMPLRT_1KHZ 0x00 /* 1000Hz */
#define MPU_SMPLRT_500HZ 0x01 /* 500Hz */
#define MPU_SMPLRT_200HZ 0x04 /* 200Hz ← 本项目用 */
#define MPU_SMPLRT_100HZ 0x09 /* 100Hz */
#define MPU_SMPLRT_50HZ 0x13 /* 50Hz */

/* ==================== 数据长度与换算 ==================== */

#define MPU_RAW_LEN 14 /* 0x3B~0x48 一次读完的字节数 */

/* !!! 改量程时，下面两个换算系数必须同步修改 !!! */
#define MPU_ACCEL_LSB_G 16384.0f /* 对应 MPU_ACCEL_FS_2G，单位 LSB/g */
#define MPU_GYRO_LSB_DPS 131.0f /* 对应 MPU_GYRO_FS_250，单位 LSB/(°/s) */

/* ==================== 零位标定参数 ==================== */

#define CAL_DISCARD 5 /* 丢弃前几次，等 DLPF 建立 */
#define CAL_SAMPLES 100 /* 采样次数 */
#define CAL_INTERVAL_MS 5 /* 采样间隔，需 >= 采样周期 5ms */
#define COMP_ALPHA 0.85f /* 陀螺权重，x%信任陀螺*/
/* ==================== 类型定义 ==================== */

//六轴原始值：直接对应寄存器内容，有正负，故用 int16_t
typedef struct {
    int16_t AccX, AccY, AccZ;
    int16_t GyroX, GyroY, GyroZ;
} MPU_Raw_t;

//六轴物理量：已换算成 g 和 °/s，有小数，必须 float
typedef struct {
    float AccX, AccY, AccZ;
    float GyroX, GyroY, GyroZ;
} MPU_Phys_t;

// 零位偏置：与原始值同单位，用 int16_t
typedef struct {
    int16_t AccX, AccY, AccZ;
    int16_t GyroX, GyroY, GyroZ;
} MPU_Offset_t;


/* ==================== 函数声明 ==================== */

uint8_t MPU_ReadID(void);
uint8_t MPU_WakeUp(void);
uint8_t MPU_Config(void);
uint8_t MPU_Init(void);
uint8_t MPU_Calibrate(void);
uint8_t MPU_ReadRaw(MPU_Raw_t *raw);
void MPU_ToPhys(const MPU_Raw_t *raw, MPU_Phys_t *phy);
float MPU_GetPitch(const MPU_Phys_t *phy);
float MPU_GetRoll(const MPU_Phys_t *phy);
void MPU_UpdateAngle(const MPU_Phys_t *phy, float dt);
float MPU_GetFusedPitch(void);
float MPU_GetFusedRoll(void);
#endif /* __MPU6050_H */
