/**
  * @file mpu6050.c
  * @author 陈宇航
  * @date 2026-10-23
  * @brief MPU6050 六轴传感器驱动，硬件 I2C1
  */

#include "mpu6050.h"
#include "i2c.h"
#include <math.h>


static MPU_Offset_t s_ofs = {0, 0, 0, 0, 0, 0}; // 零位偏置，由 MPU_Calibrate写入
static uint8_t s_inited=0; //互补滤波初值标志，后续使用
static float s_pitch=0.0f; // 融合后的俯仰角
static float s_roll=0.0f; // 融合后的横滚角


/**
  * @brief 向指定寄存器写入 1 个字节
  * @param reg 寄存器地址
  * @param val 要写入的值
  * @retval 1 成功，0 失败
  */
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t val)
{
    return (HAL_I2C_Mem_Write(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, MPU_I2C_TIMEOUT) == HAL_OK);
}

/**
  * @brief 从指定寄存器读 1 个字节
  * @param reg 寄存器地址
  * @param val 读到的值，通过指针带出
  * @retval 1 成功，0 失败
  */
static uint8_t MPU_ReadReg(uint8_t reg, uint8_t *val)
{
    return (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,val, 1, MPU_I2C_TIMEOUT) == HAL_OK);
}

/**
  * @brief 从指定寄存器开始连续读多个字节（利用芯片地址自增）
  * @param reg 起始寄存器地址
  * @param buf 接收缓冲区，至少 len 字节
  * @param len 要读的字节数
  * @retval 1 成功，0 失败
  */
static uint8_t MPU_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return (HAL_I2C_Mem_Read(&hi2c1, MPU_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             buf, len, MPU_I2C_TIMEOUT) == HAL_OK);
}


/**
  * @brief 读 WHO_AM_I 寄存器，验证 I2C 通信是否正常
  * @param 无
  * @retval 芯片 ID：0x68 为正品
  * @retval 0xFF 表示通信失败
  */
uint8_t MPU_ReadID(void)
{
    uint8_t id = 0xFF; //先当失败值，读成功会被覆盖

    if (!MPU_ReadReg(MPU_REG_WHO_AM_I, &id))
        return 0xFF;

    return id;
}

/**
  * @brief 唤醒芯片，清 PWR_MGMT_1 的 SLEEP 位
  * @param 无
  * @retval 1 唤醒成功
  * @retval 0 写失败 / 读失败 / 写完仍处于睡眠状态
  */
uint8_t MPU_WakeUp(void)
{
    uint8_t pwr = 0xFF; //先当失败值，读成功会被覆盖

    //写 0x00：清 SLEEP，同时选内部 8MHz 时钟
    if (!MPU_WriteReg(MPU_REG_PWR_MGMT_1,MPU_WAKE_PLL_X))
        return 0;

    //陀螺从睡眠切到工作需稳定时间
    HAL_Delay(50);

    if (!MPU_ReadReg(MPU_REG_PWR_MGMT_1,&pwr)) return 0;

    if (pwr & MPU_PWR_SLEEP) return 0; //第六位为1则未醒

    return 1;
}

/**
  * @brief 配置量程、滤波与采样率
  * @param 无
  * @retval 1 全部写入成功，0 任一失败
  */
uint8_t MPU_Config(void)
{
    if (!MPU_WriteReg(MPU_REG_ACCEL_CFG, MPU_ACCEL_FS_2G)) return 0; // 加速度 ±2g
    if (!MPU_WriteReg(MPU_REG_GYRO_CFG, MPU_GYRO_FS_250)) return 0; // 角速度 ±250°/s
    if (!MPU_WriteReg(MPU_REG_CONFIG, MPU_DLPF_44HZ)) return 0; //低通滤波 44Hz
    if (!MPU_WriteReg(MPU_REG_SMPLRT_DIV, MPU_SMPLRT_200HZ)) return 0; // 采样率 200Hz

    return 1;
}

/**
  * @brief MPU 初始化：唤醒 + 配置
  * @param 无
  * @retval 1 成功，0 失败
  */
uint8_t MPU_Init(void)
{
    if (!MPU_WakeUp()) return 0;
    if (!MPU_Config()) return 0;
    if (MPU_ReadID()!=0x68) return 0; //确定从机地址
    return 1;
}

/**
  * @brief 读取六轴原始数据（一次 I2C 传输读 14 字节）
  * @param raw 接收原始数据的结构体指针
  * @retval 1 读取成功，0 失败
  */
uint8_t MPU_ReadRaw(MPU_Raw_t *raw)
{
    uint8_t buf[MPU_RAW_LEN];

    if (!MPU_ReadRegs(MPU_REG_ACCEL_XOUT, buf, MPU_RAW_LEN))
        return 0;

    //高字节在前，拼成有符号 16 位
    raw->AccX = (int16_t)((buf[0] << 8) | buf[1]);
    raw->AccY = (int16_t)((buf[2] << 8) | buf[3]);
    raw->AccZ = (int16_t)((buf[4] << 8) | buf[5]);
    // buf[6]、buf[7] 是温度，本项目不用
    raw->GyroX = (int16_t)((buf[8] << 8) | buf[9]);
    raw->GyroY = (int16_t)((buf[10] << 8) | buf[11]);
    raw->GyroZ = (int16_t)((buf[12] << 8) | buf[13]);

    return 1;
}

/**
  * @brief 六轴原始值换算成物理量，同时扣除零位偏置
  * @param raw 原始数据结构体指针
  * @param phy 物理量结构体指针，由本函数填充
  * @retval 无
  */
void MPU_ToPhys(const MPU_Raw_t *raw, MPU_Phys_t *phy)
{
    //减完零点偏移去换算
    phy->AccX=(raw->AccX-s_ofs.AccX)/MPU_ACCEL_LSB_G; //单位 g
    phy->AccY=(raw->AccY-s_ofs.AccY)/MPU_ACCEL_LSB_G;
    phy->AccZ=(raw->AccZ-s_ofs.AccZ)/MPU_ACCEL_LSB_G;

    phy->GyroX=(raw->GyroX-s_ofs.GyroX) / MPU_GYRO_LSB_DPS; //单位 °/s
    phy->GyroY=(raw->GyroY-s_ofs.GyroY) / MPU_GYRO_LSB_DPS;
    phy->GyroZ=(raw->GyroZ-s_ofs.GyroZ) / MPU_GYRO_LSB_DPS;
}

/**
  * @brief 由物理量计算俯仰角（绕 Y 轴，上仰为正）
  * @param phy 物理量结构体指针
  * @retval 俯仰角，单位度
  */
float MPU_GetPitch(const MPU_Phys_t *phy)
{
    //分母用 sqrt(Ay^2+Az^2) 而不是 Az，板接近竖直时也稳定
    return atan2f(-phy->AccX,sqrtf(phy->AccY * phy->AccY + phy->AccZ * phy->AccZ)) * 57.2958f;
}

/**
  * @brief 由物理量计算横滚角（绕 X 轴）
  * @param phy 物理量结构体指针
  * @retval 横滚角，单位度
  */
float MPU_GetRoll(const MPU_Phys_t *phy)
{
    return atan2f( phy->AccY, phy->AccZ) * 57.2958f;
}

/**
  * @brief 姿态零位标定：静止采样求平均,写入偏置 s_ofs
  * @param 无
  * @retval 1 标定成功；0 通信失败或采集中有运动
  */
uint8_t MPU_Calibrate(void)
{
    MPU_Raw_t raw={0};
    int32_t sum[6] = {0, 0, 0, 0, 0, 0};
    uint16_t i;
    float amag, gmag;

    //丢弃前五次，跳过上电时的抖动期
    for (i=0; i<CAL_DISCARD;i++)
    {
        MPU_ReadRaw(&raw);
        HAL_Delay(CAL_INTERVAL_MS);
    }
    for (i=0;i<CAL_SAMPLES;i++)
    {
        if (!MPU_ReadRaw(&raw))
            return 0;
        sum[0] += raw.AccX; sum[1] += raw.AccY; sum[2] += raw.AccZ;
        sum[3] += raw.GyroX; sum[4] += raw.GyroY; sum[5] += raw.GyroZ;

        HAL_Delay(CAL_INTERVAL_MS);
    }



    // 检查：静止时合加速度应≈1g、合角速度应≈0(这里分别取上下百分之十五)和五度每秒
    amag=sqrtf((float)(sum[0]/CAL_SAMPLES)*(sum[0]/CAL_SAMPLES)+ (float)(sum[1]/CAL_SAMPLES)*(sum[1]/CAL_SAMPLES)+(float)(sum[2]/CAL_SAMPLES)*(sum[2]/CAL_SAMPLES));

    gmag=sqrtf((float)(sum[3]/CAL_SAMPLES)*(sum[3]/CAL_SAMPLES)+(float)(sum[4]/CAL_SAMPLES)*(sum[4]/CAL_SAMPLES)+(float)(sum[5]/CAL_SAMPLES)*(sum[5]/CAL_SAMPLES));

    if (amag<0.85f*MPU_ACCEL_LSB_G||amag>1.15f*MPU_ACCEL_LSB_G)
        return 0; //有平移加速度，说明板在动

    if (gmag>5.0f*MPU_GYRO_LSB_DPS)
        return 0; // 有旋转，说明板在转
    //求平均，写入偏置
    s_ofs.AccX=(int16_t)(sum[0]/CAL_SAMPLES);
    s_ofs.AccY=(int16_t)(sum[1]/CAL_SAMPLES);
    s_ofs.AccZ=(int16_t)((sum[2]/CAL_SAMPLES)-(int16_t)MPU_ACCEL_LSB_G);
    s_ofs.GyroX=(int16_t)(sum[3]/CAL_SAMPLES);
    s_ofs.GyroY=(int16_t)(sum[4]/CAL_SAMPLES);
    s_ofs.GyroZ=(int16_t)(sum[5]/CAL_SAMPLES);
    //置零，把之前角度累加值清零
    s_inited = 0;

    return 1;
}
/**
  * @brief 更新融合姿态角（陀螺积分 + 加速度计互补修正）
  * @param phy 物理量结构体指针（已去偏置、已换算）
  * @param dt 距上次调用的时间，单位秒
  * @retval 无
  */
void MPU_UpdateAngle(const MPU_Phys_t *phy, float dt)
{
    float pitch_acc=MPU_GetPitch(phy); //加速度算的瞬时角
    float roll_acc=MPU_GetRoll(phy);

    if (!s_inited)
    {
        s_pitch=pitch_acc;
        s_roll=roll_acc;
        s_inited=1;
        return;
    }

    // 陀螺积分、加速度做低频修正
    s_pitch=COMP_ALPHA*(s_pitch+phy->GyroY*dt)+(1.0f-COMP_ALPHA)*pitch_acc;
    s_roll=COMP_ALPHA*(s_roll+phy->GyroX*dt)+(1.0f-COMP_ALPHA)*roll_acc;
}
/**
  * @brief 获得融合后的PITCH
  * @param
  * @param
  * @retval 融合后的PITCH
  */
float MPU_GetFusedPitch(void) {return s_pitch;}
/**
  * @brief 获得融合后的ROLL
  * @param
  * @param
  * @retval 融合后的ROLL
  */
float MPU_GetFusedRoll (void) {return s_roll;}
