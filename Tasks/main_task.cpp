#include "stm32f407xx.h"
#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include "main.h"
#include "can.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"
#include "tim.h"
#include "iwdg.h"
#include "HW_can.hpp"
#include "math.h"
#include "main_task.hpp"
#include <string.h>
#include <cstdint>

uint32_t tick = 0;
uint8_t can_tx_data[8];
GM6020 motor(1);
PidParams motor_angle_params = { .kp = 38.7f, .ki = 0.01f, .kd = 1.0f };
PidParams motor_current_params = { .kp = 0.052f, .ki = 0.005f, .kd = 0.6f };
PidData motor_pid_angle = { 0 };
PidData motor_pid_current = { 0 };
float desired_angle = 4000.0f;  // 大约在中间位置
float rx_angle = 0.0f;
float desired_current = 0.0f;
float normalize_angle(float angle);
float calculate_angle_error(float setpoint, float measurement);     
float pid_angle(PidParams &params, PidData &data, float setpoint, float measurement);
float pid_current(PidParams &params, PidData &data, float setpoint, float measurement);

void RobotInit()
{
    tick =0;
}

void MainInit(void)
{
    tick = 0;
    
    CanFilter_Init(&hcan1);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
    
    HAL_TIM_Base_Start_IT(&htim6);
}

void MainTask(void)
{
    HAL_IWDG_Refresh(&hiwdg);
    tick++;
    rx_angle = normalize_angle((float)motor.angle());
    desired_angle = normalize_angle(desired_angle);
    desired_current = pid_angle(motor_angle_params, motor_pid_angle, desired_angle, motor.angle());
    motor_pid_current.output = pid_current(motor_current_params, motor_pid_current, desired_current, motor.current());
    motor.setInput(motor_pid_current.output);
    motor.encode(can_tx_data);
    CAN_Send_Msg(&hcan1, can_tx_data, motor.txId(), 8);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM6)  
    {
        MainTask();              
    }
}

bool GM6020::encode(uint8_t *data){
    // GM6020的电流范围是 -30000 到 30000
    if(input_ > 16384.0f) input_ = 16384.0f;
    if(input_ < -16384.0f) input_ = -16384.0f;
    
    int16_t current = static_cast<int16_t>(input_);
    for (int i = 0; i < 8; i++) data[i] = 0;
    
    int index = (id_ - 1) * 2;

    data[index]     = (current >> 8) & 0xFF;
    data[index + 1] = current & 0xFF;
    return true;
}

bool GM6020::decode(uint8_t *data){
    angle_   = (uint16_t)((data[0] << 8) | data[1]);
    vel_     = (int16_t)((data[2] << 8) | data[3]);
    current_ = (int16_t)((data[4] << 8) | data[5]);
    temp_    = data[6];
    return true;
}


uint32_t GM6020::txId(void) {
    return (id_ <= 4) ? 0x1FE : 0x2FE;
}

float normalize_angle(float angle) {
    // 将角度标准化到 0-8191 范围内
    while (angle > 8191) angle -= 8191;
    while (angle < 0) angle += 8191;
    return angle;
}

float calculate_angle_error(float setpoint, float measurement) {
    float error = setpoint - measurement;
    
    // 处理过零情况
    if (error > 4096) {  // 如果误差大于半圈
        error -= 8191;   // 选择反方向的最短路径
    } else if (error < -4096) {
        error += 8191;
    }
    
    return error;
}

float pid_angle(PidParams &params, PidData &data, float setpoint, float measurement) {
    float error = calculate_angle_error(setpoint, measurement);
    if (fabs(data.integral) < 5000.0f) {
        data.integral += error;
    }
    
    float derivative = error - data.error;
    data.output = params.kp * error + params.ki * data.integral + params.kd * derivative;
    
    if (data.output > 30000.0f) data.output = 30000.0f;
    if (data.output < -30000.0f) data.output = -30000.0f;
    
    data.error = error;
    return data.output;
}

float pid_current(PidParams &params, PidData &data, float setpoint, float measurement) {
    float error = setpoint - measurement;
    
    if (fabs(data.integral) < 2000.0f) {
        data.integral += error;
    }
    
    float derivative = error - data.error;
    data.output = params.kp * error + params.ki * data.integral + params.kd * derivative;
    
    if (data.output > 16384.0f) data.output = 16384.0f;
    if (data.output < -16384.0f) data.output = -16384.0f;
    
    data.error = error;
    return data.output;
}