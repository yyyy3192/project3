#ifndef __MAIN_TASK_HPP__
#define __MAIN_TASK_HPP__

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

/* Includes ------------------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported variables --------------------------------------------------------*/
/* Exported function prototypes --------------------------------------------------*/

void MainInit(void); 

void MainTask(void);

#ifdef __cplusplus
}

typedef struct {
    float kp;    // 比例系数
    float ki;    // 积分系数
    float kd;    // 微分系数
} PidParams;

typedef struct {
    float error;       // 当前误差
    float integral;    // 当前积分
    float output;      // 当前输出
} PidData;

class GM6020 {
 public:
 GM6020(uint32_t id) { id_ = id; };
 ~GM6020() = default;
 uint32_t txId(void);
 uint32_t rxId(void);
 float angle(void){ return angle_; };
 float vel(void);
 float current(void){return current_;};
 float temp(void);
 void setInput(float current){ input_ = current; };
 bool encode(uint8_t *data);
 bool decode(uint8_t *data);
 private:
 uint32_t id_;
 float input_;
 float angle_;
 float vel_;
 float current_;
 float temp_;
 };

 extern GM6020 motor;

class Pid {
 public:
 Pid(PidParams &params) { params_ = params; };
 ~Pid() = default;
 void setParams(PidParams &params);
 PidParams getParams(void);
 float pidCalc(const float ref, const float fdb);
 private:
 PidParams params_;
 PidData datas_;
 PidData last_datas_;
};
#endif  // __cplusplus

#endif /* __MAIN_TASK_HPP__ */