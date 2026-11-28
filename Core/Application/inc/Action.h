//
// Created by zhaol on 2026/11/21.
//

#ifndef INC_6_STRUCTURE_ACTION_H
#define INC_6_STRUCTURE_ACTION_H

#include "main.h"

typedef enum { ACT_RUNNING, ACT_DONE, ACT_FAIL } act_status_t;

typedef struct {
    const char* name;
    void      (*start)(void);      // 进入时：发指令、清标志
    act_status_t (*poll)(void);    // 周期调用：判断是否完成/失败
    void      (*stop)(void);       // 退出/中断：停电机、复位
    int32_t    timeout_ms;        // 超时兜底
    uint8_t    state;
} action_t;

#endif //INC_6_STRUCTURE_ACTION_H
