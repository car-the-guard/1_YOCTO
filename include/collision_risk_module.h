// src/collision_risk_module.h
#pragma once
#include <stdint.h>

// [추가] FSM 상태 정의
typedef enum {
    CRM_STATE_NORMAL = 0,       // 정상 주행
    CRM_STATE_WARNING,          // 경고 (브레이크등 1단계)
    CRM_STATE_AEB_ACTIVATED,    // AEB 작동 (브레이크등 2단계, 사고 1단계)
    CRM_STATE_PRE_SAFE,         // 안전벨트 당김 (옵션)
    CRM_STATE_POST_CRASH_WAIT,  // 정지/충돌 직후 판단 대기 (3초)
    CRM_STATE_ACCIDENT_CONFIRM, // 사고 확정 (에어백 등)
    CRM_STATE_ROLLOVER,         // 전복 (심각한 사고)
    CRM_STATE_RECOVERY          // 수습 및 복귀
} crm_state_t;

typedef struct {
    float period_ms;
    float max_data_age_ms;
} crm_config_t;

typedef struct {
    // 입력 데이터
    float dist_m;           // 전방 거리
    float rel_speed_mps;    // 상대 속도 (내 속도)
    float roll_deg;         // 차량 기울기 (전복 감지용)
    int   is_collision;     // 물리적 충돌 감지 여부 (가속도 센서 등)
    int   obj_type;
    uint32_t timestamp_ms;
} crm_inputs_t;

typedef struct {
    void (*send_brake_lamp_level)(int level); // 0:OFF, 1:Warn, 2:AEB, 3:Stop
    void (*send_aeb)(int enable);             // 1:Enable, 0:Disable
    void (*notify_accident_scale)(int scale); // 1, 2, 3
    void (*deploy_airbag)(int enable);        // 1:Deploy
    void (*control_seatbelt)(int enable);     // 1:Tension
} crm_callbacks_t;

// 함수 선언
void CRM_init(const crm_config_t* cfg, const crm_callbacks_t* cb);
void CRM_start(void);
void CRM_stop(void);
void CRM_update_inputs(const crm_inputs_t* in);
crm_state_t CRM_get_current_state(void);