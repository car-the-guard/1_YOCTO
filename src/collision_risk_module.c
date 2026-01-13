#include "collision_risk_module.h"
#include <stdio.h>
#include <math.h>

// 설정값
#define TTC_WARN_SEC        3.0f   // 경고
#define TTC_WARN_RESET_SEC  4.0f   // 경고 해제
#define TTC_AEB_SEC         2.3f   // AEB

#define SPEED_PRESAFE_MPS   0.2f   // 안전벨트 진입 속도
#define SPEED_STOP_MPS      0.1f   // [수정] 정지 판단 기준을 0.05 -> 0.1로 완화 (노이즈 대비)
#define SPEED_RESUME_MPS    0.15f  // [수정] 재출발 판단 속도

#define ROLLOVER_DEG        40.0f  
#define WAIT_STOP_MS        3000   
#define WAIT_IMU_MS         300    

static crm_config_t g_cfg;
static crm_callbacks_t g_cb;
static int g_is_running = 0;

static crm_state_t g_state = CRM_STATE_NORMAL;
static uint32_t g_state_entry_time = 0;

static void set_state(crm_state_t next_state, uint32_t now) {
    if (g_state != next_state) {
        printf("[CRM] State Change: %d -> %d (Time: %u)\n", g_state, next_state, now);
        g_state = next_state;
        g_state_entry_time = now;
    }
}

void CRM_init(const crm_config_t* cfg, const crm_callbacks_t* cb) {
    if (cfg) g_cfg = *cfg;
    if (cb) g_cb = *cb;
}

void CRM_start(void) { g_is_running = 1; }
void CRM_stop(void) { g_is_running = 0; }
crm_state_t CRM_get_current_state(void) { return g_state; }

void CRM_update_inputs(const crm_inputs_t* in) {
    if (!g_is_running) return;

    uint32_t now = in->timestamp_ms;
    float dist = in->dist_m;
    float speed = in->rel_speed_mps;

    
    // TTC 계산
    float ttc = 999.0f;
    if (speed > 0.1f && dist > 0.001f) {
        ttc = dist / speed;
    }

    printf("DEBUG : dist : %f m, speed : %f m/s, TTC: %f s", dist, speed, ttc);
    printf("\n");


    uint32_t elapsed = now - g_state_entry_time;

    switch (g_state) {
        // ---------------------------------------------------------
        // 1. 정상 주행
        // ---------------------------------------------------------
        case CRM_STATE_NORMAL:
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(0);
            if (g_cb.send_aeb) g_cb.send_aeb(0);

            if (g_cb.control_seatbelt) g_cb.control_seatbelt(0);

            if (ttc <= TTC_WARN_SEC) {
                set_state(CRM_STATE_WARNING, now);
            }
            break;

        // ---------------------------------------------------------
        // 2. 경고 단계 (브레이크등 1단계)
        // ---------------------------------------------------------
        case CRM_STATE_WARNING:
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(1);

            // 2.3초 이내에 TTC가 AEB 기준 이내로 들어오면 AEB 단계로
            if (ttc <= TTC_AEB_SEC) {
                set_state(CRM_STATE_AEB_ACTIVATED, now);
            }
            else if (ttc >= TTC_WARN_RESET_SEC && elapsed >= 1000) {
                set_state(CRM_STATE_NORMAL, now);
            }
            break;

        // ---------------------------------------------------------
        // 3. AEB 작동 (브레이크등 2, 사고 1)
        // ---------------------------------------------------------
        case CRM_STATE_AEB_ACTIVATED:
            if (g_cb.send_aeb) g_cb.send_aeb(1);
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(2);
            if (g_cb.notify_accident_scale) g_cb.notify_accident_scale(1);

            if (g_cb.control_seatbelt) g_cb.control_seatbelt(1);

            // 0.2m/s 이상 속도면 프리세이프 단계로
            if (speed >= SPEED_PRESAFE_MPS) {
                set_state(CRM_STATE_PRE_SAFE, now);
            }
            else if (in->is_collision || speed <= SPEED_STOP_MPS) {
                set_state(CRM_STATE_POST_CRASH_WAIT, now);
            }
            break;

        // ---------------------------------------------------------
        // 4. 프리세이프 (안전벨트)
        // ---------------------------------------------------------
        case CRM_STATE_PRE_SAFE:
            if (g_cb.control_seatbelt) g_cb.control_seatbelt(1);
            
            // [중요] 멈췄으면 빨리 다음 단계로 넘겨야 함
            if (in->is_collision || speed <= SPEED_STOP_MPS) {
                set_state(CRM_STATE_POST_CRASH_WAIT, now);
            }
            break;

        // ---------------------------------------------------------
        // 5. 사고 직후 판단 대기 (멈춘 상태) -> 여기서 충돌 시 Brake 3 전송됨
        // ---------------------------------------------------------
        case CRM_STATE_POST_CRASH_WAIT:
            // Action: 브레이크등 3 (충돌/정지 상황), 사고 2 전송
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(3);
            if (g_cb.notify_accident_scale) g_cb.notify_accident_scale(2);
            
            // [복귀 로직 강화]
            // 거리가 1.2m 이상 확보되거나(손 치움), TTC가 충분히 안전하면 AEB 해제
            if (dist >= 1.2f || (speed > 0.1f && ttc >= 4.0f)) {
                 if (g_cb.send_aeb) g_cb.send_aeb(0); // [해제] Bluetooth Lock 풀림
            } else {
                 if (g_cb.send_aeb) g_cb.send_aeb(1); 
            }

            // 전복 감지
            if (elapsed >= WAIT_IMU_MS) {
                if (fabsf(in->roll_deg) >= ROLLOVER_DEG) {
                    set_state(CRM_STATE_ROLLOVER, now);
                    return;
                }
            }

            // A. 실제 충돌 (충격 감지됨)
            if (in->is_collision) {
                set_state(CRM_STATE_ACCIDENT_CONFIRM, now);
            }
            // B. 3초 지남 (충돌 없이 멈춤) -> 수습 단계 갈 준비
            else if (elapsed >= WAIT_STOP_MS) {
                // 사용자가 다시 출발하려고 하면 (속도 증가) -> 회복
                if (speed >= SPEED_RESUME_MPS) {
                    set_state(CRM_STATE_RECOVERY, now);
                }
            }
            break;

        // ---------------------------------------------------------
        // 6. 사고 확정 (에어백 전개)
        // ---------------------------------------------------------
        case CRM_STATE_ACCIDENT_CONFIRM:
            // Action: 에어백, 브레이크등 3 유지
            if (g_cb.deploy_airbag) g_cb.deploy_airbag(1);
            if (g_cb.notify_accident_scale) g_cb.notify_accident_scale(3);
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(3); // 확실하게 3번 킴

            if (fabsf(in->roll_deg) >= ROLLOVER_DEG) {
                set_state(CRM_STATE_ROLLOVER, now);
            }
            break;

        // ---------------------------------------------------------
        // 7. 전복
        // ---------------------------------------------------------
        case CRM_STATE_ROLLOVER:
            if (g_cb.notify_accident_scale) g_cb.notify_accident_scale(3);
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(3); // 3번 유지
            printf("[CRM] ROLLOVER DETECTED! CALL 119!\n");
            break;

        // ---------------------------------------------------------
        // 8. 수습 및 복귀
        // ---------------------------------------------------------
        case CRM_STATE_RECOVERY:
            // 모든 경고 해제
            if (g_cb.send_aeb) g_cb.send_aeb(0);
            if (g_cb.send_brake_lamp_level) g_cb.send_brake_lamp_level(0);
            if (g_cb.control_seatbelt) g_cb.control_seatbelt(0);

            set_state(CRM_STATE_NORMAL, now);
            break;
    }
}