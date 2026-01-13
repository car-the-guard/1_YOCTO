#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 차선: 3차선 기준
typedef enum {
    DIM_LANE_UNKNOWN = 0,
    DIM_LANE_1 = 1,
    DIM_LANE_2 = 2,
    DIM_LANE_3 = 3
} dim_lane_t;

// 전방 객체 종류
typedef enum {
    DIM_OBJ_NONE = 0,
    DIM_OBJ_OBSTACLE,
    DIM_OBJ_CONE,
    DIM_OBJ_UNKNOWN
} dim_obj_type_t;

// 전방 객체 구조체
typedef struct {
    dim_obj_type_t type;
    uint8_t  confidence_pct;  // 0~100
    int16_t  rel_lane;        // -1:좌, 0:내차선, +1:우
    uint16_t dist_cm;         // 객체까지 거리(cm)
} dim_front_object_t;

// 전체 스냅샷
typedef struct {
    dim_lane_t lane;              // 현재 주행 차선
    dim_front_object_t front_obj; // 전방 객체
    uint32_t car_speed_1e5_mps;   // 차량 속도
    uint16_t ultra_dist_mm;       // 초음파 거리
    uint16_t heading_deg;         // 지자기 방향

    double gps_lat;
    double gps_lon;

    // 타임스탬프
    uint32_t ts_lane_ms;
    uint32_t ts_obj_ms;
    uint32_t ts_speed_ms;
    uint32_t ts_ultra_ms;
    uint32_t ts_heading_ms;

    uint32_t seq;                 // 업데이트 카운터
} dim_snapshot_t;

// init/deinit
int  DIM_init(void);
void DIM_deinit(void);

// 업데이트
void DIM_update_lane(dim_lane_t lane);
void DIM_update_front_object(const dim_front_object_t* obj); // 기존: 구조체로 업데이트
void DIM_update_speed(uint32_t speed_1e5_mps);
void DIM_update_ultrasonic(uint16_t dist_mm);
void DIM_update_heading(uint16_t heading_deg);

// [추가] AI 패킷 수신용 (Raw data -> Struct 변환 업데이트)
void DIM_update_front_obj(uint8_t type, uint16_t dist_cm);

// [추가] GPS 업데이트
void DIM_update_gps(double lat, double lon);

// 조회
int  DIM_get_snapshot(dim_snapshot_t* out);
dim_lane_t DIM_get_lane(void);
uint32_t   DIM_get_speed(void);
uint16_t   DIM_get_ultrasonic(void);
uint16_t   DIM_get_heading(void);
int        DIM_get_front_object(dim_front_object_t* out);

// 신선도 체크
int DIM_is_fresh_lane(uint32_t max_age_ms);
int DIM_is_fresh_speed(uint32_t max_age_ms);
int DIM_is_fresh_ultra(uint32_t max_age_ms);
int DIM_is_fresh_heading(uint32_t max_age_ms);
int DIM_is_fresh_obj(uint32_t max_age_ms);

#ifdef __cplusplus
}
#endif