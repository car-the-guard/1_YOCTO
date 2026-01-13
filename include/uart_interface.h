#ifndef UART_INTERFACE_H
#define UART_INTERFACE_H

#include <stdint.h>

// 설정 구조체
typedef struct {
    const char* dev_path;
    int baudrate;         
} uartif_config_t;

// [수신용] 아우터 파이에서 오는 외부 사고/경고 정보 (WL-2 기반)
typedef struct {
    uint16_t distance; // 거리 (m)
    uint8_t  lane;     // 차선
    uint8_t  severity; // 심각도
} external_info_t;

// 수신된 데이터를 처리할 콜백 함수 타입 정의
typedef void (*uart_on_external_data_fn)(uint8_t* data, uint16_t len);

// 핸들러 구조체
typedef struct {
    uart_on_external_data_fn on_data; // 외부 데이터 수신 시 호출
} uartif_rx_handlers_t;

// 함수 선언
int  UARTIF_init(const uartif_config_t* cfg, const uartif_rx_handlers_t* handlers);
int  UARTIF_start(void);
void UARTIF_stop(void);

// [송신용] 내 사고 정보를 아우터 파이로 전송 (WL-3 프로토콜)
// accident_type: 1=정차, 2=사고, 3=공사 등
int UARTIF_send_my_accident(uint8_t accident_type, uint8_t lane);

// [송신용] 내 주행 방향 전송 (WL-4 프로토콜, 아우터 파이 필터링용)
int UARTIF_send_my_heading(uint16_t heading);

#endif