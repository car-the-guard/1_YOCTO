#include "uart_interface.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <pthread.h>
#include <errno.h>

#define WL3_UART_HEADER  (3)
typedef struct __attribute__((packed)) {
    uint8_t  accident_type;
    uint16_t debug_time;
    uint8_t  sev_action;
    uint8_t  lane;
    uint16_t dir_rsv;
    uint64_t accident_time;
    uint64_t accident_id;
} wl3_packet_t;

// 내부 변수
static int g_uart_fd = -1;
static volatile int g_stop_flag = 0;
static pthread_t g_rx_thread;
static uartif_rx_handlers_t g_handlers = {0};

// 수신 스레드 함수
static void* rx_thread_func(void* arg) {
    (void)arg;
    uint8_t rx_buffer[256];

    while (!g_stop_flag) {
        if (g_uart_fd < 0) {
            usleep(100000);
            continue;
        }

        // [수정] Raw 데이터를 읽어서 바로 넘깁니다.
        int len = read(g_uart_fd, rx_buffer, sizeof(rx_buffer));
        
        if (len > 0) {
            // 콜백 함수가 등록되어 있다면 호출
            if (g_handlers.on_data) {
                g_handlers.on_data(rx_buffer, (uint16_t)len);
            }
        }
        
        usleep(1000); // CPU 점유율 방지
    }
    return NULL;
}

int UARTIF_init(const uartif_config_t* cfg, const uartif_rx_handlers_t* handlers) {
    if (!cfg || !cfg->dev_path) return -1;

    // 핸들러 저장
    if (handlers) {
        g_handlers = *handlers;
    }

    // UART 열기
    g_uart_fd = open(cfg->dev_path, O_RDWR | O_NOCTTY | O_NDELAY);
    if (g_uart_fd < 0) {
        perror("[UARTIF] Open Failed");
        return -1;
    }

    // UART 설정 (Termios)
    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(g_uart_fd, &tty) != 0) {
        perror("[UARTIF] tcgetattr");
        return -1;
    }

    // Baudrate 설정
    speed_t speed;
    switch(cfg->baudrate) {
        case 9600: speed = B9600; break;
        case 115200: speed = B115200; break;
        default: speed = B9600; 
    }
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // 8N1 설정 (8 Data bits, No parity, 1 Stop bit)
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    
    // Flow Control 끄기
    tty.c_cflag &= ~CRTSCTS;
    
    // Raw Mode 설정 (중요!)
    tty.c_lflag = 0; // No canonical, no echo
    tty.c_oflag = 0; // No remapping
    tty.c_iflag &= ~(IXON | IXOFF | IXANY); // No software flow control

    // 읽기 타임아웃 설정
    tty.c_cc[VMIN] = 0;  // Non-blocking read
    tty.c_cc[VTIME] = 1; // 0.1 seconds read timeout

    tty.c_cflag |= (CLOCAL | CREAD);

    if (tcsetattr(g_uart_fd, TCSANOW, &tty) != 0) {
        perror("[UARTIF] tcsetattr");
        return -1;
    }

    // Non-blocking 플래그 제거 (read에서 대기하도록 하려면)
    // fcntl(g_uart_fd, F_SETFL, 0);

    return 0;
}

int UARTIF_start(void) {
    g_stop_flag = 0;
    if (pthread_create(&g_rx_thread, NULL, rx_thread_func, NULL) != 0) {
        perror("[UARTIF] Thread Create Failed");
        return -1;
    }
    return 0;
}

void UARTIF_stop(void) {
    g_stop_flag = 1;
    pthread_join(g_rx_thread, NULL);
    if (g_uart_fd >= 0) {
        close(g_uart_fd);
        g_uart_fd = -1;
    }
}

// [송신용] WL-3 (내 사고 정보) 전송
// int UARTIF_send_my_accident(uint8_t accident_type, uint8_t lane) {
//     if (g_uart_fd < 0) return -1;

    

//     // 패킷 구조: [HEADER 0xB1] [TYPE] [LANE] (총 3바이트 예시)
//     // *주의: 받는 쪽(Outer Pi)과 프로토콜이 맞아야 함
//     uint8_t packet[3];
//     packet[0] = 3; // 예: WL-3 헤더
//     packet[1] = accident_type;
//     packet[2] = lane;
    
//     int sent = write(g_uart_fd, packet, 3);

//     // printf("wl-3 패킷 보냄 %d\n", sent);
//     return (sent == 3) ? 0 : -1;
// }

// int UARTIF_send_my_accident(uint8_t accident_type, uint8_t lane) {
//     if (g_uart_fd < 0) return -1;

//     // 1. 부족한 데이터 채우기 (함수 인자에 없으므로 임시 생성)
//     // 실제로는 time(NULL)이나 시스템 틱을 넣어야 하지만, 일단 0으로 초기화
//     uint16_t debug_time = 0;   
//     uint8_t sev_action = 0;    // 심각도/액션 (필요시 인자로 추가)
//     uint16_t dir_rsv = 0;      // 예비 공간
//     uint64_t accident_time = 0; // 사고 시간 (64bit)
//     uint64_t accident_id = 1;   // 사고 ID (64bit)

//     // 2. 패킷 생성
//     // 구조: [HEADER(1)] + [DATA(23)] = 총 24바이트
//     uint8_t buf[24]; 
    
//     // [Byte 0] UART 헤더 (WL-3 식별용, 기존 3 유지)
//     buf[0] = debug_time & 0xFF;

//     // [Byte 1-23] I2C 코드의 구조를 그대로 적용 (Offset +1)
    
//     // debug_time (Little Endian)
//     buf[1] = (debug_time >> 8) & 0xFF;
//     buf[2] = accident_type;

//     // Core Info
//     buf[3] = sev_action;
//     buf[4] = lane;
//     buf[5] = dir_rsv & 0xFF; // 상위 9

//     // dir_rsv (Little Endian)
//     buf[6] = dir_rsv & 0xFF; // rsrv 하위 7bit
//     buf[7] = (dir_rsv >> 8) & 0xFF; // 8byte 붙히기
//     buf[8] = (dir_rsv & 0xFF;// 8byte 붙히기

//     // Accident Time (64bit, Little Endian)
//     for(int i=0; i<8; i++) {
//         buf[8+i] = (accident_time >> (i*8)) & 0xFF;
//     }

//     // Accident ID (64bit, Little Endian)
//     for(int i=0; i<8; i++) {
//         buf[16+i] = (accident_id >> (i*8)) & 0xFF;
//     }

//     // 3. 전송 (총 24바이트)
//     int sent = write(g_uart_fd, buf, sizeof(buf));
    
//     // 디버깅용 출력 (Hex로 확인해야 함)
//      printf("[UART-WL3] Sent 24 Bytes, Type=%d Lane=%d\n", accident_type, lane);

//     return (sent == sizeof(buf)) ? 0 : -1;
// }

int UARTIF_send_my_accident(uint8_t accident_type, uint8_t lane)
{
    if (g_uart_fd < 0) return -1;

    wl3_packet_t p;
    memset(&p, 0, sizeof(p));

    p.accident_type  = accident_type; // Accident type
    p.debug_time     = 0;
    p.sev_action     = 0;
    p.lane           = lane;
    p.dir_rsv        = 0;
    p.accident_time  = 0;
    p.accident_id    = 0x9999999999999999ULL;

    uint8_t buf[1 + sizeof(wl3_packet_t)];
    buf[0] = WL3_UART_HEADER;
    memcpy(&buf[1], &p, sizeof(p));

    int sent = write(g_uart_fd, buf, sizeof(buf));
    return (sent == (int)sizeof(buf)) ? 0 : -1;
}

// [송신용] WL-4 (내 주행 정보/Heading) 전송
int UARTIF_send_my_heading(uint16_t heading) {
    if (g_uart_fd < 0) return -1;

    // 패킷 구조: [HEADER 0xB2] [Heading H] [Heading L]
    uint8_t packet[4];
    // packet[0] = 4; // 예: WL-4 헤더
    // packet[1] = ;

    // *((uint16_t*)packet) = heading;
    packet[0] = (heading >> 8) & 0xFF;
    packet[1] = (heading) & 0xFF;
    packet[0] |= 4;

    packet[2] = (heading >> 8) & 0xFF;
    packet[3] = heading & 0xFF;

    int sent = write(g_uart_fd, packet, 3);
    return (sent == 3) ? 0 : -1;
}