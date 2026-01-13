// src/daemon2.c
#define _GNU_SOURCE

// ===== AI 패킷 헤더 정의 =====
#define HEADER_AI_LANE    0xA1
#define HEADER_AI_OBJ     0xA2

#define BUZZER_GPIO 24

#include <errno.h>
#include <getopt.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <ctype.h>
#include <fcntl.h>      // open, O_RDWR, O_NOCTTY
#include <termios.h>    // termios, tcgetattr, B9600

static volatile int g_trigger_buzzer = 0;
static pthread_mutex_t g_buz_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  g_buz_cv  = PTHREAD_COND_INITIALIZER;

// ===== 모듈 헤더 포함 (I2C/SPI 관련 제거) =====
#include "driving_info_module.h"
#include "bluetooth_module.h"
#include "can_interface_module.h"
#include "collision_risk_module.h"
#include "accident_send_module.h" // 서버 전송용 (LTE 등)
#include "uart_interface.h"       // WL 통신용 (팀원간 통신)

// ===== 설정 구조체 =====
typedef struct {
    int enable_stdout;
    int fake_can_tx;
    const char* can_ifname;
    
    // UART 디바이스 경로
    const char* bt_uart_dev;   // Bluetooth (예: /dev/ttyAMA0)
    const char* wl_uart_dev;   // WL 통신 (예: /dev/ttyAMA1)
    const char* ai_uart_dev;   // AI 수신 (예: /dev/ttyAMA2)
    
    // 통신 속도 (모두 9600 통일)
    int common_baud; 
} daemon_cfg_t;

// ===== 전역 변수 =====
static volatile sig_atomic_t g_stop = 0;
static float g_real_speed_mps = 0.0f;

static int g_is_aeb_active = 0;

// AI 수신 파싱 관련 변수
static int rx_state = 0;        // 0: 헤더찾기, 1:데이터수신
static uint8_t rx_packet_type = 0;
static uint8_t rx_buffer[10];
static int rx_buf_idx = 0;
static int rx_target_len = 0;

static pthread_t g_ai_thr; // AI 수신 스레드
static pthread_t g_buzzer_thr;

// ===== 유틸리티 함수 =====
static uint32_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u);
}

static uint32_t bytes_to_uint32(uint8_t* b) {
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | 
           ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static void gpio_export(int gpio) {
    int fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd != -1) {
        dprintf(fd, "%d", gpio);
        close(fd);
    }
}

static void gpio_set_dir(int gpio, int out) {
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/direction", gpio);
    int fd = open(path, O_WRONLY);
    if (fd != -1) {
        write(fd, out ? "out" : "in", out ? 3 : 2);
        close(fd);
    }
}

static void gpio_set_value(int gpio, int value) {
    char path[64];
    snprintf(path, sizeof(path), "/sys/class/gpio/gpio%d/value", gpio);
    int fd = open(path, O_WRONLY);
    if (fd != -1) {
        write(fd, value ? "1" : "0", 1);
        close(fd);
    }
}

static void* buzzer_task(void* arg) {
    (void)arg;
    
    // 초기화: 핀 활성화 및 끄기
    gpio_export(BUZZER_GPIO);
    usleep(100000); 
    gpio_set_dir(BUZZER_GPIO, 1);
    gpio_set_value(BUZZER_GPIO, 0);

    while (!g_stop) {
        // 신호 올 때까지 대기 (Sleep)
        pthread_mutex_lock(&g_buz_mtx);
        while (!g_trigger_buzzer && !g_stop) {
            pthread_cond_wait(&g_buz_cv, &g_buz_mtx);
        }
        g_trigger_buzzer = 0; // 신호 소비
        pthread_mutex_unlock(&g_buz_mtx);

        if (g_stop) break;

        // 부저 울리기 (0.5초)
        printf("********** BUZZER ON **********\n");
        gpio_set_value(BUZZER_GPIO, 1);
        usleep(1000000); 
        gpio_set_value(BUZZER_GPIO, 0);
    }
    
    // 종료 시 끄기
    gpio_set_value(BUZZER_GPIO, 0);
    return NULL;
}

// ===== AI 데이터 파싱 로직 =====
static void parse_ai_byte(uint8_t byte) {
    // [State 0] 헤더(패킷 타입) 찾기
    if (rx_state == 0) {
        if (byte == HEADER_AI_LANE) {
            rx_packet_type = HEADER_AI_LANE;
            rx_state = 1;
            rx_buf_idx = 0;
            rx_target_len = 1 + 4; // Lane(1) + TS(4)
        }
        else if (byte == HEADER_AI_OBJ) {
            rx_packet_type = HEADER_AI_OBJ;
            rx_state = 1;
            rx_buf_idx = 0;
            rx_target_len = 2 + 4; // Type(1) + Dist(1) + TS(4)
        }
    }
    // [State 1] 데이터 수신
    else if (rx_state == 1) {
        rx_buffer[rx_buf_idx++] = byte;

        // 패킷 완성 시 파싱
        if (rx_buf_idx >= rx_target_len) {
            int time_idx = rx_target_len - 4;
            uint32_t timestamp = bytes_to_uint32(&rx_buffer[time_idx]);
            uint32_t now = now_ms();

            if (rx_packet_type == HEADER_AI_LANE) {
                uint8_t lane = rx_buffer[0];
                if (lane > 0 && lane <= 3) {
                    DIM_update_lane(lane); // 데이터 즉시 업데이트
                    
                    // 출력은 1초에 한 번만 (로그 폭탄 방지)
                    static uint32_t last_print_lane = 0;
                    if (now - last_print_lane >= 1000) {
                        last_print_lane = now;
                        printf("****************Lane Updated: %d ****************\n", lane);
                    }
                }
            }
            else if (rx_packet_type == HEADER_AI_OBJ) {
                uint8_t type = rx_buffer[0]; 
                uint8_t dist = rx_buffer[1]; 
                
                // DIM_update_front_obj(type, dist * 100); // 데이터 즉시 업데이트
                
                // 출력은 1초에 한 번만
                static uint32_t last_print_obj = 0;
                if (now - last_print_obj >= 1000) {
                    last_print_obj = now;
                    printf("******** AI Obj Type: %d ********\n", type);
                }
            }
            // 초기화
            rx_state = 0;
            rx_buf_idx = 0;
        }
    }
}

// ===== 콜백 함수들 =====

// 1. WL UART 수신 데이터 (팀원이 보낸 데이터 등)
static void on_uart_external_data(uint8_t* data, uint16_t len) {
    // WL 프로토콜은 UARTIF 내부에서 처리되거나, 여기서 파싱
    // 필요 시 구현 (현재는 디버그용 출력만)
    // printf("[WL-RX] Recv %d bytes\n", len);
    (void)data; (void)len;
}

// 2. CAN 수신 콜백
static void on_can_ultra_cm(uint16_t raw_mm) { 
    
    DIM_update_ultrasonic(raw_mm);
    // printf("[SENSOR] Ultra: %d mm (%.2f m)\n", raw_mm, raw_mm / 1000.0f);
}

static void on_can_speed(uint32_t v_cmps) { 
    int16_t speed_cmps = (int16_t)v_cmps;
    g_real_speed_mps = (float)speed_cmps / 100.0f;
    uint32_t speed_dim_unit = (uint32_t)(g_real_speed_mps * 100000.0f);  // m/s -> 0.00001 m/s 단위
    DIM_update_speed(speed_dim_unit); 
}

static void on_can_accel_x(int16_t raw, int16_t filt) { (void)raw; (void)filt; }
static void on_can_heading(uint16_t deg) { DIM_update_heading(deg); }
static void on_can_vibration(void) { 

    static uint32_t last_crash_report_ms = 0;
    uint32_t now = now_ms();
    
    printf("COLLISION DETECTED!\n");

    pthread_mutex_lock(&g_buz_mtx);
    g_trigger_buzzer = 1;
    pthread_cond_signal(&g_buz_cv);
    pthread_mutex_unlock(&g_buz_mtx);

    if (now - last_crash_report_ms >= 1000) {
        last_crash_report_ms = now;

        // 현재 차선 가져오기
        uint8_t current_lane = DIM_get_lane();
        if (current_lane == 0) current_lane = 1; // 모르면 1차선이라도 보냄

        // [핵심] 사고 발생(Scale 1) + 차선 정보 전송
        UARTIF_send_my_accident(1, current_lane); 
        
        printf("[WL-3] CRASH REPORT SENT! (Lane: %d)\n", current_lane);
    }

}

// 3. CRM(충돌위험판단) 액션 콜백
static void cb_crm_brake_lamp(int level) {
    canif_brake_mode_t mode = BRAKE_OFF;
    if (level == 1) mode = BRAKE_ON;
    else if (level == 2) mode = BRAKE_BLINK;
    else if (level == 3) {
        // [수정] 충돌/전복 시 '화살표 애니메이션' 모드 전송!
        // 보통 비트마스크라면 4일 확률이 높고, 순차적이면 3입니다.
        // STM32 코드와 약속된 숫자를 넣어야 합니다. (우선 4로 시도, 안 되면 3)
        mode = (canif_brake_mode_t)3; 
    }
    
    // [수정] Warning 해결: 변수 mode를 실제로 사용 (주석 해제)
    CANIF_send_brakelight(mode, (uint16_t)(now_ms() & 0xFFFF));
}

static void cb_crm_aeb(int enable) {
    uint16_t t = (uint16_t)(now_ms() & 0xFFFF);
    if (enable) {
        g_is_aeb_active = 1; // [추가] AEB 켜짐!
        printf("********** AEB TRIGGERED **********\n");
        CANIF_send_aeb_enable(t);

        printf("********** SEATBELT PRETENSION **********\n");
        CANIF_send_seatbelt(1);
    }
    else {
        g_is_aeb_active = 0; // [추가] AEB 꺼짐
        CANIF_send_aeb_disable(t);
        CANIF_send_seatbelt(0);
    }
}

static void cb_crm_airbag(int enable) { (void)enable; }

static void cb_crm_notify_scale(int scale) {
    // 1. 서버 전송 (LTE 등)
    // [수정] Error 해결: (severity_t) 캐스팅 제거. scale(int)을 바로 대입.
    acc_event_t ev = { .severity = scale, .type = ACC_TYPE_HARD_BRAKE };
    ACCSEND_on_event(&ev);

    // 2. UART로 팀원(외부 파이)에게 사고 전파 (WL-3 프로토콜)
    uint8_t current_lane = DIM_get_lane(); 
    if (current_lane == 0) current_lane = 1; 
    
    // UARTIF_send_my_accident(1, current_lane); 
    // printf("[CRM] Action: Notify Scale %d -> Sent to Server & Team(UART)\n", scale);
}

static void cb_crm_seatbelt(int enable) {
    // 방금 can_interface.c에 만든 함수를 호출
    // CANIF_send_seatbelt(enable);
    
    // if (enable) printf("[MAIN] >> Seatbelt LOCK Command Sent! (0x49)\n");
    // else        printf("[MAIN] >> Seatbelt RELEASE Command Sent! (0x49)\n");
}

// 4. Bluetooth 명령 처리
static void on_bt_cmd(const char* cmd) {
    static int current_speed = 0; 
    static int current_turn = 0;

    const char* p = cmd;
    while (*p) {
        char c = *p;
        if (isdigit(c) || c == '-' || c == ' ' || c == '\n' || c == '\r') {
            p++; continue;
        }
        int val = atoi(p + 1); 

        if      (c == 'f' || c == 'F') current_speed = val;
        else if (c == 'b' || c == 'B') current_speed = -val;
        else if (c == 'r' || c == 'R') current_turn = val;
        else if (c == 'l' || c == 'L') current_turn = -val;
        p++;
    }

    if (g_is_aeb_active) {
        current_speed = 0;
        printf("[MAIN] AEB Active! Ignoring BT Throttle.\n");
    }

    // 값 제한 (-100 ~ 100)
    if (current_speed > 100) current_speed = 100;
    if (current_speed < -100) current_speed = -100;
    if (current_turn > 100) current_turn = 100;
    if (current_turn < -100) current_turn = -100;

    // CAN 모터 제어 패킷 생성
    canif_motor4_t m = { .ch = {0,0,0,0} };
    m.ch[0] = (int8_t)current_speed;
    
    if (current_turn < 0) {
        m.ch[2] = (int8_t)(-current_turn); // Left
        m.ch[3] = 0;
    } else {
        m.ch[2] = 0;
        m.ch[3] = (int8_t)(current_turn);  // Right
    }

    CANIF_send_motor4(&m, (uint16_t)(now_ms() & 0xFFFF));
}

// ===== 스레드: AI UART 수신 (Raw /dev/ttyAMA2) =====
static void* ai_rx_thread(void* arg) {
    const char* dev = (const char*)arg;
    printf("[AI-THREAD] Opening %s at 9600 bps...\n", dev);

    int fd = open(dev, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        perror("[AI-THREAD] Open Failed");
        return NULL;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd, &tty) != 0) {
        perror("[AI-THREAD] tcgetattr");
        close(fd);
        return NULL;
    }

    // 9600 Baud Rate 설정
    cfsetospeed(&tty, B9600);
    cfsetispeed(&tty, B9600);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; // 8-bit
    tty.c_iflag &= ~IGNBRK; 
    tty.c_lflag = 0; 
    tty.c_oflag = 0; 
    tty.c_cc[VMIN]  = 1; 
    tty.c_cc[VTIME] = 5; 

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("[AI-THREAD] tcsetattr");
        close(fd);
        return NULL;
    }

    printf("[AI-THREAD] Started Listening on %s\n", dev);

    uint8_t buf[128];
    while (!g_stop) {
        int len = read(fd, buf, sizeof(buf));
        if (len > 0) {
            for (int i = 0; i < len; i++) {
                parse_ai_byte(buf[i]);
            }
        }
        usleep(1000);
    }
    close(fd);
    return NULL;
}

// =============================================================
// MAIN FUNCTION
// =============================================================
int main(int argc, char** argv)
{
    // [설정] 모든 UART 포트를 9600으로 가정
    daemon_cfg_t cfg = {
        .enable_stdout = 1,
        .fake_can_tx = 1,
        .can_ifname = "can0",
        
        .bt_uart_dev = "/dev/ttyAMA0",  // Bluetooth
        .wl_uart_dev = "/dev/ttyAMA1",  // WL (팀원간 통신)
        .ai_uart_dev = "/dev/ttyAMA2",  // AI 수신 (카메라 등)
        
        .common_baud = 9600             // [중요] 모든 UART 속도 통일
    };

    static struct option long_opts[] = {
        {"can-if", required_argument, 0, 1},
        {"bt-dev", required_argument, 0, 2},
        {0,0,0,0}
    };
    int idx, c;
    while((c = getopt_long(argc, argv, "", long_opts, &idx)) != -1) {
        switch(c) {
            case 1: cfg.can_ifname = optarg; break;
            case 2: cfg.bt_uart_dev = optarg; break;
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    printf("******************** DAEMON STARTED (ALL UART 9600) ********************\n");

    pthread_create(&g_buzzer_thr, NULL, buzzer_task, NULL);
    printf(" - CAN: %s\n", cfg.can_ifname);
    printf(" - BT : %s\n", cfg.bt_uart_dev);
    printf(" - WL : %s\n", cfg.wl_uart_dev);
    printf(" - AI : %s\n", cfg.ai_uart_dev);

    // 1. 모듈 초기화
    DIM_init();

    // 2. CAN 초기화
    canif_rx_handlers_t can_rxh = {
        .on_ultrasonic_cm = on_can_ultra_cm, 
        .on_speed_q4 = on_can_speed,
        .on_accel_x = on_can_accel_x, 
        .on_heading_deg = on_can_heading,
        .on_vibration = on_can_vibration
    };
    canif_config_t can_cfg = { .ifname = cfg.can_ifname, .motor_map = {0,1,2,3} };
    if(CANIF_init(&can_cfg, &can_rxh) != 0) fprintf(stderr, "CANIF Init Failed\n");

    // 3. CRM 초기화
    crm_callbacks_t crm_cb = {
        .send_brake_lamp_level = cb_crm_brake_lamp, 
        .send_aeb = cb_crm_aeb,
        .notify_accident_scale = cb_crm_notify_scale, 
        .deploy_airbag = cb_crm_airbag,
        .control_seatbelt = cb_crm_seatbelt
    };
    crm_config_t crm_cfg = { .period_ms=50, .max_data_age_ms=500 };
    CRM_init(&crm_cfg, &crm_cb);

    // 4. Bluetooth 초기화 (9600)
    bt_config_t bt_cfg = { .uart_dev = cfg.bt_uart_dev, .baud = cfg.common_baud, .enable_stdout = 1 };
    if(BT_init(&bt_cfg, on_bt_cmd) != 0) fprintf(stderr, "BT Init Failed\n");

    // 5. WL UART 초기화 (9600)
    uartif_config_t uart_cfg = {
        .dev_path = cfg.wl_uart_dev, 
        .baudrate = cfg.common_baud // 9600
    };
    uartif_rx_handlers_t uart_hdl = { .on_data = on_uart_external_data };

    if (UARTIF_init(&uart_cfg, &uart_hdl) == 0) {
        UARTIF_start();
        printf("[MAIN] WL UART Started on %s\n", uart_cfg.dev_path);
    }

    // 6. 시스템 시작
    CANIF_start();
    CRM_start();
    BT_start();
    
    // AI 수신 스레드 생성 (9600)
    pthread_create(&g_ai_thr, NULL, ai_rx_thread, (void*)cfg.ai_uart_dev);

    // Loop Variables
    uint32_t last_step = 0;
    uint32_t start_time = now_ms();
    uint32_t last_wl4_tx = 0;
    uint32_t last_wl3_tx = 0;
    uint32_t last_print_ms = 0;

    // ================= LOOP =================
    while(!g_stop) {
        uint32_t now = now_ms();
        uint32_t elapsed = now - start_time;

        // [시나리오 1] 10초 후 지자기(WL-4) 전송 (1초 간격) -> UART
        if (elapsed > 10000 && (now - last_wl4_tx >= 5020)) { 
            last_wl4_tx = now;
            
            static uint16_t sim_heading = 30;
            // sim_heading = (sim_heading + 10) % 360; 

            UARTIF_send_my_heading(sim_heading);
            printf("[WL-4] 지자기 UART: %d deg\n", sim_heading);
        }

        // // [시나리오 2] 10초 후 사고(WL-3) 전송 (2초 간격) -> UART
        // if (elapsed > 10000 && (now - last_wl3_tx >= 980)) {
        //     last_wl3_tx = now;
        //     uint8_t current_lane = DIM_get_lane();

        //     if (current_lane == 0) current_lane = 1;

        //     UARTIF_send_my_accident(1, current_lane); 
            
        //     printf("[WL-3] TX AI Lane: %d\n", current_lane);

        //     // UARTIF_send_my_accident(1, 2); 
        //     // printf("[WL-3] TX 차선 SENT!\n");
        // }

        // [기본] 센서 데이터 업데이트 및 충돌 판단 (50ms)
        if((now - last_step) >= 50) {
            last_step = now;
            dim_snapshot_t snap;
            if(DIM_get_snapshot(&snap) == 0) {
                crm_inputs_t in;
                in.dist_m = snap.ultra_dist_mm / 1000.0f;
                in.rel_speed_mps = snap.car_speed_1e5_mps / 100000.0f;
                // in.rel_accel_mps2 = 0.0f;
                // in.object_present = (snap.front_obj.type != DIM_OBJ_NONE);
                in.timestamp_ms = now;
                CRM_update_inputs(&in);
            }
        }

        // [디버그] 상태 모니터링 출력 (2초)
        if (now - last_print_ms >= 3000) {
            last_print_ms = now;
            
            dim_snapshot_t s;
            if (DIM_get_snapshot(&s) == 0) {
                // printf("-------------------------------\n");
                // printf("\n--- [STATUS] Time: %.1f s ---\n", elapsed/1000.0f);
                // printf(" - Speed: %.2f m/s\n", g_real_speed_mps);
                // printf(" - Heading: %u deg\n", s.heading_deg);
                // printf(" - Lane: %d\n", s.lane);
                // printf("-------------------------------\n");
            }
        }

        usleep(5000); // CPU Yield
    }

    printf("STOPPING...\n");
    
    pthread_mutex_lock(&g_buz_mtx);
    // g_stop이 1이 되었으므로 signal만 보내면 스레드가 깨어나서 종료 조건을 확인함
    pthread_cond_signal(&g_buz_cv); 
    pthread_mutex_unlock(&g_buz_mtx);

    // 이제 안전하게 조인 가능
    pthread_join(g_buzzer_thr, NULL);
    BT_stop();
    CRM_stop();
    CANIF_stop();
    DIM_deinit();
    UARTIF_stop();
    
    return 0;
}