// src/bluetooth_module.c
#define _GNU_SOURCE
#include "bluetooth_module.h"
#include <pthread.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>

static bt_config_t g_cfg;
static bt_on_cmd_fn g_cb = NULL;
static pthread_t g_thr;
static int g_running = 0;
static int g_fd = -1;

static speed_t baud_to_speed(int baud) {
    switch(baud) {
        case 9600: return B9600; case 115200: return B115200; default: return B9600;
    }
}

static int internal_bt_open(const char *dev, int baud) {
    int fd = open(dev, O_RDONLY | O_NOCTTY);
    if(fd < 0) return -1;
    struct termios t;
    if(tcgetattr(fd, &t) < 0) { close(fd); return -1; }
    cfmakeraw(&t);
    cfsetospeed(&t, baud_to_speed(baud));
    cfsetispeed(&t, baud_to_speed(baud));
    
    // [중요] 한 글자라도 들어오면 리턴 (Blocking)
    t.c_cc[VMIN]=1; t.c_cc[VTIME]=0; 
    
    if(tcsetattr(fd, TCSANOW, &t) < 0) { close(fd); return -1; }
    return fd;
}

static void* bt_rx_thread(void* arg) {
    (void)arg;
    g_fd = internal_bt_open(g_cfg.uart_dev, g_cfg.baud);
    if(g_fd < 0) { fprintf(stderr, "[BT] Open failed\n"); return NULL; }
    printf("[BT] Started on %s (String Mode)\n", g_cfg.uart_dev);

    // [수정] 버퍼링 로직 추가
    char buf[128];
    int idx = 0;

    while(g_running) {
        char ch;
        int n = read(g_fd, &ch, 1);
        if(n <= 0) {
             usleep(10000); 
             continue;
        }

        // 개행 문자(\n, \r)를 만나면 명령 완성으로 판단
        if (ch == '\n' || ch == '\r') {
            if (idx > 0) {
                buf[idx] = '\0'; // 문자열 종료
                if (g_cb) g_cb(buf); // 콜백 호출 ("f100" 전달)
                idx = 0; // 버퍼 초기화
            }
        } 
        else {
            // 버퍼에 담기 (Overflow 방지)
            if (idx < (int)(sizeof(buf) - 1)) {
                buf[idx++] = ch;
            }
        }
    }
    if(g_fd >= 0) close(g_fd);
    return NULL;
}

int BT_init(const bt_config_t* cfg, bt_on_cmd_fn cb) {
    if(!cfg) return -1;
    g_cfg = *cfg; g_cb = cb;
    return 0;
}
int BT_start(void) {
    if(g_running) return 0;
    g_running = 1;
    return pthread_create(&g_thr, NULL, bt_rx_thread, NULL) == 0 ? 0 : -1;
}
void BT_stop(void) {
    if (!g_running) return;
    g_running = 0;
    if (g_fd >= 0) {
        close(g_fd); // blocking read 깨우기
        g_fd = -1;
    }
    pthread_join(g_thr, NULL);
}