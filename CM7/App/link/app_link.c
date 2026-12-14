#include "app_link.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    const char *name;
    app_cmd_fn  fn;
    const char *help;
} AppCmd;

static AppCmd   s_cmds[APP_LINK_MAX_CMDS];
static int      s_ncmds;
static FrameParser s_parser;
static ParsedFrame s_frame;
static uint8_t  s_tx_seq;
static uint8_t  s_tx_buf[PROTO_MAX_FRAME_WIRE];

/* 받은 명령 줄 (인터럽트 → 작업). 한 칸에 한 줄 */
static char     s_cmd_q[APP_LINK_CMD_QUEUE][PROTO_MAX_PAYLOAD + 1];
static volatile uint8_t s_q_head, s_q_tail;

__attribute__((weak)) bool app_link_port_write(const uint8_t *data, size_t len)
{
    (void)data; (void)len;
    return false;   /* 6단계 전: 나가는 곳 없음 */
}

static int cmd_help(int argc, char **argv)
{
    (void)argc; (void)argv;
    for (int i = 0; i < s_ncmds; i++) {
        app_link_printf("%-16s %s\n", s_cmds[i].name, s_cmds[i].help ? s_cmds[i].help : "");
    }
    return 0;
}

static int cmd_version(int argc, char **argv)
{
    (void)argc; (void)argv;
    app_link_printf("DAPPEM STM32H755 (port from ESP32 2026.06.24), build %s %s\n", __DATE__, __TIME__);
    return 0;
}

void app_link_init(void)
{
    frame_parser_init(&s_parser);
    s_ncmds = 0;
    s_q_head = s_q_tail = 0;
    app_link_register("help", cmd_help, "명령 목록");
    app_link_register("version", cmd_version, "펌웨어 판");
}

bool app_link_register(const char *name, app_cmd_fn fn, const char *help)
{
    if (s_ncmds >= APP_LINK_MAX_CMDS || name == NULL || fn == NULL) {
        return false;
    }
    s_cmds[s_ncmds++] = (AppCmd){ name, fn, help };
    return true;
}

void app_link_rx_bytes(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        if (frame_parser_feed(&s_parser, data[i], &s_frame) != 1) {
            continue;
        }
        if (s_frame.type != MSG_CONSOLE_CMD) {
            continue;   /* 지금은 명령만 받음 */
        }
        uint8_t next = (uint8_t)((s_q_head + 1u) % APP_LINK_CMD_QUEUE);
        if (next == s_q_tail) {
            continue;   /* 줄이 꽉 참 → 버림 */
        }
        memcpy(s_cmd_q[s_q_head], s_frame.payload, s_frame.pay_len);
        s_cmd_q[s_q_head][s_frame.pay_len] = '\0';
        s_q_head = next;
    }
}

static void run_line(char *line)
{
    char *argv[APP_LINK_MAX_ARGS];
    int argc = 0;
    for (char *tok = strtok(line, " \t\r\n"); tok != NULL && argc < APP_LINK_MAX_ARGS; tok = strtok(NULL, " \t\r\n")) {
        argv[argc++] = tok;
    }
    if (argc == 0) {
        return;
    }
    for (int i = 0; i < s_ncmds; i++) {
        if (strcmp(argv[0], s_cmds[i].name) == 0) {
            int rc = s_cmds[i].fn(argc, argv);
            if (rc != 0) {
                app_link_printf("Command returned non-zero error code: 0x%x\n", rc);
            }
            return;
        }
    }
    app_link_printf("Unrecognized command: %s\n", argv[0]);
}

void app_link_poll(void)
{
    while (s_q_tail != s_q_head) {
        run_line(s_cmd_q[s_q_tail]);
        s_q_tail = (uint8_t)((s_q_tail + 1u) % APP_LINK_CMD_QUEUE);
    }
}

bool app_link_send(MessageType type, const void *payload, uint16_t len)
{
    size_t n = 0;
    if (!proto_build_frame(s_tx_buf, &n, type, s_tx_seq, payload, len)) {
        return false;
    }
    s_tx_seq++;
    return app_link_port_write(s_tx_buf, n);
}

int app_link_printf(const char *fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return n;
    }
    if (n >= (int)sizeof buf) {
        n = (int)sizeof buf - 1;
    }
    app_link_send(MSG_CONSOLE_TEXT, buf, (uint16_t)n);
    return n;
}
