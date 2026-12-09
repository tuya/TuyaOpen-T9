#include <stddef.h>
#include <string.h>

#ifndef TEST_IPERF_ARGS_HOST_TEST
#include "cli.h"
#include "cli_tuya_test.h"

extern void iperf(char *pcWriteBuffer, int xWriteBufferLen, int argc, char **argv);
#endif

#define IPERF_ARGS_MAX 24

typedef struct {
    int argc;
    char *argv[IPERF_ARGS_MAX + 1];
    char opt[IPERF_ARGS_MAX][3];
} iperf_args_t;

/*
 * 把 Tuya CLI 的粘连短选项拆成原厂 iperf() 能识别的独立 argv：
 *   -b40M -> -b 40M   -i1 -> -i 1   -t2000 -> -t 2000
 *   -c192.168.1.101 -> -c 192.168.1.101   -l1024 -> -l 1024   -p5001 -> -p 5001
 * 只拆“短选项 + 数字粘连”，因此 --stop/-stop/-pri/-ips/-tos 原样通过。
 * 依赖 C argv 终止约定：写入 argv[argc] = NULL（原厂裸 -b / config 会读它）。
 */
static int iperf_args_normalize(int argc, char **argv, iperf_args_t *out)
{
    int n = 0;
    int opt_idx = 0;

    if (argc <= 0 || argv == NULL || out == NULL) {
        return -1;
    }

    for (int i = 0; i < argc; i++) {
        char *arg = argv[i];

        if (i > 0 && arg != NULL && arg[0] == '-' && arg[1] != '-' &&
            arg[1] != '\0' && arg[2] != '\0' &&
            strchr("bciltp", arg[1]) != NULL &&
            arg[2] >= '0' && arg[2] <= '9') {
            if (n + 2 > IPERF_ARGS_MAX || opt_idx >= IPERF_ARGS_MAX) {
                return -1;
            }
            out->opt[opt_idx][0] = arg[0];
            out->opt[opt_idx][1] = arg[1];
            out->opt[opt_idx][2] = '\0';
            out->argv[n++] = out->opt[opt_idx++];
            out->argv[n++] = &arg[2];
        } else {
            if (n + 1 > IPERF_ARGS_MAX) {
                return -1;
            }
            out->argv[n++] = arg;
        }
    }

    out->argv[n] = NULL;
    out->argc = n;
    return 0;
}

#ifndef TEST_IPERF_ARGS_HOST_TEST
void cli_iperf_cmd(char *pcWriteBuffer, int xWriteBufferLen, int argc, char **argv)
{
    iperf_args_t norm;

    if (iperf_args_normalize(argc, argv, &norm) != 0) {
        bk_printf("iperf: too many arguments\r\n");
        return;
    }

    iperf(pcWriteBuffer, xWriteBufferLen, norm.argc, norm.argv);
}
#endif
