#include <ewoksys/vdevice.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv) {
    if(argc < 2) {
        printf("btctl: usage: btctl <command...>\n");
        return 1;
    }
    char cmd[128] = "";
    for(int i = 1; i < argc; i++) {
        if(i > 1)
            strncat(cmd, " ", sizeof(cmd) - strlen(cmd) - 1);
        strncat(cmd, argv[i], sizeof(cmd) - strlen(cmd) - 1);
    }
    char *ret = dev_cmd("/dev/bt0", cmd);
    printf("btctl: %s -> %s", cmd, ret ? ret : "(null)");
    if(ret == NULL || ret[0] == 0 || ret[strlen(ret) - 1] != '\n')
        printf("\n");
    free(ret);
    return 0;
}
