#include <ewoksys/vdevice.h>
#include <ewoksys/proto.h>
#include <ewoksys/usbhci.h>
#include <stdio.h>

int main(void) {
    proto_t in, out;
    PF->init(&in);
    PF->init(&out);
    int r = dev_cntl("/dev/hid0", USBHCI_CMD_INFO, &in, &out);
    if(r == 0) {
        int claimed = proto_read_int(&out);
        int ready = proto_read_int(&out);
        int vid = proto_read_int(&out);
        int pid = proto_read_int(&out);
        printf("btinfo: info r=0 claimed=%d ready=%d vid=%04x pid=%04x\n",
                claimed, ready, vid & 0xffff, pid & 0xffff);
    } else {
        printf("btinfo: info r=%d\n", r);
    }
    PF->init(&in);
    PF->init(&out);
    r = dev_cntl("/dev/hid0", USBHCI_CMD_DIAG, &in, &out);
    if(r == 0) {
        const char *s = proto_read_str(&out);
        printf("btinfo: diag '%s'\n", s ? s : "(null)");
    } else {
        printf("btinfo: diag r=%d\n", r);
    }
    return 0;
}
