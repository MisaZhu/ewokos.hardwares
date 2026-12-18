/* Read-only ACPI EC RAM probe via ports 0x62/0x66. */
#include <bsp/x86_pio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

#define EC_DATA 0x62
#define EC_SC   0x66
#define EC_IBF  0x02
#define EC_OBF  0x01
#define EC_RD   0x80

static int wait_ibf(void) {
    for(int i = 0; i < 100000; i++) {
        if(!(x86_inb(EC_SC) & EC_IBF))
            return 0;
        usleep(1);
    }
    return -1;
}

static int ec_read_ram(uint8_t addr, uint8_t *val) {
    if(wait_ibf() != 0)
        return -1;
    x86_outb(EC_SC, EC_RD);
    if(wait_ibf() != 0)
        return -1;
    x86_outb(EC_DATA, addr);
    for(int i = 0; i < 100000; i++) {
        uint8_t s = x86_inb(EC_SC);
        if(s & EC_OBF) {
            *val = x86_inb(EC_DATA);
            return 0;
        }
        usleep(1);
    }
    return -1;
}

int main(void) {
    uint8_t ec[256];
    for(int i = 0; i < 256; i++)
        ec[i] = 0;
    int fail = -1;
    for(int i = 0; i < 256; i++) {
        if(ec_read_ram((uint8_t)i, &ec[i]) != 0) {
            fail = i;
            break;
        }
    }
    printf("ecinfo: status=%02x read=%d\n", (unsigned)x86_inb(EC_SC), fail < 0 ? 256 : fail);
    for(int i = 0; i < 256; i += 16) {
        printf("ecinfo: %02x:", (unsigned)i);
        for(int j = 0; j < 16; j++)
            printf(" %02x", (unsigned)ec[i + j]);
        printf("\n");
    }
    printf("ecinfo: sample 37=%02x 38=%02x 62=%02x 70=%02x\n",
            (unsigned)ec[0x37], (unsigned)ec[0x38],
            (unsigned)ec[0x62], (unsigned)ec[0x70]);
    printf("ecinfo: tctl_ec=%uC (0x62=%02x 0x70=%02x) "
           "aux_temp=%uC (0x37=%02x 0x38=%02x)\n",
            (unsigned)ec[0x62], (unsigned)ec[0x62], (unsigned)ec[0x70],
            (unsigned)ec[0x37], (unsigned)ec[0x37], (unsigned)ec[0x38]);
    unsigned fan1 = ((unsigned)ec[0x76] << 8) | ec[0x77];
    unsigned fan2 = ((unsigned)ec[0x78] << 8) | ec[0x79];
    printf("ecinfo: fan1_rpm=%u fan2_rpm=%u (0x76/77, 0x78/79)\n", fan1, fan2);
    return fail < 0 ? 0 : 1;
}
