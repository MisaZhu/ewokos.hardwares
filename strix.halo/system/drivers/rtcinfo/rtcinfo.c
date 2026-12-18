/* CMOS RTC (PNP0B00) reader on x86 I/O ports 0x70/0x71. */
#include <bsp/x86_pio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

static uint8_t cmos_rd(uint8_t reg) {
    x86_outb(0x70, (uint8_t)(reg & 0x7fu));
    usleep(2);
    return x86_inb(0x71);
}
static uint8_t bcd2bin(uint8_t v) {
    return (uint8_t)((v & 0x0fu) + ((v >> 4) * 10u));
}
static int64_t days_from_civil(int y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153u * (m + (m > 2 ? (unsigned)-3 : 9u)) + 2u) / 5u + d - 1u;
    unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return (int64_t)era * 146097 + (int64_t)doe - 719468;
}
int main(void) {
    for(int i = 0; i < 100000; i++) {
        if(!(cmos_rd(0x0a) & 0x80u))
            break;
        usleep(10);
    }
    uint8_t sec = cmos_rd(0x00), min = cmos_rd(0x02), hour = cmos_rd(0x04);
    uint8_t day = cmos_rd(0x07), mon = cmos_rd(0x08), year = cmos_rd(0x09);
    uint8_t century = cmos_rd(0x32);
    uint8_t st = cmos_rd(0x0b);
    int pm = 0;
    if(!(st & 0x02u)) {
        pm = (hour & 0x80u) != 0;
        hour &= 0x7fu;
    }
    if(!(st & 0x04u)) {
        sec = bcd2bin(sec); min = bcd2bin(min); hour = bcd2bin(hour);
        day = bcd2bin(day); mon = bcd2bin(mon); year = bcd2bin(year);
        if(century != 0xffu)
            century = bcd2bin(century);
    }
    if(!(st & 0x02u)) {
        if(hour == 12)
            hour = 0;
        if(pm)
            hour += 12;
    }
    int yy;
    if(century != 0xffu && century <= 99u)
        yy = (int)century * 100 + year;
    else
        yy = (year < 70u ? 2000 : 1900) + year;
    if(mon < 1 || mon > 12 || day < 1 || day > 31 || hour > 23 ||
            min > 59 || sec > 59) {
        printf("rtcinfo: invalid rtc status_a=%02x status_b=%02x\n",
                (unsigned)cmos_rd(0x0a), (unsigned)st);
        return 1;
    }
    int64_t days = days_from_civil(yy, mon, day);
    int64_t epoch = days * 86400 + (int64_t)hour * 3600 +
            (int64_t)min * 60 + sec;
    printf("rtcinfo: utc=%04d-%02u-%02u %02u:%02u:%02u epoch=%lld "
           "century=%02x status_b=%02x\n",
            yy, (unsigned)mon, (unsigned)day, (unsigned)hour,
            (unsigned)min, (unsigned)sec, (long long)epoch,
            (unsigned)century, (unsigned)st);
    return 0;
}
