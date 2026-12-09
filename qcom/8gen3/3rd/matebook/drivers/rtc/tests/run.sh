#!/bin/sh
# Host tests for the rtc driver.  No hardware, no cross compiler.
set -eu
cd "$(dirname "$0")"

cc -std=c99 -Wall -Wextra -Werror -I.. -I stubs \
  gaokun_rtc_test.c -o gaokun_rtc_test
./gaokun_rtc_test
rm -f gaokun_rtc_test

cc -std=c99 -Wall -Wextra -Werror -I.. \
  ../rtc_time.c rtc_time_test.c -o rtc_time_test
./rtc_time_test
rm -f rtc_time_test
