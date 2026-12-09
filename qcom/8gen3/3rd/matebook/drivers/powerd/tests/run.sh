#!/bin/sh
# Host tests for the powerd driver.  No hardware, no cross compiler.
set -eu
cd "$(dirname "$0")"

cc -std=c99 -Wall -Wextra -Werror -I.. \
  ../gaokun_i2c.c gaokun_i2c_test.c -o gaokun_i2c_test
./gaokun_i2c_test
rm -f gaokun_i2c_test

cc -std=c99 -Wall -Wextra -Werror -I.. -I stubs \
  ../gaokun_ec.c ../gaokun_power.c gaokun_ec_test.c -o gaokun_ec_test
./gaokun_ec_test
rm -f gaokun_ec_test
