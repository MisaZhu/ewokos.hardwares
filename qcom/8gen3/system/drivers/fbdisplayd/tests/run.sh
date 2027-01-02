#!/bin/sh
# Host tests for the gaokun3 backlight packet encoding. No hardware.
set -eu
cd "$(dirname "$0")"

cc -std=c99 -Wall -Wextra -Werror -O2 gaokun_backlight_proto_test.c -o gaokun_backlight_proto_test
./gaokun_backlight_proto_test
rm -f gaokun_backlight_proto_test
