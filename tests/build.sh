#!/bin/bash
# build.sh <test-file.inc> <binary> [variant sed script]   : builds the sketch + harness + scenarios into one program
W=$(cd "$(dirname "$0")" && pwd); SK=$W/../exercise_bike_controller/exercise_bike_controller.ino; mkdir -p $W/out
SED="${3:-s/^$//}"
sed -E "s/^#define CONTROL_MODE +CONTROL_[A-Z]+/#define CONTROL_MODE   CONTROL_FULLSPEED/; $SED" "$SK" > $W/$2.cpp
cat $W/harness.inc $W/$1 >> $W/$2.cpp
g++ -std=gnu++17 -w -I$W/stub -include Arduino.h -x c++ $W/$2.cpp -o $W/$2 2>&1 | grep -E "error" | head -20
