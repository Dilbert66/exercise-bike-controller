#!/bin/bash
# Compile the sketch against the stand-in libraries for a set of option combinations. usage: check.sh [sketch]
W=$(cd "$(dirname "$0")" && pwd); SK=${1:-$W/../exercise_bike_controller/exercise_bike_controller.ino}
run() { # mode pwmIn ble web button [nimble]
  sed -E "s/^#define CONTROL_MODE +CONTROL_[A-Z]+/#define CONTROL_MODE   CONTROL_$1/; s/^#define PWM_ON_INPUTS +[01]/#define PWM_ON_INPUTS  $2/; s/^#define ENABLE_BLE_FTMS +[01]/#define ENABLE_BLE_FTMS  $3/; s/^#define ENABLE_WEB +[01]/#define ENABLE_WEB  $4/; s/^#define KNOB_HAS_BUTTON +[01]/#define KNOB_HAS_BUTTON  $5/; s/^( *#define BLE_USE_NIMBLE) +[01]/\1 ${6:-1}/" "$SK" > $W/combo.cpp
  out=$(g++ -std=gnu++17 -Wall -Wno-unused-variable -Wno-unused-function -I$W/stub -include Arduino.h -x c++ -fsyntax-only $W/combo.cpp 2>&1)
  rc=$?
  printf "%-14s pwmIn=%s ble=%s web=%s button=%s nimble=%s : %s\n" "$1" "$2" "$3" "$4" "$5" "${6:-1}" "$([ $rc -eq 0 ] && echo ok || echo FAIL)"
  [ $rc -ne 0 ] && echo "$out" | grep -E "error|warning" | sed -E "s/^[^ ]+combo.cpp:[0-9]+:[0-9]+: //" | sort -u | head -${LINES_SHOWN:-8}
}
run FULLSPEED 0 1 1 1
run FULLSPEED 0 1 1 0
run FULLSPEED 0 1 0 1
run FULLSPEED 0 0 1 1
run FULLSPEED 0 0 0 0
run PWM 0 1 1 1
run PWM 1 1 1 0
run PWM 0 1 1 1 0
