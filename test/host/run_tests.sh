#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"

CXX="${CXX:-g++}"
OUT="${TMPDIR:-/tmp}/mechpong_host_tests"

"$CXX" -std=c++17 -O2 -Wall -Wextra \
    -DPONG_LIGHTING_ENABLED=0 \
    -Itest/host/mocks \
    -Ilib/Utils \
    -Ilib/GameLighting \
    -Ilib/Telemetry \
    -Ilib/Ball \
    -Ilib/Paddle \
    -Ilib/StepperBase \
    -Ilib/PongStepper \
    -Ilib/PaddleStepper \
    -Ilib/PaddleSubscriber \
    -Ilib/PongPlayer \
    -Ilib/Switch \
    -Ilib/WavTrigger \
    -Ilib/ScoreBoard \
    -Ilib/Pong \
    test/host/test_main.cpp \
    lib/Utils/TrigTables.cpp \
    lib/Utils/PongConfig.cpp \
    lib/Utils/StepperEnable.cpp \
    lib/Telemetry/Telemetry.cpp \
    lib/StepperBase/StepperBase.cpp \
    lib/StepperBase/Homing.cpp \
    lib/PongStepper/PongStepper.cpp \
    lib/PaddleStepper/PaddleStepper.cpp \
    lib/Paddle/MotionPredict.cpp \
    lib/Paddle/Paddle.cpp \
    lib/Ball/Ball.cpp \
    lib/Pong/PongAi.cpp \
    lib/Pong/AlignBallEndState.cpp \
    lib/Pong/AlignBallState.cpp \
    lib/Pong/BounceProgressState.cpp \
    lib/Pong/CenterStandByState.cpp \
    lib/Pong/HitProgressState.cpp \
    lib/Pong/MatchInitState.cpp \
    lib/Pong/MatchRunState.cpp \
    lib/Pong/MatchServeState.cpp \
    lib/Pong/ServeProgressState.cpp \
    lib/Pong/StandByState.cpp \
    lib/Pong/CenterState.cpp \
    lib/Pong/CalibrationState.cpp \
    lib/Pong/StatusLed.cpp \
    lib/WavTrigger/WavTrigger.cpp \
    lib/PongPlayer/PongPlayer.cpp \
    lib/Switch/Switch.cpp \
    -o "$OUT"

"$OUT"
