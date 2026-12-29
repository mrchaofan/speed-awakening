#!/bin/bash
cd "$(dirname "$0")/../.."; S=SpeedAwakening/Source/SpeedAwakening; clang++ -O2 -std=c++20 -Wall -Wextra -Wshadow -Wno-unused-parameter -o "${1:-out/sound_test}" stage3/sound_test/main.cpp $S/SAEngineSynth.cpp $S/SAAudioMix.cpp $S/SAVehicleModel.cpp
