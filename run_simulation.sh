#!/bin/bash

g++ -o arm_plant arm_plant.cpp &
cmake --build build
./build/pid_gui &

#./arm_plant & PLANT_PID=$!; ./build/pid_gui; kill $PLANT_PID 2>/dev/null
