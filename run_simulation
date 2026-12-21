#!/bin/bash

g++ -o pid_controller pid_controller.cpp

./arm_plant &
./pid_controller &

wait
python3 plot.py