#!/bin/bash

SESSION="themis"
WIN_R="fts_right_hand"
WIN_L="fts_left_hand"

screen -S "$SESSION" -p "$WIN_R" -X stuff $'\003'
screen -S "$SESSION" -p "$WIN_L" -X stuff $'\003'

sleep 0.5

screen -S "$SESSION" -p "$WIN_R" -X stuff "python3 -m Startup.run_fts"$'\r'
screen -S "$SESSION" -p "$WIN_L" -X stuff "python3 -m Startup.run_fts"$'\r'

sleep 1.5

screen -S "$SESSION" -p "$WIN_R" -X stuff "rh"$'\r'
screen -S "$SESSION" -p "$WIN_L" -X stuff "lh"$'\r'

echo "FTS Bear restarted successfully."