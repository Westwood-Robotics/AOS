#!/bin/bash
set -e

echo '$$$$$$ ***** v0.2.4 UPDATER STARTING ****** $$$$$$$'
echo ''

chmod +x head.sh
./head.sh

chmod +x body.sh
./body.sh

chmod +x main_pc.sh
./main_pc.sh
 

echo 'UPDATER FINISHED.'
echo ''