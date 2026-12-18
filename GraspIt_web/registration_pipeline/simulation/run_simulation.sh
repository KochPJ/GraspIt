#!/usr/bin/env bash

pwd
printf 'INDEX=%s\n' "$INDEX"

/isaac-sim/python.sh main.py --scene_index "$INDEX"