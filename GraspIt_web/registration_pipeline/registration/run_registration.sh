#!/usr/bin/env bash

source /opt/conda/etc/profile.d/conda.sh
conda activate sam6d 
echo $INDEX
python3 main.py --scene_index $INDEX