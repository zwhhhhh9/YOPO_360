#!/bin/bash
set -e
LOG=/workspace/YOPO/logs
echo "[$(date +%T)] === stage 1: dataset generation (10x10000 ERP) ===" | tee -a $LOG/pipeline.log
source /opt/ros/noetic/setup.bash
cd /workspace/YOPO/Simulator
SECONDS=0
./devel/lib/sensor_simulator/dataset_generator > $LOG/dataset.log 2>&1
echo "[$(date +%T)] dataset done in ${SECONDS}s." | tee -a $LOG/pipeline.log
ls /workspace/YOPO/dataset/ | tee -a $LOG/pipeline.log

echo "[$(date +%T)] === stage 2: training (50 epoch, save every 5, auto-resume) ===" | tee -a $LOG/pipeline.log
cd /workspace/YOPO/YOPO
SECONDS=0
YOPO_RESUME=1 YOPO_SAVE_INTERVAL=5 python3 train_yopo.py > $LOG/train.log 2>&1
echo "[$(date +%T)] training done in ${SECONDS}s." | tee -a $LOG/pipeline.log
touch $LOG/PIPELINE_DONE
