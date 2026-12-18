docker run --gpus all -it \
  --workdir /workspace \
  -v ~/Registration:/workspace \
  -v /media/$USER/GraspIt/scenes:/scenes \
  -v /media/$USER/GraspIt/realassets_scaled:/realassets_scaled \
  -e DISPLAY="$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -e INDEX="$1" \
  custom-sam6d:latest /workspace/run_registration.sh
