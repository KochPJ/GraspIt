docker run --rm graspit-dataset-tools:latest \
  python -c "import torch, h5py, cv2, open3d, streamlit; from pxr import Usd; print('Dependencies OK')"