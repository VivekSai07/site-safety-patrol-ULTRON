# 3D Gaussian Splatting trainer (workstation, 48 GB GPU). Seeded with the LiDAR map via COLMAP export.
FROM nvidia/cuda:12.4.1-devel-ubuntu22.04
ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 TORCH_CUDA_ARCH_LIST="8.6;8.9"
RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-pip git ninja-build colmap ffmpeg libgl1 && rm -rf /var/lib/apt/lists/*
RUN pip3 install torch==2.4.1 torchvision --index-url https://download.pytorch.org/whl/cu124 && pip3 install nerfstudio gsplat
WORKDIR /work
