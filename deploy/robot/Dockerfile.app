# Pipeline + dashboard image for the B2's Jetson (AGX Orin, L4T R36.4, CUDA 12.6, Python 3.10).
# Holds dependencies only: the code is bind-mounted at /app, so a code change needs no rebuild.
#
# GPU build (default): Ultralytics' own Jetson image for JetPack 6 (built on NVIDIA's
# l4t-jetpack:r36.4.0; PyTorch, torchvision and ultralytics for the Orin's GPU already in it, tested
# by them on AGX Orin). Only this project's remaining dependencies are added, with what the image
# ships held at its versions.
# CPU build (`scripts/robot up --cpu`): BASE_IMAGE=ubuntu:22.04 and TORCH_SOURCE=pypi.
ARG BASE_IMAGE=ultralytics/ultralytics:8.4.220-jetson-jetpack6
FROM ${BASE_IMAGE}

# base: the image brings PyTorch.  pypi: install PyPI's CPU build.
ARG TORCH_SOURCE=base

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PIP_ROOT_USER_ACTION=ignore \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-pip git ca-certificates curl libgomp1 libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 22.04's pip 22 reports success but installs nothing for the CLIP git package (pyproject.toml).
RUN python3 -m pip install --upgrade "pip>=23"

RUN if [ "$TORCH_SOURCE" = pypi ]; then python3 -m pip install torch torchvision; fi \
    && python3 -c "import torch, torchvision; print('torch', torch.__version__, 'torchvision', torchvision.__version__)"

# The project's own dependency lists (pyproject.toml extras). Whatever of the detector stack is
# installed already (PyTorch, ultralytics, numpy, OpenCV) stays at its version.
COPY pyproject.toml deploy/robot/requirements.py /tmp/build/
RUN python3 /tmp/build/requirements.py /tmp/build/pyproject.toml protocol dashboard bags detector > /tmp/build/requirements.txt \
    && python3 /tmp/build/requirements.py --installed torch torchvision ultralytics numpy \
        opencv-python opencv-python-headless > /tmp/build/constraints.txt \
    && echo "--- requirements" && cat /tmp/build/requirements.txt \
    && echo "--- held" && cat /tmp/build/constraints.txt \
    && python3 -m pip install -r /tmp/build/requirements.txt -c /tmp/build/constraints.txt

# Fail the build here, not at the first frame on the robot.
RUN python3 -c "import torch, torchvision, ultralytics, clip, lap, cv2, numpy, PIL, fastapi, uvicorn, pydantic, httpx, pypdf, reportlab, rosbags, kiss_icp; print('imports ok: torch', torch.__version__, 'ultralytics', ultralytics.__version__, 'numpy', numpy.__version__)"

ENV PYTHONPATH=/app/src
WORKDIR /data
