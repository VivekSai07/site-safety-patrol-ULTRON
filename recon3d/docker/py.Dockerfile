# Reconstruction (ingest, odometry, mesh, COLMAP export). CPU or CUDA host.
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1
RUN apt-get update && apt-get install -y --no-install-recommends python3 python3-pip python3-venv zstd libgl1 libgomp1 libegl1 && rm -rf /var/lib/apt/lists/*
COPY requirements.txt /tmp/requirements.txt
RUN pip3 install -r /tmp/requirements.txt
WORKDIR /repo
ENV PYTHONPATH=/repo/src
