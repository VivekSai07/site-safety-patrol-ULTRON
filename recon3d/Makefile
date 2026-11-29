# usage: make all BAG=/mnt/ultron/bag01   (host venv: make venv)
BAG ?= /mnt/ultron/bag01
NAME := $(notdir $(BAG))
OUT ?= /mnt/OM/recon_out
PY ?= /mnt/OM/recon_venv/bin/python
venv:    ; python3 -m venv --system-site-packages $(dir $(PY))/.. && $(PY) -m pip install -r requirements.txt
all:     ; ./run_bag.sh $(BAG) /mnt/OM/recon_tmp $(OUT)
splat-export: ; PYTHONPATH=../src $(PY) -m ultron.recon3d.export_colmap $(OUT)/$(NAME)/ingest $(OUT)/$(NAME) 1.0 400
preview: ; PYTHONPATH=../src $(PY) -m ultron.recon3d.preview $(OUT)/$(NAME)
test:    ; cd .. && PYTHONPATH=src $(PY) -m unittest discover -s tests/recon3d -t .
images:  ; docker compose -f docker/compose.yaml build
