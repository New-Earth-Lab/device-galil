#!/bin/bash
export SUB_CONTROL_URI='aeron:ipc'
export SUB_CONTROL_STREAM=1901
export PUB_STATUS_URI='aeron:ipc'
export PUB_STATUS_STREAM=1902

export JULIA_PROJECT=/opt/spiders/device-galil/
export JULIA_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1

julia +1.11 -e "using GalilService; GalilService.main(ARGS)"
