#!/bin/bash
# Command from the handout, with the dataset and output paths of the container
cd /workspace/LDSO
mkdir -p /output/ldso
./bin/run_dso_euroc preset=0 files=/datasets/MH_01_easy/mav0/cam0 output=/output/ldso/results.txt
