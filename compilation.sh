#!/bin/bash
##############################################################################
#
# v1.0 [William Arias] - initial version
#
##############################################################################

source ../ar-interfaces/install/setup.bash

rm -rf ./build
rm -rf ./install
rm -rf ./log

colcon build --packages-select path_planner \
  --base-paths ./ \
  --log-base ./log \
  --build-base ./build \
  --install-base ./install
