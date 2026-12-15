#!/bin/bash
set -e

ENV_DIR=${ENV_DIR:-$HOME/traveluav_envs/Japanese_Street}
ENV_SH=${ENV_SH:-Japanese_Street.sh}
SETTINGS=${SETTINGS:-$(realpath configs/airsim/settings_simpleflight.json)}

cd "$ENV_DIR"
./"$ENV_SH" -windowed -ResX=1280 -ResY=720 -settings="$SETTINGS" "$@"