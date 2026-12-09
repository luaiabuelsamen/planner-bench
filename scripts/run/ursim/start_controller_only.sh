#!/bin/bash
# Runs INSIDE the URSim container (scripts/run/ursim_controller.sh mounts it): load only the controller image and start
# only the controller service, not the PolyScope X user interface and its services.
cd /root
rm -f staging/docker_images/{bootstrapper,citadel,nginx,urauth,urservice}.tar
./setup.sh
docker compose -f /root/docker-compose.yml --profile controller up -d --no-deps urcontrol-primary
docker logs -f root-urcontrol-primary-1
