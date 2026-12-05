#!/bin/bash
# gb_armguard_run.sh - host launcher for gb-armguard (wake-phrase arming backstop, 2026-11-25)
_GB_SITE_SH="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" && pwd)/gb_site.sh"
if [ -f "$_GB_SITE_SH" ]; then . "$_GB_SITE_SH"; fi
unset _GB_SITE_SH
set -u
C=MentorPi; REL=${WALLY_HOST_HOME}/grokbot/releases/e48d3d8; SH=${WALLY_HOST_HOME}/docker/tmp/gb_safety/armguard
mkdir -p "$SH"; cp -f "$REL/gb_arm.py" "$REL/gb_armguard.py" "$REL/gb_floor.py" "$SH/"   # gb_floor: 2026-11-25 noestop
rm -f ${WALLY_HOST_HOME}/docker/tmp/gb_safety/ARMED            # boot / restart default: DISARMED
for i in $(seq 1 120); do [ "$(docker inspect -f '{{.State.Running}}' $C 2>/dev/null)" = "true" ] && break; sleep 2; done
docker exec -u "${WALLY_CONT_USER}" $C pkill -f ${WALLY_CONT_HOME}/shared/gb_safety/armguard/gb_armguard.py 2>/dev/null
exec docker exec -u "${WALLY_CONT_USER}" -e PYTHONUNBUFFERED=1 -e GB_ARM_DIR=${WALLY_CONT_HOME}/shared/gb_safety $C bash -lc \
  'source /opt/ros/humble/setup.bash; exec python3 ${WALLY_CONT_HOME}/shared/gb_safety/armguard/gb_armguard.py'
