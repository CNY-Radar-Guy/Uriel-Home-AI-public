#!/bin/bash
# revert.sh - undo the gb_safety release: restore *.bak-estop files, remove the three services. Run as pi.
_GB_SITE_SH="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)/gb_site.sh"
if [ -f "$_GB_SITE_SH" ]; then . "$_GB_SITE_SH"; fi
unset _GB_SITE_SH
GB=${WALLY_HOST_HOME}/grokbot; B=.bak-estop
sudo systemctl disable --now gb-clap gb-watchdog gb-gate 2>/dev/null
sudo rm -f /etc/systemd/system/gb-gate.service /etc/systemd/system/gb-watchdog.service /etc/systemd/system/gb-clap.service
sudo systemctl daemon-reload
cd $GB
for f in grokbot_voice.py gb_explore.py gb_guard.py gb_robot.py gb_features.py gb_perceive.py guard.env grokbot.env; do
  [ -e "$f$B" ] && cp -p "$f$B" "$f" && echo "restored $f"
done
[ -e ${WALLY_HOST_HOME}/hiwonder-toolbox/button_scan.py$B ] && cp -p ${WALLY_HOST_HOME}/hiwonder-toolbox/button_scan.py$B ${WALLY_HOST_HOME}/hiwonder-toolbox/button_scan.py
if [ -e ${WALLY_HOST_HOME}/.asoundrc$B ]; then cp -p ${WALLY_HOST_HOME}/.asoundrc$B ${WALLY_HOST_HOME}/.asoundrc; else rm -f ${WALLY_HOST_HOME}/.asoundrc; fi
rm -f $GB/data/ESTOP ${WALLY_HOST_HOME}/docker/tmp/gb_safety/ESTOP
sudo systemctl restart gb-guard grokbot button_scan
echo "reverted (gb_estop.py and gb_safety/ left in place, unused)"
