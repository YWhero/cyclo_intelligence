set -eu
cd /mnt/ssd/sungwoo/cyclo_intelligence
d=$HOME/cyclo-ttg-sw/ui
mkdir -p "$d"
cp -a ~/cyclo-mode-checks/live/ui/{src,public,package*.json,*.config.js} "$d/"
for f in $(cd ~/cyclo-ttg-sw/previous/orchestrator/ui && find src -type f); do
  cmp ~/cyclo-ttg-sw/previous/orchestrator/ui/"$f" ~/cyclo-mode-checks/live/ui/"$f"
  cp orchestrator/ui/"$f" "$d/$f"
done
c=cyclointelligence_sw_container
docker exec "$c" mkdir -p /root/ttg-sw-20261217/ui
docker cp "$d/." "$c":/root/ttg-sw-20261217/ui/
docker exec "$c" bash -c 'cd /root/ttg-sw-20261217/ui; test -e node_modules || ln -s /root/ros2_ws/src/cyclo_intelligence/orchestrator/ui/node_modules node_modules; CI=true npm test -- --watch=false --runInBand ArmStateGateFields.test.js FileBrowserModal.test.js btXmlSerializer.test.js BTParamPanel.test.js InferencePanel.test.js useNavigationRosTopic.test.js >/tmp/sw-ui-ttg.log 2>&1; tail -22 /tmp/sw-ui-ttg.log'
