# Task for the Claude Code session on the Jetson: load the NIDAR parameters onto the FC

**Written:** 27 Oct 2026, by the Claude Code session on the development laptop.
**Run this from:** the Jetson HOST (`astra@astra-drone`), in `~/AIR_MOUSE`. Do not start a Claude session inside
the container: drive it from the host with `docker exec`.

## Context

- Flight controller: **Agam Robotics v6X-RT, PX4 1.16.2**, connected to a Jetson USB port (USB-C on the FC).
  It appears as `/dev/ttyACM0` (after an FC reboot it can come back as `/dev/ttyACM1`: check `ls /dev/ttyACM*`).
- Container `nidar_onboard` (image `nidar-onboard`) is running. Inside it the workspace is `/opt/nidar/catkin_ws`,
  and `/opt/nidar/catkin_ws/src/nidar_config/config` is the host's `~/nidar_onboard/config` (mounted).
  `/opt/nidar/logs` is the host's `~/nidar_onboard/logs`.
- The parameter file is generated: `config/generated/nidar_hw.params` (QGC format, 59 values) and
  `config/generated/extras.txt` (SD card, 50 Hz rangefinder stream on TELEM3 = `/dev/ttyS6`).
- The file is generated for PX4 1.16.2. Some names may be unknown on 1.16.2: **report them, do not work around them.**

## Known trap (already hit once)

When the FC reboots, its USB port disappears and MAVROS crashes (`serial0: receive: End of file`, then
`Resource deadlock avoided`); its `roslaunch` also takes the ROS master down. After every FC reboot: wait
for the port to come back, then start MAVROS again. Never send the reboot while `mavparam` is still running.

## Rules

- Props OFF. Never arm, never send takeoff or any flight-mode change. The only FC command allowed is the reboot
  (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`, 246) in step 5.
- Do not edit `hardware.yaml`, `mission_config.yaml`, the generator or any repo file. Do not commit or push.
- If something fails in a way these steps do not cover, stop and report; do not improvise fixes on the FC.
- `pkill -f` patterns must not match the command running them: use the `[r]oslaunch` bracket form below.

## Steps

All commands run on the Jetson host.

**1. Preconditions**
```bash
grep jetson_device ~/nidar_onboard/config/hardware.yaml      # expect /dev/ttyS6 (jetson_port TELEM3)
ls /dev/ttyACM*                                              # note the port (call it $ACM below)
docker ps --filter name=nidar_onboard --format '{{.Status}}' # expect Up
```
Make sure no flight stack or older MAVROS is running in the container:
```bash
docker exec nidar_onboard pgrep -af "[h]w_bringup|[r]oslaunch" || echo "nothing running"
```
If something is running, stop it: `scripts/jetson_onboard.sh stop`, and
`docker exec nidar_onboard pkill -f "[r]oslaunch mavros"`.

**2. Start MAVROS over USB, in the background, logging to a file**
```bash
ACM=/dev/ttyACM0   # or what step 1 showed
docker exec -d nidar_onboard bash -c "source /opt/nidar/catkin_ws/devel/setup.bash && \
  roslaunch mavros px4.launch fcu_url:=$ACM:115200 > /opt/nidar/logs/mavros_usb.log 2>&1"
```
Wait (poll up to 120 s) until the log shows the parameter list was received:
```bash
grep -m1 -E "PR: parameters list received|PR: parameters list|got HEARTBEAT" ~/nidar_onboard/logs/mavros_usb.log
docker exec nidar_onboard bash -c "source /opt/nidar/catkin_ws/devel/setup.bash && \
  rostopic echo -n 1 /mavros/state" | grep connected            # expect connected: True
```
"HP: requesting home position" repeating is normal (no position estimate on the bench).

**3. Regenerate, load the parameters, upload extras.txt** (no reboot in this step)
```bash
docker exec nidar_onboard bash -c '
source /opt/nidar/catkin_ws/devel/setup.bash
cd /opt/nidar/catkin_ws/src/nidar_config
python3 scripts/apply_hardware_config.py | tail -3
timeout 300 rosrun mavros mavparam load -qgc config/generated/nidar_hw.params > /opt/nidar/logs/param_load.log 2>&1; echo "mavparam exit $?"
rosrun mavros mavftp mkdir /fs/microsd/etc 2>&1 | tail -1
rosrun mavros mavftp upload -q config/generated/extras.txt /fs/microsd/etc/extras.txt && echo EXTRAS_UPLOADED
rosrun mavros mavftp cat /fs/microsd/etc/extras.txt'
cat ~/nidar_onboard/logs/param_load.log
```
`mavftp mkdir` failing with "exists" is fine. The `cat` must print the `mavlink stream -d /dev/ttyS6 ...` line.
If `mavparam` times out (exit 124), check `/mavros/state` and the MAVROS log, restart MAVROS (step 2) and
repeat this step once; a second failure: stop and report.

**4. Record which parameters the FC rejected**
```bash
grep -iE "error|fail|not found|unknown|timeout" ~/nidar_onboard/logs/param_load.log
```

**5. Reboot the FC, then restart MAVROS**
```bash
docker exec nidar_onboard bash -c "source /opt/nidar/catkin_ws/devel/setup.bash && \
  rosrun mavros mavcmd long 246 1 0 0 0 0 0 0"
```
MAVROS will crash (expected). Then:
```bash
docker exec nidar_onboard pkill -f "[r]oslaunch mavros" || true
sleep 15; ls /dev/ttyACM*        # the port may have changed
```
Start MAVROS again exactly as in step 2 (with the current port) and wait for `connected: True` and the
parameter list.

**6. Verify every value against the file**
```bash
docker exec nidar_onboard bash -c "source /opt/nidar/catkin_ws/devel/setup.bash && \
  python3 /opt/nidar/catkin_ws/src/nidar_config/scripts/apply_hardware_config.py --verify-fc" \
  2>&1 | tee ~/nidar_onboard/logs/verify_fc.log
```

**7. Leave it clean**
```bash
docker exec nidar_onboard pkill -f "[r]oslaunch mavros" || true
```

## Report back (to the user, who passes it to the laptop session)

1. The FC port used, and whether it changed after the reboot.
2. `mavparam` exit code and the full `~/nidar_onboard/logs/param_load.log`.
3. Every parameter the FC rejected (step 4) and every mismatch from `verify_fc.log` (step 6), as a list:
   name, value in the file, value on the FC (or "unknown on 1.16.2").
4. Whether `extras.txt` is on the SD card (the `cat` output from step 3).
5. Anything unexpected in `mavros_usb.log` other than the known reboot crash.

Copy the three logs to the laptop when asked:
`~/nidar_onboard/logs/{param_load.log,verify_fc.log,mavros_usb.log}`.
