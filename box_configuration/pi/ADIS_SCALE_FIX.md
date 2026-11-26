# Installing the ADIS16475 scale fix on the boxi Pi

The fix is in the `box_drivers/adi_imu_driver` submodule (`adi_imu_driver/src/adis16475.cpp`): exact datasheet
scales instead of the truncated IIO sysfs values. Before it, the gyro read 9.9 % low and the accelerometer 1.1 % low.
Nothing else on the Pi changes: kernel module, launch file and topic stay the same.

## 1. Get the code onto the Pi (host shell, user `rsl`)

```bash
cd ~/git/grand_tour_box
git pull                                     # the commit that moves the submodule pointer
git submodule update --init box_drivers/adi_imu_driver
git -C box_drivers/adi_imu_driver log -1 --oneline   # must show the scale-fix commit
```

If the main repository is not updated yet, check out the fix branch in the submodule directly:
`git -C box_drivers/adi_imu_driver fetch && git -C box_drivers/adi_imu_driver checkout fix/exact-iio-scales`.

## 2. Rebuild inside the Pi container

```bash
~/git/grand_tour_box/box_configuration/pi/docker/run.sh        # rslethz:noetic-pi-focal
cd ~/catkin_ws && catkin build adi_imu_driver_ros              # rebuilds adi_imu_driver as well
```

Exit the container. If the running setup uses a committed image (see `pi_configure.sh`), commit the container
again (`docker commit <id> rslethz:noetic-pi-focal`), or the rebuild is lost.

## 3. Check it on the box (robot standing still, about 10 s)

```bash
roslaunch bringup_adis16475 adis16475.launch     # or the usual boxi bringup
# Fails at startup with "unexpected anglvel_x scale ..." if sysfs is not the known truncation. Then stop and report.
python3 - <<'PY'
import rospy, numpy as np
from sensor_msgs.msg import Imu
rospy.init_node("adis_check", anonymous=True)
acc, gyro = [], []
def cb(m):
    acc.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    gyro.append([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
sub = rospy.Subscriber("/gt_box/adis16475_node/imu", Imu, cb)
rospy.sleep(10.0)
a, g = np.array(acc), np.array(gyro).ravel()
print("static |g| = %.3f m/s^2 (expect 9.81; the old driver gave 9.70)" % np.linalg.norm(a.mean(0)))
on_old_grid = np.max(np.abs(g / 6e-9 - np.round(g / 6e-9))) < 1e-3
print("gyro values on the old truncated 6e-9 grid:", on_old_grid, "(expect False)")
PY
```

Post-processing needs no change: `update_imu_intrinsics.py` rescales only data on the old truncated grid. Note the
installation date in the deployment log, so recordings before and after it are easy to tell apart.
