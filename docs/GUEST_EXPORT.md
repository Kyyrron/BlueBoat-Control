# BlueBoat topics for guests

The BlueBoat's position, and the position of the pinger it tracks, over ROS 2.

**Works only when the Green Boat is being operated**. Otherwise : /api/v1/position/acoustic/filtered works well too. 

## Getting the topics

1. Be on the Base Station network (192.168.2.x).
2. In every terminal: `export ROS_DOMAIN_ID=40`. Leave ROS discovery at its default (SUBNET), and use ROS 2 Jazzy
   if possible.
3. Check: `ros2 topic list | grep /blueboat/export`

## The topics

All names start with `/blueboat/export/`.

| Topic | Type | Content |
|---|---|---|
| `odom` | `nav_msgs/Odometry` | The boat: position and heading in the local frame; speeds in the boat's own frame (x forward, y left) |
| `gps` | `sensor_msgs/NavSatFix` | The boat's GPS fix |
| `frame_origin` | `sensor_msgs/NavSatFix` | Latitude and longitude of the local frame's (0, 0), every second |
| `pinger/local` | `geometry_msgs/PoseWithCovarianceStamped` | The pinger in the local frame. `z` is its depth, positive down. The covariance is known for x and y only (elsewhere 1e6 = not known); ignore the orientation |
| `pinger/position` | `sensor_msgs/NavSatFix` | The pinger's latitude and longitude, with its east/north covariance in m². `status.status` is 0 (FIX) when valid; otherwise -1 (NO_FIX), and latitude and longitude are NaN |
| `pinger/ellipse` | `std_msgs/String` (JSON) | The pinger's 95 % ellipse (below) |

- **QoS:** reliable, volatile, depth 10. `frame_origin`: reliable, transient local, depth 1.
- **Local frame** (`odom_local_enu`): metres, x east, y north, (0, 0) at the boat's launch point; angles
  counter-clockwise from east. **Time:** every `header.stamp` is UTC.
- The pinger's stamp is the time of the estimate. How old its last acoustic fix is: `fix_age_s` in the ellipse.
- Just after a start, `frame_origin` and `pinger/position` are missing until the GPS position is established.

## Reading them

```bash
ros2 topic echo /blueboat/export/odom
ros2 topic echo /blueboat/export/gps
ros2 topic echo /blueboat/export/frame_origin --qos-durability transient_local
ros2 topic echo /blueboat/export/pinger/local
ros2 topic echo /blueboat/export/pinger/position
ros2 topic echo /blueboat/export/pinger/ellipse --full-length
```

## Drawing the 95 % ellipse

The pinger is inside this ellipse with 95 % probability (according to the estimate). Each `pinger/ellipse` message
holds a complete ellipse. Use **one** of these:

1. **On a map (easiest):** `polygon_latlon` is the outline, as 72 [lat, lon] points. Draw them as a closed polygon.
2. **In local metres:** draw an ellipse centred on `center_local` [x, y], with
   - half-lengths `semi_major_m` and `semi_minor_m` (radii, not diameters);
   - the long axis turned `theta_rad_ccw_from_east`: radians, counter-clockwise from east (x).

   On a compass, the long axis points to `major_axis_azimuth_deg_from_north` (degrees, clockwise from north).
3. **From the covariance**, if your tool wants one: `cov_en_m2` = [var east, cov east-north, var north], in m². It is
   the plain (1-sigma) covariance: the 95 % half-lengths are √(5.991 × its eigenvalues).

A field is `null` when it is not known: do not draw then. Draw only when `status` is `tracking` or `coasting`.

## Please note

- NO_FIX means the pinger estimate is not valid.
- The pinger position is a filtered estimate, not a raw measurement; `fix_age_s` says how old its last fix is.
