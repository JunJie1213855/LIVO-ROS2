# Calibration provenance

Published files fetched from:
https://github.com/IPNL-POLYU/UrbanNavDataset/tree/master/UrbanNav-HK-Data20200314

The official folder corresponds to this 20200314 bag, but extrinsic.yaml's
header says Data20190428. Its body_T_LiDAR is identity. These are the published
nominal parameters, not a new calibration or a verified refined calibration.

T_bc maps camera coordinates to the IMU/body frame. With the published T_bl=I,
T_cl = inverse(T_bc) @ T_bl, giving Rcl and Pcl in the generated configs.
Both algorithms use lidar-to-IMU R=I, t=0 from the same source.
All launch presets receive 960x600 images (adapter scale=0.5), so fx/fy/cx/cy
are half the published 1920x1200 intrinsics. Distortion is unchanged.
No calibrated temporal offset is assumed; image/IMU offsets are zero.

The bag omits per-point firing times. The adapter estimates them per ring from
unwrapped clockwise azimuth and a nominal 0.1 s revolution. It emits the SAME
estimate as `t` (uint32 microseconds, FAST-LIVO2) and `time` (float32 seconds,
POINT-LIVO and Super-LIO). This does not recover exact hardware timestamps.
