"""VLP-16 packets (any_velodyne_msgs/VelodyneScan) to points in Python, matching the replay driver's VLP16db.yaml.

Used by the inspection tools to read the robot's lidar straight from RAW bags. Single (strongest/last) return only:
12 blocks per packet, each two firing sequences of 16 lasers, azimuth interpolated per firing as in velodyne_pointcloud.
Coordinates follow the ROS driver (x forward, y left, z up in the sensor frame); per-point times are absolute seconds.
"""
import numpy as np

VERTICAL_DEG = np.array([-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15], dtype=float)
FIRING_US, LASER_US = 55.296, 2.304  # one 16-laser sequence, one laser
BLOCKS, LASERS = 12, 16
MIN_RANGE, MAX_RANGE = 0.4, 130.0  # m, the replay launch's limits


def decode_packet(data, stamp):
    """(xyz (N,3), ring (N,), time (N,)) of one 1206-byte packet; stamp is the packet stamp (its last firing)."""
    raw = np.frombuffer(bytes(data), dtype=np.uint8)
    if raw.size != 1206:
        raise ValueError(f"VLP-16 packet must be 1206 bytes, got {raw.size}")
    if raw[1205] != 0x22:
        raise ValueError(f"Not a VLP-16 packet (product id 0x{raw[1205]:02x})")
    blocks = raw[:1200].reshape(BLOCKS, 100)
    if not np.all((blocks[:, 0] == 0xFF) & (blocks[:, 1] == 0xEE)):
        raise ValueError("Unexpected block flag (dual-return or non-upper block)")
    azimuth = (blocks[:, 2].astype(np.uint32) | (blocks[:, 3].astype(np.uint32) << 8)) / 100.0  # deg
    returns = blocks[:, 4:].reshape(BLOCKS, 2, LASERS, 3)
    distance = (returns[..., 0].astype(np.uint32) | (returns[..., 1].astype(np.uint32) << 8)) * 0.002  # m
    gap = np.diff(np.r_[azimuth, azimuth[-1] + (azimuth[-1] - azimuth[-2]) % 360.0]) % 360.0  # per block, deg
    firing = np.arange(2)[None, :, None]
    laser = np.arange(LASERS)[None, None, :]
    fraction = (laser * LASER_US + firing * FIRING_US) / (2 * FIRING_US)
    angle = np.radians((azimuth[:, None, None] + gap[:, None, None] * fraction) % 360.0)
    vertical = np.radians(VERTICAL_DEG)[None, None, :]
    horizontal = distance * np.cos(vertical)
    xyz = np.stack([horizontal * np.cos(angle), -horizontal * np.sin(angle), distance * np.sin(vertical)], axis=-1)
    offset = (np.arange(BLOCKS)[:, None, None] * 2 + firing) * FIRING_US + laser * LASER_US  # us from first firing
    time = stamp - (offset.max() - offset) * 1e-6
    ring = np.broadcast_to(np.argsort(np.argsort(VERTICAL_DEG))[None, None, :], distance.shape)
    keep = (distance >= MIN_RANGE) & (distance <= MAX_RANGE)
    return xyz[keep], ring[keep], np.broadcast_to(time, distance.shape)[keep]


def decode_scan(message):
    """All packets of one VelodyneScan: (xyz, ring, time)."""
    parts = [decode_packet(packet.data, packet.stamp.to_sec()) for packet in message.packets]
    if not parts:
        return np.zeros((0, 3)), np.zeros(0, int), np.zeros(0)
    return tuple(np.concatenate(values) for values in zip(*parts))
