"""Convert native ZED optical data to the published GrandTour mounting convention.

SDK left becomes public right, SDK right becomes public left. A 180-degree
image rotation is accompanied by the same optical-frame rotation and transformed
intrinsics. Depth remains referenced to SDK left (therefore public right).
"""

import copy

import cv2
import numpy as np
from geometry_msgs.msg import TransformStamped


ZED_FRAMES = {
    "zed2i_left_camera_optical_frame": "zed2i_right",
    "zed2i_right_camera_optical_frame": "zed2i_left",
}
OPTICAL_ROTATION = np.diag([-1.0, -1.0, 1.0])
ZED_REPLAY_TOPIC = "/boxi/postprocessing/zed_replay"


def rotate_camera_info(message, frame_id):
    """CameraInfo of the same camera after a 180° pixel rotation (index reversal), labelled frame_id.

    H maps old pixels to rotated pixels and R maps old optical coordinates to the rotated frame, so
    K' = H K R^-1, P' = H P diag(R^-1, 1), R_rect' = R R_rect R^-1, and the tangential terms p1, p2 change sign."""
    result = copy.deepcopy(message)
    if message.width <= 0 or message.height <= 0:
        raise ValueError("CameraInfo requires positive image dimensions")
    if message.binning_x not in (0, 1) or message.binning_y not in (0, 1):
        raise ValueError("Binned ZED CameraInfo is not supported by the mounted export")
    if message.distortion_model not in ("plumb_bob", "rational_polynomial", "equidistant", ""):
        raise ValueError("Unsupported ZED distortion model: " + message.distortion_model)
    h = np.array([[-1, 0, message.width - 1], [0, -1, message.height - 1], [0, 0, 1]], dtype=float)
    r4 = np.diag([-1.0, -1.0, 1.0, 1.0])
    result.K = (h @ np.array(message.K).reshape(3, 3) @ OPTICAL_ROTATION).reshape(-1).tolist()
    result.P = (h @ np.array(message.P).reshape(3, 4) @ r4).reshape(-1).tolist()
    result.R = (OPTICAL_ROTATION @ np.array(message.R).reshape(3, 3) @ OPTICAL_ROTATION).reshape(-1).tolist()
    if not np.isfinite(result.K + result.P + result.R + list(message.D)).all():
        raise ValueError("Non-finite camera calibration")
    result.D = list(message.D)
    if message.distortion_model in ("plumb_bob", "rational_polynomial"):
        if len(result.D) not in (0, 5, 8):
            raise ValueError("Unsupported ZED distortion coefficient count")
        if result.D:
            result.D[2] *= -1  # Tangential distortion changes sign under Rz(pi).
            result.D[3] *= -1
    if message.roi.width and message.roi.height:
        result.roi.x_offset = message.width - message.roi.x_offset - message.roi.width
        result.roi.y_offset = message.height - message.roi.y_offset - message.roi.height
    result.header.frame_id = frame_id
    return result


def mounted_camera_info(message):
    if message.header.frame_id not in ZED_FRAMES:
        raise ValueError("Expected native ZED CameraInfo frame: " + message.header.frame_id)
    return rotate_camera_info(message, ZED_FRAMES[message.header.frame_id])


def mounted_image(message, numeric=False):
    if message.header.frame_id not in ZED_FRAMES:
        raise ValueError("Expected native ZED image frame: " + message.header.frame_id)
    # Current replay saves plain PNG, not compressedDepth's header+payload.
    # Reject the legacy transport rather than relabelling incompatible bytes.
    if "compressedDepth" in message.format:
        raise ValueError("Legacy compressedDepth requires decoding before release")
    pixels = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if pixels is None:
        raise ValueError("Cannot decode ZED image")
    if numeric and (pixels.dtype != np.uint16 or pixels.ndim != 2):
        raise ValueError("ZED depth/confidence must be plain 16-bit PNG")
    if numeric and not bytes(message.data).startswith(b"\x89PNG\r\n\x1a\n"):
        raise ValueError("ZED depth/confidence payload is not PNG")
    if not numeric and (pixels.dtype != np.uint8 or pixels.ndim != 3):
        raise ValueError("ZED RGB export requires an 8-bit color image")
    # Index reversal is exact, unlike an affine warp around width/2,height/2,
    # which shifts the principal point by one pixel and can interpolate depth.
    rotated = np.ascontiguousarray(pixels[::-1, ::-1])
    png = bytes(message.data).startswith(b"\x89PNG\r\n\x1a\n")
    extension = ".png" if png else ".jpg"
    options = [cv2.IMWRITE_PNG_COMPRESSION, 3] if png else [cv2.IMWRITE_JPEG_QUALITY, 95]
    ok, encoded = cv2.imencode(extension, rotated, options)
    if not ok:
        raise ValueError("Could not encode mounted ZED image")
    result = copy.deepcopy(message)
    result.data = encoded.tobytes()
    result.header.frame_id = ZED_FRAMES[message.header.frame_id]
    return result


def mounted_frame_aliases(stamp):
    result = []
    for native, public in ZED_FRAMES.items():
        transform = TransformStamped()
        transform.header.frame_id = native
        transform.header.stamp = stamp
        transform.child_frame_id = public
        transform.transform.rotation.z = 1.0  # Rz(pi), identical to the pixel rotation.
        result.append(transform)
    return result
