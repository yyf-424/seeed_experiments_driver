"""Attach the RGB frame that produced the measured planning evidence."""
from base64 import b64encode
from io import BytesIO

from PIL import Image


def with_planning_image(evidence, delivered):
    if delivered is None or not evidence.get("paired"):
        return evidence
    stamp, rgb = delivered
    if stamp is None or stamp != evidence.get("rgbd_capture_s"):
        return evidence
    with BytesIO() as buffer:
        Image.fromarray(rgb).save(buffer, format="JPEG", quality=90)
        return {**evidence, "rgb_jpeg_base64": b64encode(buffer.getvalue()).decode("ascii")}
