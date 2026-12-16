"""No controller or renderer required."""
from base64 import b64decode
from io import BytesIO
from unittest import TestCase

import numpy as np
from PIL import Image

from b601_task_execution.planning_image import with_planning_image


class PlanningImageTest(TestCase):
    def test_only_delivered_capture_is_attached(self):
        rgb = np.full((30, 50, 3), [255, 128, 0], dtype=np.uint8)
        evidence = {"rgbd_capture_s": .4, "rgbd_arrival_s": .7, "paired": True}
        result = with_planning_image(evidence, (.4, rgb))
        self.assertNotIn("rgb_jpeg_base64", evidence)
        image = Image.open(BytesIO(b64decode(result["rgb_jpeg_base64"])))
        self.assertEqual(image.size, (50, 30))
        self.assertGreater(image.getpixel((2, 2))[0], 250)
        self.assertEqual(result["rgbd_capture_s"], .4)
        self.assertEqual(with_planning_image(evidence, None), evidence)
        self.assertEqual(with_planning_image(evidence, (.6, rgb)), evidence)
        unpaired = {**evidence, "paired": False}
        self.assertEqual(with_planning_image(unpaired, (.4, rgb)), unpaired)
