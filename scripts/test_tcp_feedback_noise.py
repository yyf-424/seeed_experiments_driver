"""Check the container feedback noise against the B601 MuJoCo TCP geometry."""

from unittest import TestCase

import numpy as np

from b601_task_execution.container_sensors import ContainerSensors, POSITION_SIGMA, TCP_POSITION_NOISE_MAX_M
from llm_memory_grasp_sim import GraspSimulation, HOME, OPEN


class TcpFeedbackNoiseTest(TestCase):
    def test_position_samples_respect_cartesian_limit(self):
        sensors = ContainerSensors.__new__(ContainerSensors)
        sim = sensors.projection = GraspSimulation()
        sensors.qpos = np.r_[sim.arm_pos, sim.left.qposadr[0], sim.right.qposadr[0]]
        sensors.noise = np.random.default_rng(7)
        reference_draws = np.random.default_rng(7)
        clipped = 0
        untouched = 0
        for arm in (HOME, (-.18, -1.6, -1.28, 1.25, .0, 1.39), (.25, -.85, -.8, -.35, .4, -.5)):
            positions = np.array([*arm, OPEN, -OPEN])
            nominal_tcp, _ = sensors.fk(positions)
            for _ in range(128):
                proposal = positions + reference_draws.normal(0., POSITION_SIGMA)
                proposed_error = np.linalg.norm(sensors.fk(proposal)[0] - nominal_tcp)
                measured = sensors.noisy_joint_positions(positions)
                self.assertLessEqual(np.linalg.norm(sensors.fk(measured)[0] - nominal_tcp), .005)
                np.testing.assert_array_equal(measured[6:], proposal[6:])
                if proposed_error <= TCP_POSITION_NOISE_MAX_M:
                    np.testing.assert_array_equal(measured, proposal)
                    untouched += 1
                else:
                    self.assertLess(np.linalg.norm(measured[:6] - positions[:6]),
                                    np.linalg.norm(proposal[:6] - positions[:6]))
                    clipped += 1
        self.assertGreater(clipped, 0)
        self.assertGreater(untouched, 0)
