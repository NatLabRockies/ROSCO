'''
Unit testing for ROSCO

Tests:
    IPC gains
'''

import os
import unittest

# ROSCO toolbox modules
from rosco.toolbox import controller as ROSCO_controller
from rosco.toolbox.inputs.validation import load_rosco_yaml


class UnitTesting(unittest.TestCase):
    def test_ipc_gains(self):
        this_dir = os.path.dirname(os.path.abspath(__file__))
        tune_dir = os.path.join(this_dir, '..', '..', 'Examples', 'Tune_Cases')
        inps = load_rosco_yaml(os.path.join(tune_dir, 'NREL2p8.yaml'))
        controller_params = inps['controller_params']
        controller_params['IPC_Kp1p'] = 1.0e-9
        controller_params['IPC_Ki1p'] = 5.2e-9
        controller_params['IPC_Kp2p'] = 2.0e-9
        controller_params['IPC_Ki2p'] = 7.0e-9

        controller = ROSCO_controller.Controller(controller_params)

        self.assertEqual(controller.Kp_ipc1p, 1.0e-9)
        self.assertEqual(controller.Ki_ipc1p, 5.2e-9)
        self.assertEqual(controller.Kp_ipc2p, 2.0e-9)
        self.assertEqual(controller.Ki_ipc2p, 7.0e-9)


if __name__ == "__main__":
    unittest.main()
