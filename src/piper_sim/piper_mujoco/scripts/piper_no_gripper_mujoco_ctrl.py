#!/usr/bin/env python3
# coding=utf-8
"""MuJoCo simulation of the Piper arm without gripper (see piper_mujoco_ctrl.py)."""
from piper_mujoco_ctrl import main as _main


def main(args=None):
    _main(args, with_gripper_default=False)


if __name__ == '__main__':
    main()
