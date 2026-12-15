#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""RFID-corrected version of the shared tricycle EKF."""

from amsagv.localisation_gps import run


def main():
    run(use_gps=False)


if __name__ == '__main__':
    main()
