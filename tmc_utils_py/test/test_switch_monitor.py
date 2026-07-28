#!/usr/bin/env python3
# Copyright (c) 2026 TOYOTA MOTOR CORPORATION
# All rights reserved.
# Redistribution and use in source and binary forms, with or without
# modification, are permitted (subject to the limitations in the disclaimer
# below) provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice, this
#   list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of the copyright holder nor the names of its contributors may be used
#   to endorse or promote products derived from this software without specific
#   prior written permission.
# NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
# LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
# THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
# GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
# OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
# DAMAGE.
# -*- coding: utf-8 -*-
import threading
import time
import unittest

from tmc_utils_py.switch_monitor import (
    LongPressedMonitor,
    RepeatedPressMonitor,
)

# Grace period
_EPSILON = 0.05


class TestSwitchMonitor(unittest.TestCase):
    def input_const_value(self, monitor, input_value, duration):
        start = time.time()
        while time.time() - start < duration:
            monitor.input_current_state(input_value)
            time.sleep(0.1)

    def input_value_list(self, monitor, input_list):
        for value in input_list:
            monitor.input_current_state(value)
            time.sleep(0.1)

    def test_switch_pressed_more_than_threshold(self):
        u"""If the time exceeding the threshold continues to be True, it returns True only once after exceeding"""
        monitor = LongPressedMonitor(1.0)

        thread = threading.Thread(
            target=self.input_const_value, args=(monitor, True, 2.5))
        thread.start()

        for _ in range(20):
            self.assertFalse(monitor.is_satisfied())
            time.sleep(0.05)

        # After exceeding the threshold, is_satisfied becomes True only once
        time.sleep(_EPSILON)
        self.assertTrue(monitor.is_satisfied())

        for _ in range(30):
            self.assertFalse(monitor.is_satisfied())
            time.sleep(0.05)

        thread.join()

    def test_switch_long_pressed_twice(self):
        u"""After returning True once, if it becomes False and then continues to be True, it will return True again"""
        monitor = LongPressedMonitor(1.0)
        self.input_const_value(monitor, True, 1.0 + _EPSILON)
        self.assertTrue(monitor.is_satisfied())

        monitor.input_current_state(False)
        self.input_const_value(monitor, True, 1.0 + _EPSILON)
        self.assertTrue(monitor.is_satisfied())

    def test_switch_pressed_less_than_threshold(self):
        u"""The threshold must be satisfied by the duration of consecutive True"""
        monitor = LongPressedMonitor(1.0)
        self.input_const_value(monitor, True, 0.8)
        self.assertFalse(monitor.is_satisfied())

        monitor.input_current_state(False)
        self.input_const_value(monitor, True, 0.8)
        self.assertFalse(monitor.is_satisfied())

    def test_repeated_press_once(self):
        u"""If pressed repeatedly within the threshold interval, True will be returned"""
        monitor = RepeatedPressMonitor(0.5, 3)

        input_list = [False, True, False, False] * 5
        thread = threading.Thread(
            target=self.input_value_list, args=(monitor, input_list))
        thread.start()

        for _ in range(18):
            self.assertFalse(monitor.is_satisfied())
            time.sleep(0.05)

        # is_satisfied becomes True only once
        time.sleep(_EPSILON)
        self.assertTrue(monitor.is_satisfied())

        for _ in range(14):
            self.assertFalse(monitor.is_satisfied())
            time.sleep(0.05)

        thread.join()

    def test_repeated_press_twice(self):
        u"""If pressed repeatedly in two sets, True will be returned twice"""
        monitor = RepeatedPressMonitor(0.5, 3)

        input_list = [False, True] * 3
        self.input_value_list(monitor, input_list)
        self.assertTrue(monitor.is_satisfied())

        self.input_value_list(monitor, input_list)
        self.assertTrue(monitor.is_satisfied())

    def test_too_long_interval(self):
        u"""If an interval exceeding the threshold is mixed during repeated presses, True will not be returned"""
        monitor = RepeatedPressMonitor(0.5, 3)

        self.input_value_list(monitor, [False, True] * 2)
        time.sleep(0.5)
        self.input_value_list(monitor, [False, True])
        self.assertFalse(monitor.is_satisfied())
