#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from abc import ABC

from .base_action import (
    Advance,
    ShiftRight,
    Sleep,
    SpinAntiClockwise,
    SpinClockwise,
    Stop,
)


class ComplexAction(ABC):
    def __init__(self):
        # 当前动作是否强制执行，默认为强制执行
        self.force = True
        # 当前动作序列是否更新控制器记录的速度，默认为不更新
        self.update_controller_speed = False


class TurnLeftInPlace(ComplexAction):
    def __init__(self):
        super().__init__()
        self.action_seq = [
            Advance(speed=30),
            Sleep(0.9),
            SpinAntiClockwise(speed=40),
            Sleep(0.5),
            Stop(),
        ]


class TurnRightInPlace(ComplexAction):
    def __init__(
        self,
        advance_speed=30,
        advance_time=0.9,
        spin_speed=40,
        spin_time=0.43,
    ):
        super().__init__()
        self.action_seq = [
            Advance(speed=advance_speed),
            Sleep(advance_time),
            SpinClockwise(speed=spin_speed),
            Sleep(spin_time),
            Stop(),
        ]


class TurnAround(ComplexAction):
    def __init__(self):
        super().__init__()
        self.action_seq = [
            Stop(),
            Sleep(0.1),
            Advance(speed=30),
            Sleep(0.5),
            Stop(),
            Sleep(0.2),
            SpinAntiClockwise(speed=50),
            Sleep(0.38),
            Stop(),
            Sleep(0.2),
            Advance(speed=30),
            Sleep(1.0),
            Stop(),
            Sleep(0.2),
            SpinAntiClockwise(speed=50),
            Sleep(0.33),
            Stop(),
        ]


class SpinAntiClockwise180(ComplexAction):
    def __init__(self, spin_speed=50, spin_time=0.75, settle_time=0.2):
        super().__init__()
        self.action_seq = [
            Stop(),
            Sleep(settle_time),
            SpinAntiClockwise(speed=spin_speed),
            Sleep(spin_time),
            Stop(),
        ]


class Start(ComplexAction):
    def __init__(self):
        super().__init__()
        self.update_controller_speed = True
        self.action_seq = [
            Advance(speed=35),
            Sleep(0.2),
            Advance(speed=25),
        ]


class Sto(ComplexAction):
    def __init__(self):
        super().__init__()
        self.update_controller_speed = True
        self.action_seq = [
            Stop(),
            Sleep(2.0),
            ShiftRight(speed=50),
            Sleep(1.5),
            Stop(),
        ]


class Parking(ComplexAction):
    def __init__(
        self,
        enter_advance_speed=30,
        enter_advance_time=0.9,
        enter_spin_speed=40,
        enter_spin_time=0.43,
        parking_wait_time=2.0,
        turnaround_speed=50,
        turnaround_time=0.75,
        turnaround_settle_time=0.2,
        exit_advance_speed=30,
        exit_advance_time=0.9,
        exit_spin_speed=40,
        exit_spin_time=0.43,
        recover_speed=30,
        recover_time=0.5,
    ):
        super().__init__()
        enter = [
            SpinClockwise(speed=enter_spin_speed),
            Sleep(enter_spin_time),
            Advance(speed=enter_advance_speed),
            Sleep(enter_advance_time),
            Stop(),
        ]
        turn_back = SpinAntiClockwise180(
            spin_speed=turnaround_speed,
            spin_time=turnaround_time,
            settle_time=turnaround_settle_time,
        ).action_seq
        exit_p = TurnRightInPlace(
            advance_speed=exit_advance_speed,
            advance_time=exit_advance_time,
            spin_speed=exit_spin_speed,
            spin_time=exit_spin_time,
        ).action_seq
        self.action_seq = (
            [Stop()]
            + enter
            + [Sleep(parking_wait_time)]
            + turn_back
            + [Sleep(turnaround_settle_time)]
            + exit_p
            + [Advance(speed=recover_speed), Sleep(recover_time), Stop()]
        )
