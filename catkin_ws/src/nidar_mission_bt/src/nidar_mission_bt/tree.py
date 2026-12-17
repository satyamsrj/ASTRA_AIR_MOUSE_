"""The mission tree (BT implementation doc §6.1).

Root: reactive Selector (no memory), so the safety and return branches are re-evaluated every
tick and preempt whatever is running. NormalMission and ReturnHome are Sequences with memory,
so finished steps (takeoff, entry) are never re-run.
"""
import py_trees
from py_trees.composites import Selector, Sequence

from . import behaviours as b


def build(ctx):
    safety = Sequence('SafetyOverride', memory=True, children=[
        b.AnyCritical('AnyCritical', ctx),
        b.RevokeFuel('RevokeFuel', ctx),
        b.ExecuteFailsafe('ExecuteFailsafe', ctx),
    ])
    return_home = Sequence('ReturnHome', memory=True, children=[
        b.ReturnRequired('ReturnRequired', ctx),
        b.StopFuelAndWaitHandover('StopFuelAndWaitHandover', ctx),
        b.CameraSweep('CameraSweep', ctx),      # camera_search.enabled false: SUCCESS at once
        b.FollowBreadcrumbs('FollowBreadcrumbs', ctx),
        b.AlignOverPad('AlignOverPad', ctx),
        b.LandAndConfirm('LandAndConfirm', ctx),
    ])
    normal = Sequence('NormalMission', memory=True, children=[
        b.PreflightGate('PreflightGate', ctx),
        b.ArmAndClimb('ArmAndClimb', ctx),
        b.ApproachAndCrossDoor('ApproachAndCrossDoor', ctx),
        b.StartFuel('StartFuel', ctx),
        # Reactive: a lost FUEL preempts monitoring; once the restarted FUEL is re-triggered the
        # condition fails again and monitoring resumes (with a fresh plateau window).
        Selector('Explore', memory=False, children=[
            Sequence('FuelRecovery', memory=True, children=[
                b.FuelLost('FuelLost', ctx),
                b.RecoverFuel('RecoverFuel', ctx),
            ]),
            b.MonitorExploration('MonitorExploration', ctx),
        ]),
    ])
    root = Selector('MissionRoot', memory=False, children=[safety, return_home, normal])
    return py_trees.trees.BehaviourTree(root)


def active_leaf(tree):
    """Name of the deepest RUNNING (or last ticked) behaviour, for status reporting."""
    node = tree.root
    tip = node.tip()
    return tip.name if tip is not None else node.name
