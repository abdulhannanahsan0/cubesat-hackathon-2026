"""
state_machine.py — Deterministic System State & Payload Activity Manager
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import logging
import threading
from typing import Callable, List, Optional
from comms.protocol_codec import SystemState, PayloadActivity

logger = logging.getLogger("StateMachine")


class PayloadStateMachine:
    def __init__(self):
        self._lock = threading.Lock()
        self._system_state = SystemState.BOOT
        self._payload_activity = PayloadActivity.IDLE
        self._listeners: List[Callable[[SystemState, PayloadActivity], None]] = []

    @property
    def system_state(self) -> SystemState:
        with self._lock:
            return self._system_state

    @property
    def payload_activity(self) -> PayloadActivity:
        with self._lock:
            return self._payload_activity

    def add_state_change_listener(self, callback: Callable[[SystemState, PayloadActivity], None]):
        """Registers listener invoked on any state transition."""
        with self._lock:
            self._listeners.append(callback)

    def transition_system_state(self, new_state: SystemState, reason: str = "") -> bool:
        """
        Transitions overall spacecraft payload system state.
        Valid transitions:
        BOOT -> NORMAL | FAULT
        NORMAL -> SAFE_MODE | FAULT
        SAFE_MODE -> NORMAL | FAULT
        FAULT -> SAFE_MODE | NORMAL (on recovery)
        """
        with self._lock:
            old_state = self._system_state
            if old_state == new_state:
                return True

            logger.info(f"System State Transition: {old_state.name} -> {new_state.name} [Reason: {reason}]")
            self._system_state = new_state

            if new_state == SystemState.SAFE_MODE:
                # Force payload activity to IDLE on Safe Mode
                self._payload_activity = PayloadActivity.IDLE

            self._notify_listeners_unlocked(new_state, self._payload_activity)
            return True

    def set_payload_activity(self, activity: PayloadActivity, reason: str = "") -> bool:
        """
        Updates currently active payload activity.
        Rejects heavy payload activations if system is in SAFE_MODE.
        """
        with self._lock:
            if self._system_state == SystemState.SAFE_MODE and activity != PayloadActivity.IDLE:
                logger.warning(f"Rejected payload activity {activity.name}: System is in SAFE_MODE.")
                return False

            old_activity = self._payload_activity
            if old_activity == activity:
                return True

            logger.info(f"Payload Activity Change: {old_activity.name} -> {activity.name} [Reason: {reason}]")
            self._payload_activity = activity
            self._notify_listeners_unlocked(self._system_state, activity)
            return True

    def is_payload_busy(self) -> bool:
        """Returns True if a payload instrument is actively executing."""
        with self._lock:
            return self._payload_activity != PayloadActivity.IDLE

    def _notify_listeners_unlocked(self, sys_st: SystemState, act_st: PayloadActivity):
        for listener in self._listeners:
            try:
                listener(sys_st, act_st)
            except Exception as e:
                logger.error(f"Error in state change listener: {e}")
