# Copyright 2026 Joaquín A. Gómez
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Joaquín A. Gómez nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Driver states and the transitions permitted between them (design D33)."""

import enum
import threading


class DriverState(enum.Enum):
    """Lifecycle of the controller connection, as drawn in the design's state diagram."""

    DISCONNECTED = 'DISCONNECTED'
    INITIALIZING = 'INITIALIZING'
    READY = 'READY'
    EXECUTING = 'EXECUTING'
    CANCELLING = 'CANCELLING'
    FAULT = 'FAULT'


S = DriverState

# Exactly the arrows of the design diagram. Anything else is a bug and raises.
TRANSITIONS = {
    S.DISCONNECTED: {S.INITIALIZING},
    S.INITIALIZING: {S.READY, S.FAULT},
    S.READY: {S.EXECUTING, S.FAULT, S.DISCONNECTED},
    S.EXECUTING: {S.READY, S.CANCELLING, S.FAULT},
    S.CANCELLING: {S.READY, S.FAULT},
    S.FAULT: {S.INITIALIZING, S.DISCONNECTED},
}


class IllegalTransition(RuntimeError):
    """A transition that the state diagram does not permit was requested."""


class StateMachine:
    """
    Thread-safe holder of the current DriverState.

    The listener is called as listener(old, new, reason) after every change, outside the lock,
    so it may publish or log without risking a deadlock.
    """

    def __init__(self, listener=None):
        self._lock = threading.Lock()
        self._state = DriverState.DISCONNECTED
        self._reason = 'not started'
        self._listener = listener

    @property
    def state(self):
        """Return the current state."""
        with self._lock:
            return self._state

    @property
    def reason(self):
        """Return the reason given for the latest transition."""
        with self._lock:
            return self._reason

    def transition(self, new, reason=''):
        """Move to `new`, or raise IllegalTransition if the diagram does not allow it."""
        with self._lock:
            old = self._state
            if new not in TRANSITIONS[old]:
                raise IllegalTransition(f'{old.name} -> {new.name} is not permitted')
            self._state = new
            self._reason = reason
        if self._listener is not None:
            self._listener(old, new, reason)

    def transition_from(self, expected, new, reason=''):
        """
        Move from `expected` to `new` only if the state is still `expected`; return whether it did.

        For threads that observe a condition while another thread may change the state first
        (e.g. the stale-feedback check racing a shutdown).
        """
        with self._lock:
            old = self._state
            if old is not expected:
                return False
            if new not in TRANSITIONS[old]:
                raise IllegalTransition(f'{old.name} -> {new.name} is not permitted')
            self._state = new
            self._reason = reason
        if self._listener is not None:
            self._listener(old, new, reason)
        return True
