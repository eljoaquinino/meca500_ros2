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

"""State transitions follow exactly the design's state diagram (D33)."""

from meca500_driver.state import DriverState as S, IllegalTransition, StateMachine, TRANSITIONS
import pytest

DIAGRAM = {
    (S.DISCONNECTED, S.INITIALIZING), (S.INITIALIZING, S.READY), (S.READY, S.EXECUTING),
    (S.EXECUTING, S.READY), (S.EXECUTING, S.CANCELLING), (S.CANCELLING, S.READY),
    (S.INITIALIZING, S.FAULT), (S.READY, S.FAULT), (S.EXECUTING, S.FAULT),
    (S.CANCELLING, S.FAULT), (S.FAULT, S.INITIALIZING), (S.READY, S.DISCONNECTED),
    (S.FAULT, S.DISCONNECTED),
}


def test_table_matches_design_diagram():
    assert {(a, b) for a, targets in TRANSITIONS.items() for b in targets} == DIAGRAM


def test_starts_disconnected():
    assert StateMachine().state is S.DISCONNECTED


@pytest.mark.parametrize('old, new', sorted(
    {(a, b) for a in S for b in S} - DIAGRAM, key=lambda p: (p[0].name, p[1].name)))
def test_every_other_transition_is_rejected(old, new):
    sm = StateMachine()
    sm._state = old
    with pytest.raises(IllegalTransition):
        sm.transition(new)
    assert sm.state is old


def test_listener_receives_each_change_with_reason():
    seen = []
    sm = StateMachine(listener=lambda *a: seen.append(a))
    sm.transition(S.INITIALIZING, 'start')
    sm.transition(S.FAULT, 'reset required')
    assert seen == [(S.DISCONNECTED, S.INITIALIZING, 'start'),
                    (S.INITIALIZING, S.FAULT, 'reset required')]
    assert sm.reason == 'reset required'


def test_transition_from_changes_state_only_if_still_expected():
    seen = []
    sm = StateMachine(listener=lambda *a: seen.append(a))
    sm.transition(S.INITIALIZING)
    sm.transition(S.READY)
    assert sm.transition_from(S.READY, S.FAULT, 'stale')
    assert sm.state is S.FAULT and sm.reason == 'stale'
    # Another thread got there first (e.g. shutdown): no change, no listener call, no error.
    seen.clear()
    assert not sm.transition_from(S.READY, S.FAULT, 'stale again')
    assert sm.state is S.FAULT and seen == []


def test_transition_from_still_enforces_the_diagram():
    sm = StateMachine()
    with pytest.raises(IllegalTransition):
        sm.transition_from(S.DISCONNECTED, S.READY)
