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

"""Static guards: driver code never requests simulation disablement or persistent changes."""

import pathlib
import re

import pytest

SOURCES = sorted((pathlib.Path(__file__).parents[1] / 'meca500_driver').glob('*.py'))
# DeactivateSim: D30, simulation is never disabled by the driver.
# SetSimModeCfg: persistent controller setting; the driver requests the mode explicitly.
FORBIDDEN = re.compile(r'\b(DeactivateSim|SetSimModeCfg)\b')


def test_sources_found():
    assert SOURCES


@pytest.mark.parametrize('path', SOURCES, ids=lambda p: p.name)
def test_no_forbidden_calls(path):
    code = [line for line in path.read_text().splitlines()
            if not line.lstrip().startswith('#')]
    hits = [line for line in code if FORBIDDEN.search(line)]
    # Only the docstring statement of the rule itself is allowed.
    assert all('never' in line.lower() for line in hits), hits


# TODO(phase5): remove when the timed executor adds the first motion commands; its own tests
# then cover what is sent. Until then the driver must not be able to move the arm at all.
MOTION = re.compile(r'\b(Move[A-Z]\w*|SetJointVel\w*|SetCartVel\w*|ResumeMotion|StartProgram)\b')


@pytest.mark.parametrize('path', SOURCES, ids=lambda p: p.name)
def test_no_motion_commands_before_phase_5(path):
    code = [line for line in path.read_text().splitlines()
            if not line.lstrip().startswith('#')]
    assert not [line for line in code if MOTION.search(line)]
