# SPDX-FileCopyrightText: 2026 ETH Zurich and University of Bologna
# SPDX-License-Identifier: Apache-2.0

"""Two backpressure routers in series.

A master issues back-to-back reads through r_first -> r_second -> memory. r_second's one-pending
rule denies r_first's delayed forward, so r_first keeps its request pending and denies the
master's next read by its own one-pending rule. When r_second retries r_first, r_first forwards
its pending request and must then retry the master, whose denied read otherwise waits forever.
"""

from pathlib import Path

import gvsoc.systree
import gvsoc.runner
import vp.clock_domain
from gvrun.parameter import TargetParameter
from interco.router_v2 import Router, RouterConfig, RouterMapping, KIND_BACKPRESSURE
from memory.memory_v3 import Memory, MemoryV3Config

MEM_BASE = 0x1000_0000
MEM_SIZE = 0x1_0000


class Chip(gvsoc.systree.Component):
    def __init__(self, parent, name=None):
        super().__init__(parent, name)
        TargetParameter(self, name='case', value='chain', description='Test case', cast=str)
        clock = vp.clock_domain.Clock_domain(self, 'clock', frequency=100_000_000)

        master = gvsoc.systree.Component(self, 'master')
        master.add_sources([str(Path(__file__).resolve().parent / 'chain_master.cpp')])
        master.add_properties(dict(base=MEM_BASE, size=4, nb_reqs=8, timeout=1000))

        # The second router holds each request longer than the first, so the first one's
        # delayed forward finds it busy.
        r_first = Router(self, 'r_first', config=RouterConfig(
            kind=KIND_BACKPRESSURE, bandwidth=4, latency=1))
        r_second = Router(self, 'r_second', config=RouterConfig(
            kind=KIND_BACKPRESSURE, bandwidth=4, latency=3))
        mem = Memory(self, 'mem', config=MemoryV3Config(size=MEM_SIZE))

        self.bind(master, 'output', r_first, 'input')
        r_first.o_MAP(r_second.i_INPUT(0), RouterMapping(
            name='r_second', base=MEM_BASE, size=MEM_SIZE, remove_base=False))
        r_second.o_MAP(mem.i_INPUT(), RouterMapping(name='mem', base=MEM_BASE, size=MEM_SIZE))
        for component in (master, r_first, r_second, mem):
            clock.o_CLOCK(component.i_CLOCK())


class Target(gvsoc.runner.Target):
    gapy_description = 'backpressure router chain testbench'
    model = Chip
    name = 'test'
