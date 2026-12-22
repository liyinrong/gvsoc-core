# SPDX-FileCopyrightText: 2026 ETH Zurich and University of Bologna
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
from utils.io_v2_beat_adapter import IoV2BeatAdapter
import gvsoc.systree
import gvsoc.runner
import vp.clock_domain
from gvrun.parameter import TargetParameter
from interco.router_v2 import Router, RouterConfig, KIND_BEAT


class Chip(gvsoc.systree.Component):
    def __init__(self, parent, name=None):
        super().__init__(parent, name)
        case = TargetParameter(
            self, name='case', value='read_any',
            description='Denial and retry scenario', cast=str).get_value()
        clock = vp.clock_domain.Clock_domain(
            self, 'clock', frequency=100_000_000)
        master = gvsoc.systree.Component(self, 'master')
        master.add_sources([str(Path(__file__).resolve().parent / 'stub_master.cpp')])
        read_size = 512 if case == 'response_hold' else 32
        write_size = 32 if 'middle' in case else 8
        master.add_properties(dict(
            beat_width=8, logname='master', quit_after_cycles=400,
            schedule=[
                dict(cycle=10, addr=0x10000000, size=read_size,
                     burst_id=1, name='read',
                     deny_beats=[0] if 'response' in case else [],
                     retry_delay=60),
                dict(cycle=30 if case == 'serialized' else 11,
                     addr=0x10000218, size=write_size, is_write=True,
                     burst_id=2, name='write')]))
        adapter = IoV2BeatAdapter(self, 'adapter', beat_width=8)
        target = gvsoc.systree.Component(self, 'target')
        target.add_sources(['strict_target.cpp'])
        target.add_properties(dict(
            no_denial=case in ('no_deny', 'response_hold') or 'ooo' in case,
            deny_write='write' in case,
            async_resp='async' in case or case == 'response_hold',
            reorder='ooo' in case,
            channel_specific=case.endswith('channel'),
            repeats=3 if case.startswith('repeat') else 1,
            expected_reads=read_size // 8,
            expected_writes=write_size // 8,
            deny_index=1 if 'middle' in case else 0))
        # Raw bindings intentionally avoid auto-inserting a second adapter.
        if case.startswith('router_'):
            router = Router(self, 'dma_router', config=RouterConfig(
                kind=KIND_BEAT, width=8, shared_rw_channel=False,
                max_pending_bursts_per_input=8, max_input_pending_size=16))
            router.add_mapping('downstream', base=0x10000000, size=0x10000)
            self.bind(master, 'output', router, 'input')
            self.bind(router, 'downstream', adapter, 'input')
            clock.o_CLOCK(router.i_CLOCK())
        else:
            self.bind(master, 'output', adapter, 'input')
        self.bind(adapter, 'output', target, 'input')
        for component in (master, adapter, target):
            self.bind(clock, 'out', component, 'clock')


class Target(gvsoc.runner.Target):
    model = Chip
    name = 'test'
    gapy_description = 'Isolated native beat adapter request/retry review'
