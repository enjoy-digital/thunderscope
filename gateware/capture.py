#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.interconnect import stream

from gateware.datapath import word_layout

# Description --------------------------------------------------------------------------------------
#
# Capture controller (sys clock domain), between the datapath (128-bit words + trigger marks, through
# the clock domain crossing) and the DMA.
#
# The words go through a ring buffer (Block RAM):
# - ARMED: the ring keeps the last `pretrigger` words, nothing is streamed. A trigger mark is only
#          accepted once the pre-trigger words are available.
# - RUN  : from the trigger (or directly when the trigger is disabled, or on `force`), the ring is a
#          regular FIFO to the DMA: the stream starts `pre_words` words before the trigger word and the
#          trigger frame is at byte `16*pre_words + trigger_offset` of the stream.
# - DONE : after `limit` words (0: continuous) or on overflow (FIFO full: DMA/host too slow).

CAPTURE_IDLE  = 0
CAPTURE_FLUSH = 1
CAPTURE_ARMED = 2
CAPTURE_RUN   = 3
CAPTURE_DONE  = 4

# Capture ------------------------------------------------------------------------------------------

class Capture(LiteXModule):
    def __init__(self, depth=8192, flush_cycles=256):
        assert depth == 2**log2_int(depth)
        self.depth = depth
        # Control.
        self.start          = Signal()
        self.stop           = Signal()
        self.force          = Signal()
        self.trigger_enable = Signal()
        self.pretrigger     = Signal(max=depth) # Words.
        self.limit          = Signal(32)        # Words (0: continuous).

        # Status.
        self.state          = Signal(3)
        self.overflow       = Signal()
        self.triggered      = Signal()
        self.forced         = Signal()
        self.pre_words      = Signal(max=depth)
        self.trigger_offset = Signal(4)
        self.trigger_phase  = Signal(24)
        self.delivered      = Signal(32)
        self.level          = Signal(max=depth + 1)

        # Datapath control.
        self.datapath_enable = Signal()

        # Stream.
        self.sink   = sink   = stream.Endpoint(word_layout())
        self.source = source = stream.Endpoint([("data", 128)])

        # # #

        # Ring Buffer ------------------------------------------------------------------------------
        mem    = Memory(128, depth)
        wrport = mem.get_port(write_capable=True)
        rdport = mem.get_port(has_re=True)
        self.specials += mem, wrport, rdport

        wr_ptr = Signal(max=depth)
        rd_ptr = Signal(max=depth)
        level  = self.level
        reset  = Signal()
        write  = Signal()
        drop   = Signal()
        read   = Signal()
        self.comb += [
            wrport.adr.eq(wr_ptr),
            wrport.dat_w.eq(sink.data),
            wrport.we.eq(write),
            rdport.adr.eq(rd_ptr),
            rdport.re.eq(read),
            source.data.eq(rdport.dat_r),
        ]
        self.sync += [
            If(write, wr_ptr.eq(wr_ptr + 1)),
            If(drop | read, rd_ptr.eq(rd_ptr + 1)),
            level.eq(level + write - (drop | read)),
            If(read,
                source.valid.eq(1),
            ).Elif(source.ready,
                source.valid.eq(0),
            ),
            If(reset,
                wr_ptr.eq(0),
                rd_ptr.eq(0),
                level.eq(0),
                source.valid.eq(0),
            )
        ]

        # FSM --------------------------------------------------------------------------------------
        flush     = Signal(max=flush_cycles)
        accepted  = Signal(32) # Words accepted for the stream (pre-trigger words included).
        full      = Signal()
        limited   = Signal()
        ready     = Signal()   # Pre-trigger words available.
        self.comb += [
            full.eq(level == depth),
            limited.eq((self.limit != 0) & (accepted >= self.limit)),
            ready.eq(level >= self.pretrigger),
        ]

        self.fsm = fsm = ResetInserter()(FSM(reset_state="IDLE"))
        self.comb += fsm.reset.eq(self.stop)
        start = [
            NextValue(flush, 0),
            If(self.start,
                NextValue(self.overflow,  0),
                NextValue(self.triggered, 0),
                NextValue(self.forced,    0),
                NextValue(self.delivered, 0),
                NextState("FLUSH"),
            )
        ]
        fsm.act("IDLE",
            self.state.eq(CAPTURE_IDLE),
            sink.ready.eq(1),
            reset.eq(1),
            *start
        )
        fsm.act("FLUSH",
            self.state.eq(CAPTURE_FLUSH),
            sink.ready.eq(1),
            reset.eq(1),
            NextValue(flush, flush + 1),
            If(flush == (flush_cycles - 1),
                NextState("ARMED"),
            )
        )
        trigger = Signal()
        fsm.act("ARMED",
            self.state.eq(CAPTURE_ARMED),
            self.datapath_enable.eq(1),
            sink.ready.eq(1),
            write.eq(sink.valid),
            trigger.eq(sink.valid & sink.trig & ready),
            drop.eq(write & ready & ~trigger),
            If(~self.trigger_enable | self.force,
                # Untriggered: the stream starts with the words already in the ring.
                NextValue(self.forced, self.trigger_enable),
                NextValue(self.triggered, 1),
                NextValue(self.pre_words, level),
                NextValue(self.trigger_offset, 0),
                NextValue(self.trigger_phase,  0),
                NextValue(accepted, level + write),
                drop.eq(0),
                NextState("RUN"),
            ).Elif(trigger,
                NextValue(self.triggered, 1),
                NextValue(self.pre_words, level),
                NextValue(self.trigger_offset, sink.trig_off),
                NextValue(self.trigger_phase,  sink.trig_phase),
                NextValue(accepted, level + 1),
                NextState("RUN"),
            )
        )
        fsm.act("RUN",
            self.state.eq(CAPTURE_RUN),
            self.datapath_enable.eq(~limited),
            sink.ready.eq(1),
            write.eq(sink.valid & ~limited & ~full),
            If(write,
                NextValue(accepted, accepted + 1),
            ),
            read.eq((level != 0) & (~source.valid | source.ready)),
            If(source.valid & source.ready,
                NextValue(self.delivered, self.delivered + 1),
                If((self.limit != 0) & (self.delivered == (self.limit - 1)),
                    NextState("DONE"),
                )
            ),
            If(sink.valid & ~limited & full,
                NextValue(self.overflow, 1),
                NextState("DONE"),
            )
        )
        fsm.act("DONE",
            self.state.eq(CAPTURE_DONE),
            sink.ready.eq(1),
            reset.eq(1),
            *start
        )

# Capture Core -------------------------------------------------------------------------------------

from litex.soc.interconnect.csr import *
from migen.genlib.cdc import MultiReg, PulseSynchronizer

from gateware.datapath import Datapath

class CaptureCore(LiteXModule):
    """Datapath (ADC clock domain) + Clock Domain Crossing + Capture controller (sys) + CSRs."""
    def __init__(self, adc_domain="adc_frame", depth=8192, flush_cycles=256):
        self.raw    = Signal(64)                             # ADC lanes (adc_domain).
        self.source = stream.Endpoint([("data", 128)])       # To DMA (sys).

        # CSRs.
        self._control = CSRStorage(fields=[
            CSRField("start",    offset=0, size=1, pulse=True, description="Start capture."),
            CSRField("stop",     offset=1, size=1, pulse=True, description="Stop capture (back to idle)."),
            CSRField("force",    offset=2, size=1, pulse=True, description="Force trigger."),
            CSRField("stat_rst", offset=3, size=1, pulse=True, description="Reset range statistics."),
            CSRField("latch",    offset=4, size=1, pulse=True, description="Latch statistics/counters."),
        ])
        self._config = CSRStorage(fields=[
            CSRField("source",         offset= 0, size=2, description="Data source.", values=[
                ("``0``", "ADC."),
                ("``1``", "Ramp (bytes 0, 1, 2...)."),
                ("``2``", "Counter (64-bit words)."),
            ]),
            CSRField("channels",       offset= 2, size=2, description="log2(channels): 0: 1, 1: 2, 2: 4."),
            CSRField("mode",           offset= 4, size=2, description="Decimation mode.", values=[
                ("``0``", "Sample."),
                ("``1``", "Peak-detect (min/max)."),
                ("``2``", "High-resolution (16-bit average)."),
            ]),
            CSRField("trigger_enable", offset= 8, size=1, description="Wait for the trigger (else: start directly)."),
            CSRField("hires_shift",    offset=16, size=5, description="log2(decimation) in high-resolution mode."),
        ])
        self._decimation = CSRStorage(24, reset=1, description="Decimation (frames).")
        self._trigger    = CSRStorage(fields=[
            CSRField("type",    offset= 0, size=3, description="0: Rising, 1: Falling, 2: Both, 3: Enter window, 4: Exit window."),
            CSRField("channel", offset= 4, size=2, description="Trigger channel."),
            CSRField("lo",      offset= 8, size=8, description="Low threshold (signed)."),
            CSRField("hi",      offset=16, size=8, description="High threshold (signed)."),
        ])
        self._pretrigger = CSRStorage(bits_for(depth - 1), description="Pre-trigger (128-bit words).")
        self._limit      = CSRStorage(32, description="Capture length (128-bit words, 0: continuous).")
        self._status     = CSRStatus(fields=[
            CSRField("state",          offset= 0, size=3, description="0: Idle, 1: Flush, 2: Armed, 3: Run, 4: Done."),
            CSRField("triggered",      offset= 4, size=1),
            CSRField("forced",         offset= 5, size=1),
            CSRField("overflow",       offset= 6, size=1, description="Capture FIFO overflow (DMA/Host too slow)."),
            CSRField("cdc_overflow",   offset= 7, size=1, description="Clock domain crossing overflow (should not happen)."),
            CSRField("trigger_offset", offset= 8, size=4, description="Byte of the trigger frame in the trigger word."),
        ])
        self._trigger_phase = CSRStatus(24, description="Full-rate frames between the trigger and the trigger frame.")
        self._pre_words     = CSRStatus(bits_for(depth - 1), description="Words before the trigger word in the stream.")
        self._delivered     = CSRStatus(32, description="Words delivered to the DMA.")
        self._level         = CSRStatus(bits_for(depth), description="Capture FIFO level (words).")
        self._depth         = CSRStatus(32, reset=depth, description="Capture FIFO depth (words).")
        self._range_min     = CSRStatus(32, description="Latched per channel minimum (4 x signed 8-bit).")
        self._range_max     = CSRStatus(32, description="Latched per channel maximum (4 x signed 8-bit).")
        self._adc_words     = CSRStatus(32, description="Latched ADC words (64-bit, ADC clock) counter.")
        self._sys_cycles    = CSRStatus(32, description="Latched sys clock cycles counter.")

        # # #

        # Datapath (ADC clock domain).
        self.datapath = datapath = ClockDomainsRenamer(adc_domain)(Datapath())
        self.comb += [
            datapath.raw.eq(self.raw),
            datapath.source_sel.eq(self._config.fields.source),
            datapath.sh.eq(self._config.fields.channels),
            datapath.mode.eq(self._config.fields.mode),
            datapath.hires_shift.eq(self._config.fields.hires_shift),
            datapath.decimation.eq(self._decimation.storage),
            datapath.trig_type.eq(self._trigger.fields.type),
            datapath.trig_channel.eq(self._trigger.fields.channel),
            datapath.trig_lo.eq(self._trigger.fields.lo),
            datapath.trig_hi.eq(self._trigger.fields.hi),
        ]

        # Clock Domain Crossing.
        self.cdc = cdc = stream.ClockDomainCrossing(word_layout(), cd_from=adc_domain, cd_to="sys", depth=32)
        self.comb += datapath.source.connect(cdc.sink)

        # Capture controller (sys clock domain).
        self.capture = capture = Capture(depth=depth, flush_cycles=flush_cycles)
        self.comb += [
            cdc.source.connect(capture.sink),
            capture.source.connect(self.source),
            capture.start.eq(self._control.fields.start),
            capture.stop.eq(self._control.fields.stop),
            capture.force.eq(self._control.fields.force),
            capture.trigger_enable.eq(self._config.fields.trigger_enable),
            capture.pretrigger.eq(self._pretrigger.storage),
            capture.limit.eq(self._limit.storage),
            self._status.fields.state.eq(capture.state),
            self._status.fields.triggered.eq(capture.triggered),
            self._status.fields.forced.eq(capture.forced),
            self._status.fields.overflow.eq(capture.overflow),
            self._status.fields.trigger_offset.eq(capture.trigger_offset),
            self._trigger_phase.status.eq(capture.trigger_phase),
            self._pre_words.status.eq(capture.pre_words),
            self._delivered.status.eq(capture.delivered),
            self._level.status.eq(capture.level),
        ]

        # Control/Status crossings.
        # The enable is decoded from the state of the FSM: registered before the crossing, a glitch
        # of the decoding sampled in the ADC domain else restarts the datapath just after its start.
        datapath_enable = Signal()
        self.sync += datapath_enable.eq(capture.datapath_enable)
        self.specials += MultiReg(datapath_enable, datapath.enable, adc_domain)
        self.specials += MultiReg(datapath.overflow, self._status.fields.cdc_overflow, "sys")
        self.stat_rst_ps = stat_rst_ps = PulseSynchronizer("sys", adc_domain)
        self.latch_ps    = latch_ps    = PulseSynchronizer("sys", adc_domain)
        self.comb += [
            stat_rst_ps.i.eq(self._control.fields.stat_rst),
            datapath.stat_rst.eq(stat_rst_ps.o),
            latch_ps.i.eq(self._control.fields.latch),
        ]
        sync_adc = getattr(self.sync, adc_domain)
        sync_adc += If(latch_ps.o,
            self._range_min.status.eq(Cat(*datapath.range_min)),
            self._range_max.status.eq(Cat(*datapath.range_max)),
            self._adc_words.status.eq(datapath.words),
        )
        sys_cycles = Signal(32)
        self.sync += [
            sys_cycles.eq(sys_cycles + 1),
            If(self._control.fields.latch, self._sys_cycles.status.eq(sys_cycles)),
        ]
