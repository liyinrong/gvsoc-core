/*
 * Copyright (C) 2020 SAS, ETH Zurich and University of Bologna
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * io_v2 variant of the Spatz vector LSU. Functionally equivalent to the v1
 * model in spatz_vlsu.cpp; the IO-side plumbing follows io_v2 semantics:
 *
 *   - master ports are vp::IoMaster from <vp/itf/io_v2.hpp>, retry/resp
 *     callbacks passed at port construction (muxed variant so one pair of
 *     callbacks dispatches by port id)
 *   - request statuses are IO_REQ_DONE / IO_REQ_GRANTED / IO_REQ_DENIED;
 *     errors travel on the response status (IO_RESP_OK / IO_RESP_INVALID)
 *   - a DENIED request is parked on its port and re-issued synchronously
 *     inside the retry() callback, as required by deny/retry arbiters such
 *     as interco.log_ico_v2 (their accept window is only open for the
 *     duration of the synchronous retry call). Contrary to the v1 model,
 *     a denied burst stalls only its own port: the other ports keep
 *     streaming, matching the per-port valid/ready handshake of the RTL
 *     TCDM interconnect.
 *
 * Burst bookkeeping (per-port in-order ROB, delayed synchronous responses,
 * VRF commit for chaining) mirrors the v1 implementation. The request is
 * associated to its ROB entry through req->initiator since io_v2 removed
 * the argument stack.
 */

#include <algorithm>
#include <cstring>
#include <cpu/iss_v2/include/cores/vector_unit/vector_unit.hpp>

// Bytes one beat of a port-zero burst carries. The burst adapter stripes a
// window back over the lanes this way -- beat k at 4*k, on lane k % ports
// (spatz_burst_adapter.cpp, spatz_wide_burst_adapter.sv) -- and 4 is
// MemDataWidthB of the RTL VLSU in the configuration that uses bursts.
#define VLSU_BURST_BEAT_SIZE 4

VuLsu::VuLsu(Vu &vu, Iss &iss)
: VuBlock(&vu, "vlsu"), vu(vu),
nb_pending_insn(*this, "nb_pending_insn", 8, true),
fsm_event(this, &VuLsu::fsm_handler),
event_label(*this, "label", 0, gv::Vcd_event_type_string)
{
    this->traces.new_trace("trace", &this->trace, vp::DEBUG);
    this->traces.new_trace_event("active", &this->event_active, 1);
    this->traces.new_trace_event("pc", &this->event_pc, 64);
    this->traces.new_trace_event("queue", &this->event_queue, 64);

    this->insns.resize(VuLsu::queue_size);

    int nb_ports = iss.cfg.vu.nb_ports;
    this->nb_ports = nb_ports;

    this->event_addr.resize(nb_ports);
    this->event_size.resize(nb_ports);
    this->event_is_write.resize(nb_ports);

    for (int i=0; i<nb_ports; i++)
    {
        this->traces.new_trace_event("port_" + std::to_string(i) + "/addr",
            &this->event_addr[i], 64);
        this->traces.new_trace_event("port_" + std::to_string(i) + "/size",
            &this->event_size[i], 64);
        this->traces.new_trace_event("port_" + std::to_string(i) + "/is_write",
            &this->event_is_write[i], 1);
    }

    // io_v2 IoMaster has no default constructor — every port must be
    // built with its retry/resp callbacks. Use the muxed variant so a
    // single pair of callbacks demuxes by port id.
    this->ports.reserve(nb_ports);
    for (int i=0; i<nb_ports; i++)
    {
        this->ports.emplace_back(i, &VuLsu::port_retry_muxed, &VuLsu::port_resp_muxed);
        iss.new_master_port("vlsu_" + std::to_string(i), &this->ports[i], this);
    }

    int nb_outstanding_reqs = iss.cfg.vu.nb_outstanding_reqs;
    this->nb_outstanding_reqs = nb_outstanding_reqs;
    this->req_queues.resize(nb_ports);
    for (int i=0; i<nb_ports; i++)
    {
        this->req_queues[i] = new vp::Queue(this, "port_" + std::to_string(i) + "_reqs");
    }

    this->requests.resize(nb_ports * nb_outstanding_reqs);
    this->denied_reqs.resize(nb_ports);
    this->request_spills.resize(nb_ports);
    this->spill_block_cycle.resize(nb_ports, -1);
    this->port_issue_cycle.resize(nb_ports, -1);

    this->rob.resize(nb_ports);
    this->rob_next.resize(nb_ports);
    this->rob_first.resize(nb_ports);
    this->rob_count.resize(nb_ports);
    this->rob_available.resize(nb_ports);
    this->rob_pop_cycle.resize(nb_ports, -1);
    this->store_words.resize(nb_ports);
    this->lane_share.resize(nb_ports);
    this->lane_issued.resize(nb_ports);
    this->padding_left.resize(nb_ports);
    for (int i=0; i<nb_ports; i++)
    {
        this->rob[i].resize(nb_outstanding_reqs);
    }

    // Port-zero load bursts: the target passes vu/spatz_burst and the width of
    // one burst window, and the down-stream adapter expands a window into
    // VLSU_BURST_BEAT_SIZE-byte beats over the lanes.
    this->burst_enabled = iss.cfg.vu.spatz_burst;
    this->max_burst_words = iss.cfg.vu.spatz_max_burst_words;
    this->burst_align_bytes = (iss_addr_t)this->max_burst_words * this->vu.lane_width;
    if (this->max_burst_words < 2 || this->vu.lane_width != VLSU_BURST_BEAT_SIZE ||
        (this->burst_align_bytes & (this->burst_align_bytes - 1)) != 0 ||
        (this->max_burst_words + nb_ports - 1) / nb_ports > nb_outstanding_reqs)
    {
        // A window shorter than the two words a burst needs, a lane whose
        // width is not one beat (the adapter would stripe the window
        // differently from the RTL VLSU), a span the alignment mask cannot
        // express, or a configured window no lane's buffer can hold.
        this->burst_enabled = false;
    }
    this->burst_load = false;
    // One in-flight descriptor per possible buffer row, plus one deciding
    // or reserving a window while older windows are full.
    this->bursts.resize(nb_outstanding_reqs + 1);
    for (VlsuBurst &burst : this->bursts)
    {
        burst.lane_first.resize(nb_ports);
        burst.lane_share.resize(nb_ports);
        burst.reserved_rows.resize(nb_ports);
    }
}

void VuLsu::start()
{
}

// Whether the request side of the VLSU has handed the on-going operation over.
// The next instruction may only enter once it has, which is why the VLSU can
// hold four operations architecturally but only two on the request side: the
// one issuing and the one waiting behind it. The release is driven by the
// memory side -- every port's element counter reaching its maximum and no
// write left pending (spatz_vlsu.sv, queue_control). The previous operation's
// data commits a memory round trip later.
bool VuLsu::request_released()
{
    int64_t cycle = this->vu.iss.clock.get_cycles();

    if (this->pending_size != 0 || cycle < this->request_release_cycle ||
        this->last_store_issue_cycle == cycle)
    {
        return false;
    }

    for (int owed : this->padding_left)
        if (owed != 0) return false;
    for (const auto &spill : this->request_spills)
        for (const auto &entry : spill)
            if (entry.request->get_is_write()) return false;

    return true;
}

bool VuLsu::is_full()
{
    // Four architectural entries, but only two on the request side, one of
    // which the on-going operation holds until the memory side releases it.
    int request_entries = this->nb_waiting_insn + (this->request_released() ? 0 : 1);

    return this->nb_pending_insn.get() == VuLsu::queue_size || request_entries >= 2;
}

void VuLsu::reset(bool active)
{
    if (active)
    {
        uint8_t zero = 0;
        this->event_active.event(&zero);
        for (int i=0; i<nb_ports; i++)
        {
            this->event_addr[i].event(&zero);
            this->event_size[i].event(&zero);
            this->event_is_write[i].event(&zero);
        }
        this->insn_first = 0;
        this->insn_first_waiting = 0;
        this->insn_last = 0;
        this->nb_waiting_insn = 0;
        this->pending_size = 0;
        this->pending_is_write = false;
        this->allocating_burst = nullptr;
        this->insn_ongoing = 0;
        this->nb_pending_stores = 0;
        this->last_store_response_cycle = -1;
        this->free_store_requests.clear();
        for (auto &req : this->store_requests) this->free_store_requests.push_back(&req);
        this->load_writebacks.clear();
        this->load_counter_ready_cycle = -1;
        this->load_write_cycle = -1;

        for (VuLsuPendingInsn &slot : this->insns)
        {
            slot.done = false;
            slot.is_store = false;
        }

        // Since the request queues are cleared with the reset, we need to put back requests
        // in each queue
        int nb_ports = this->vu.iss.cfg.vu.nb_ports;
        int nb_outstanding_reqs = this->vu.iss.cfg.vu.nb_outstanding_reqs;
        int req_id = 0;
        for (int i=0; i<nb_ports; i++)
        {
            for (int j=0; j<nb_outstanding_reqs; j++)
            {
                this->req_queues[0]->push_back(&this->requests[req_id++]);
            }
        }

        for (int i=0; i<nb_ports; i++)
        {
            this->denied_reqs[i] = nullptr;
            this->request_spills[i].clear();
            this->spill_block_cycle[i] = -1;
            this->port_issue_cycle[i] = -1;
            this->rob_next[i] = 0;
            this->rob_first[i] = 0;
            this->rob_count[i] = 0;
            this->rob_available[i] = nb_outstanding_reqs;
            this->rob_pop_cycle[i] = -1;

            for (size_t j=0; j<this->rob[i].size(); j++)
            {
                this->rob[i][j] = VlsuRobEntry();
            }
        }

        while (!this->delayed_bursts.empty())
        {
            this->delayed_bursts.pop();
        }

        for (auto &words : this->store_words)
        {
            words.clear();
        }
        this->buffered_store = false;
        this->store_total_size = 0;
        this->store_read_size = 0;
        this->store_base_addr = 0;
        this->store_row_cycle = -1;
        for (auto &owed : this->padding_left)
        {
            owed = 0;
        }

        this->burst_load = false;
        for (VlsuBurst &burst : this->bursts)
        {
            // The requests are all pushed back into their queues just above,
            // so no burst keeps one.
            burst.allocated = false;
            burst.req = nullptr;
            burst.returned = 0;
        }

        this->op_timestamp = -1;
        this->prev_is_write = false;
        this->prev_is_indexed = false;
        this->request_release_cycle = -1;
        this->last_store_issue_cycle = -1;
    }
}

void VuLsu::enqueue_insn(PendingInsn *pending_insn)
{
    iss_insn_t *insn = this->vu.iss.exec.get_insn(pending_insn->entry);
    this->trace.msg(vp::Trace::LEVEL_TRACE, "Enqueue instruction (pc: 0x%lx, id: %d)\n",
        insn->addr, pending_insn->id);
    uint8_t one = 1;
    this->event_active.event(&one);
    this->event_queue.event((uint8_t *)&insn->addr);

    // Push the instruction in the queue for the FSM. The +1 keeps it from being executed immediately in the same cycle.
    pending_insn->timestamp = this->vu.iss.clock.get_cycles() + 1;
    VuLsuPendingInsn &slot = this->insns[this->insn_last];
    slot.enqueue_cycle = this->vu.iss.clock.get_cycles();
    this->insn_last = (this->insn_last + 1) % VuLsu::queue_size;
    slot.insn = pending_insn;
    slot.nb_pending_bursts = 0;
    slot.lane_remaining.clear();
    slot.done = false;
    this->nb_pending_insn.inc(1);
    this->nb_waiting_insn++;

    this->fsm_event.enable();
}

void VuLsu::isa_init()
{
    // Attach handlers to instructions so that we can quickly handle load and stores differently
    for (iss_decoder_item_t *insn: *this->vu.iss.decode.get_insns_from_tag("vload"))
    {
        insn->u.insn.block_handler = (void *)&VuLsu::handle_insn_load;
    }
    for (iss_decoder_item_t *insn: *this->vu.iss.decode.get_insns_from_tag("vstore"))
    {
        insn->u.insn.block_handler = (void *)&VuLsu::handle_insn_store;
    }
    for (iss_decoder_item_t *insn: *this->vu.iss.decode.get_insns_from_tag("vload_strided"))
    {
        insn->u.insn.block_handler = (void *)&VuLsu::handle_insn_load_strided;
    }
    for (iss_decoder_item_t *insn: *this->vu.iss.decode.get_insns_from_tag("vstore_strided"))
    {
        insn->u.insn.block_handler = (void *)&VuLsu::handle_insn_store_strided;
    }
    for (iss_decoder_item_t *insn: *this->vu.iss.decode.get_insns_from_tag("vload_indexed"))
    {
        insn->u.insn.block_handler = (void *)&VuLsu::handle_insn_load_indexed;
    }
    for (iss_decoder_item_t *insn: *this->vu.iss.decode.get_insns_from_tag("vstore_indexed"))
    {
        insn->u.insn.block_handler = (void *)&VuLsu::handle_insn_store_indexed;
    }
}

void VuLsu::handle_insn_load_strided(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, false, insn->out_regs[0], true, _this->insns[_this->insn_first_waiting].insn->reg_2);
}

void VuLsu::handle_insn_store_strided(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, true, insn->in_regs[1], true, _this->insns[_this->insn_first_waiting].insn->reg_3);
}

void VuLsu::handle_insn_load_indexed(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, false, insn->out_regs[0], false, 0, insn->in_regs[1]);
}

void VuLsu::handle_insn_store_indexed(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, true, insn->in_regs[1], false, 0, insn->in_regs[2]);
}

void VuLsu::handle_access(iss_insn_t *insn, bool is_write, int reg, bool do_stride, iss_reg_t stride, int reg_indexed)
{
    // A load or store instruction is starting, just store information about the first burst and let
    // the FSM handle all the bursts.
    unsigned int sewb = this->vu.iss.vector.sewb;
    unsigned int lmul = this->vu.iss.vector.lmul;
    this->pending_vreg = reg;
    this->pending_velem = velem_get(&this->vu.iss, reg, 0, sewb, lmul);
    this->vstart = this->vu.iss.csr.vstart.value;
    this->pending_velem_base = this->pending_velem;
    this->pending_addr = this->insns[this->insn_first_waiting].insn->reg;
    this->pending_is_write = is_write;
    int inst_elem_size = insn->uim[1] >= 5 ? 1 << (insn->uim[1] - 4) : 1 << 0;
    int elem_size = reg_indexed != -1 ? sewb : inst_elem_size;
    this->pending_size = this->vu.iss.csr.vl.value > this->vu.iss.csr.vstart.value ?
        (this->vu.iss.csr.vl.value - this->vu.iss.csr.vstart.value) * elem_size : 0;

    // The transfer's immutable base. RTL fixes a word's port and position by
    // index -- request k belongs to port k % NrMemPorts, at offset k of the
    // transfer (spatz_vlsu.sv, gen_mem_req_addr). A denied or full port
    // keeps its own words instead of the ports reached later taking them over.
    // Every request below is derived from this base and the port's own count.
    this->xfer_addr = this->pending_addr;
    this->xfer_velem = this->pending_velem;
    this->xfer_vstart = this->vstart;
    this->xfer_size = this->pending_size;
    this->burst_bytes = 0;
    this->xfer_nreq = (do_stride || reg_indexed != -1) ?
        (iss_addr_t)(this->pending_size / elem_size) :
        (this->pending_size + this->vu.lane_width - 1) / this->vu.lane_width;

    this->stride = stride;
    this->strided = do_stride;
    this->elem_size = elem_size;
    this->inst_elem_size = inst_elem_size;
    this->pending_velem += this->vstart * elem_size;
    this->pending_velem_base = this->pending_velem;
    this->xfer_velem = this->pending_velem;
    if (!do_stride && reg_indexed == -1)
        this->pending_addr += this->vstart * elem_size;
    else if (do_stride)
        this->pending_addr += this->vstart * stride;
    this->xfer_addr = this->pending_addr;
    this->reg_indexed = reg_indexed;
    this->pending_elem = 0;

    // Reset the contiguous-frontier bookkeeping for this instruction's bursts.
    // Element offsets are absolute, so remember where it starts.
    this->insns[this->insn_first_waiting].base_vstart = this->vstart;
    this->insns[this->insn_first_waiting].contig_bytes = 0;
    this->insns[this->insn_first_waiting].done_ranges.clear();
    this->insns[this->insn_first_waiting].is_store = is_write;
    if (this->vstart != 0)
    {
        // Chaining frontiers are relative to the instruction's first byte.
        // A restarted transfer preserves a prefix that these counters do not
        // describe, so wait for whole-instruction dependencies in either direction.
        this->insns[this->insn_first_waiting].insn->in_can_be_chained = false;
        this->insns[this->insn_first_waiting].insn->out_can_be_chained = false;
    }
    if (this->pending_size == 0)
    {
        this->insns[this->insn_first_waiting].done = true;
        this->request_release_cycle = this->vu.iss.clock.get_cycles() + 1;
    }

    if (!is_write && !do_stride && reg_indexed == -1)
    {
        uint8_t *dest = this->vu.iss.arch.vload_dest(elem_size, this->pending_size);
        if (dest != NULL)
        {
            // The transfer's data goes there instead of the VRF, from its first byte.
            this->pending_velem = dest;
            this->pending_velem_base = dest;
            this->xfer_velem = dest;
        }
    }

    // Masked access: v0 selects which elements take part. On RTL this never
    // changes the request stream -- spatz_vlsu.sv issues a request for every
    // element position and applies v0 as a byte strobe on stores
    // (mem_req_strb) and as a VRF write byte enable on loads (vrf_req_d.wbe)
    // -- so the model applies it the same way, per request, at no cycle cost.
    this->masked = insn->desc->has_vm && insn->uim[0] == 0;

    // A unit-stride access whose base address is not aligned on the lane
    // width is issued one element per request, like on RTL where the VLSU
    // falls back to a single-element mode. This also keeps every request
    // within a single TCDM bank word, since the interconnect does not split
    // requests. Elements themselves must be naturally aligned, like on RTL.
    this->single_element = !do_stride && reg_indexed == -1 &&
        (this->pending_addr & (this->vu.lane_width - 1)) != 0;

    if (this->single_element)
    {
        // Each port owns full lane-width words of the vector, like on RTL,
        // so that elements sharing a word are issued on the same port on
        // consecutive cycles instead of conflicting on the same memory bank
        // in the same cycle.
        this->se_base_addr = this->pending_addr;
        this->se_base_velem = this->pending_velem;
        this->se_base_vstart = this->vstart;
        this->se_nb_elems = this->pending_size / elem_size;
        this->se_port_count.assign(this->nb_ports, 0);
    }

    // Store operand buffering. The vrf_re_o[0] path in spatz_vlsu.sv reads
    // a row out of the register file in a single registered access and fills EVERY lane's
    // buffer with it, gated on all of them having room and on the commit
    // counter still having work -- never on a memory port being ready. Each
    // lane then pops its own word whenever its port can take it. The model
    // reproduces that wherever a row maps onto whole lane words: a unit-stride,
    // unmasked access with no start offset whose base is lane aligned. Any
    // other form keeps the per-request operand read, which is what the row
    // form generalizes.
    this->buffered_store = is_write && !do_stride && reg_indexed == -1 && !this->masked &&
        !this->single_element && this->vstart == 0;
    this->store_total_size = this->pending_size;
    this->store_read_size = 0;
    this->store_base_addr = this->pending_addr;
    this->store_row_cycle = -1;
    for (auto &words : this->store_words)
    {
        words.clear();
    }

    // Padding. Every lane of an ordinary access moves as many ids as lane 0,
    // and a lane with fewer words pays the difference in dummies that carry no
    // request and no data: without them a lane's write pointer would sit at a
    // different offset than lane 0's, and the single base id a port-zero burst
    // derives all its lanes' beats from would no longer describe it
    // (spatz_vlsu.sv, pad_init and pad_fire). Port-zero burst mode owes nothing
    // here: its own dummies keep the lanes level. Ineligible instructions
    // still need ordinary padding on a burst-enabled core.
    for (int p = 0; p < this->nb_ports; p++)
    {
        this->lane_share[p] = 0;
        this->lane_issued[p] = 0;
        this->padding_left[p] = 0;
    }
    // Port-zero burst mode: one request carries the whole window and the
    // adapter stripes its beats back over the lanes. The gate mirrors the
    // eligibility of use_port0_burst_req in spatz_vlsu.sv -- a unit-stride,
    // unindexed, unmasked load (a burst carries no per-element predicate), zero
    // vstart (a word's lane is its index mod the ports counted from rs1, and
    // the reply path derives the lane the same way), a transfer of at least
    // two memory words and no more than the whole buffer set of the lanes,
    // and a base aligned on the burst span so the window lands in one wide
    // access. On top of that gate, the adapter only takes a window that is a
    // whole number of its 4-byte beats and an element no wider than one, so
    // anything else stays on the ordinary path.
    this->burst_load = this->burst_enabled && !is_write && !do_stride && reg_indexed == -1 &&
        !this->masked && !this->single_element && this->vstart == 0 &&
        this->pending_size >= 2 * (iss_addr_t)this->vu.lane_width &&
        this->pending_size <= (iss_addr_t)this->nb_outstanding_reqs * this->vu.lane_width *
            this->nb_ports &&
        (this->pending_addr & (this->burst_align_bytes - 1)) == 0 &&
        this->elem_size <= VLSU_BURST_BEAT_SIZE &&
        (this->pending_size & (VLSU_BURST_BEAT_SIZE - 1)) == 0;

    if (!is_write && !do_stride && reg_indexed == -1 && !this->single_element &&
        !this->burst_enabled)
    {
        int words = (this->pending_size + this->vu.lane_width - 1) / this->vu.lane_width;
        int rows = (words + this->nb_ports - 1) / this->nb_ports;
        for (int p = 0; p < this->nb_ports; p++)
        {
            this->lane_share[p] = words > p ?
                (words - p + this->nb_ports - 1) / this->nb_ports : 0;
            this->padding_left[p] = rows - this->lane_share[p];
        }
    }

    // Burst mode suppresses ordinary padding only for an eligible port-zero
    // instruction, not for all instructions on a burst-enabled core. Ineligible
    // accesses must leave the lane write pointers aligned for the next burst.
    if (this->burst_enabled && !is_write && !this->burst_load)
    {
        int unit = (do_stride || reg_indexed != -1 || this->single_element) ?
            elem_size : this->vu.lane_width;
        for (iss_addr_t off = 0; off < this->pending_size; off += unit)
        {
            int lane = this->single_element ? (off / this->vu.lane_width) % this->nb_ports :
                (off / unit) % this->nb_ports;
            this->lane_share[lane]++;
        }
        int rows = *std::max_element(this->lane_share.begin(), this->lane_share.end());
        for (int lane = 0; lane < this->nb_ports; lane++)
            this->padding_left[lane] = rows - this->lane_share[lane];
    }

    auto &remaining = this->insns[this->insn_first_waiting].lane_remaining;
    remaining.assign(this->nb_ports, 0);
    // Ordinary requests have a static lane. Single-element unaligned accesses
    // keep all elements of a vector word on its lane.
    int unit = (do_stride || reg_indexed != -1 || this->single_element) ?
        elem_size : this->vu.lane_width;
    for (iss_addr_t off = 0; off < this->pending_size; off += unit)
    {
        int lane = this->single_element ? (off / this->vu.lane_width) % this->nb_ports :
            (off / unit) % this->nb_ports;
        remaining[lane] += std::min<iss_addr_t>(unit, this->pending_size - off);
    }

    // ON RTL, it takes some time to switch from one instruction to another, and more if it is from
    // load to store, probably due to latency to write to regfile.
    // Same-type transitions pace at 1 cycle (the +1 below); switches add
    // their calibrated turnaround on top.
    // Re-verified against the RTL (e64, LMUL=4): an alternating load/store
    // stream costs 13.7 cycles/insn and a load/load/store/store stream
    // 12.6, against 9.8 for pure loads and 14.8 for pure stores. Most of
    // the 7/3 is absorbed by the ongoing transfer, and what remains matches
    // those two streams to within 0.5 cycles; setting the penalties to zero
    // makes them 14% and 8% fast, so they are load-bearing as they stand.
    if (this->op_timestamp != -1)
    {
        this->op_timestamp += this->prev_is_write != is_write ? (is_write ? 7 : 3) : 0;
    }

    this->prev_is_write = is_write;
    this->started = false;
}

void VuLsu::handle_insn_load(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, false, insn->out_regs[0]);
}

void VuLsu::handle_insn_store(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, true, insn->in_regs[1]);
}

// A denied request's port got told the downstream is ready again. The io_v2
// contract requires the re-issue to happen synchronously inside this
// callback — deny/retry arbiters (log_ico_v2) only forward inline during the
// synchronous retry call.
void VuLsu::port_retry_muxed(vp::Block *__this, int id, vp::IoRetryChannel)
{
    VuLsu *_this = (VuLsu *)__this;

    vp::IoReq *req = _this->denied_reqs[id];
    if (req == nullptr)
    {
        // Spurious retry (e.g. broadcast "ready" from a slave which denied
        // someone else). Nothing is parked here, nothing to do.
        return;
    }

    _this->denied_reqs[id] = nullptr;

    if (_this->vu.observer)
    {
        _this->vu.observer->vu_mem_request(_this->vu.iss.clock.get_cycles(), id);
    }
    vp::IoReqStatus err = _this->ports[id].req(req);

    if (err == vp::IO_REQ_DENIED)
    {
        // Lost the election again; keep holding for the next retry.
        _this->denied_reqs[id] = req;
        return;
    }

    // The request has left the port's output spill for good.
    if (_this->request_spills[id].size() == 2)
    {
        _this->spill_block_cycle[id] = _this->vu.iss.clock.get_cycles();
    }
    if (!_this->request_spills[id].empty() &&
        _this->request_spills[id].front().request == req)
    {
        _this->request_spills[id].pop_front();
    }
    _this->port_issue_cycle[id] = _this->vu.iss.clock.get_cycles();
    if (req->get_is_write()) _this->last_store_issue_cycle = _this->port_issue_cycle[id];

    if (err == vp::IO_REQ_DONE)
    {
        _this->handle_done(req);
    }
    // GRANTED: the response callback will complete the burst.

    // The port is free again, resume issuing from the FSM.
    _this->fsm_event.enable();
}

// io_v2 response — fires when an async (GRANTED) request completes.
vp::IoRespAck VuLsu::port_resp_muxed(vp::Block *__this, vp::IoReq *req, int id)
{
    VuLsu *_this = (VuLsu *)__this;

    _this->burst_done(req, id);
    _this->fsm_event.enable();

    return vp::IO_RESP_ACCEPTED;
}

bool VuLsu::is_burst_request(vp::IoReq *req)
{
    size_t initiator = (size_t)req->initiator;
    return initiator >= (size_t)this->bursts.data() &&
        initiator < (size_t)(this->bursts.data() + this->bursts.size());
}

bool VuLsu::is_store_ctx(vp::IoReq *req)
{
    return req->get_is_write();
}

// A store acknowledgement. Its reorder buffer entry went back to the port when
// the request entered the output spill (spatz_vlsu.sv, store rob_pop), so the
// response reaches the instruction directly and nothing in a lane's buffer is
// waiting behind it: the head of the buffer is walked by a later, unrelated
// response, or by the FSM.
void VuLsu::store_done(vp::IoReq *req, VlsuRobEntry *ctx)
{
    VuLsuPendingInsn &slot = *ctx->slot;
    PendingInsn *pending_insn = slot.insn;
    iss_insn_t *insn = this->vu.iss.exec.get_insn(pending_insn->entry);

    this->trace.msg("Received store acknowledgement (req: %p, pending insn bursts: %d)\n",
        req, slot.nb_pending_bursts);

    int first_elem = ctx->vstart;
    int nb_elem = ctx->size / ctx->elem_size;
    int end_elem = first_elem + nb_elem;

    this->vu.insn_commit(pending_insn, ctx->size);

    int byte_start = (ctx->vstart - slot.base_vstart) * ctx->elem_size;
    this->commit_range(slot, byte_start, byte_start + ctx->size);
    pending_insn->nb_bytes_contig = slot.contig_bytes;

    this->vu.exec_insn_chunk(insn, pending_insn, first_elem, end_elem, nb_elem);

    slot.nb_pending_bursts--;

    // The acknowledgement has landed: drop it from the global count and
    // remember when, so the instruction waits the extra edge the RTL takes to
    // observe the count reach zero.
    this->nb_pending_stores--;
    this->last_store_response_cycle = this->vu.iss.clock.get_cycles();

    this->free_store_requests.push_back(req);
    ctx->req = nullptr;
    ctx->allocated = false;
}

void VuLsu::handle_done(vp::IoReq *req)
{
    // A burst is answered by the beats its adapter expands the window into,
    // never as a whole, and its request carries the window rather than a
    // reorder buffer entry. Failing here is the difference between a clear
    // error and reading that window as an entry.
    if (this->is_burst_request(req))
    {
        this->trace.fatal("Burst answered with a single response "
            "(addr: 0x%lx, size: 0x%lx); the downstream does not expand bursts\n",
            req->get_addr(), req->get_size());
        return;
    }

    if (req->get_resp_status() == vp::IO_RESP_INVALID)
    {
        this->trace.fatal("Invalid request (req: %p, addr: 0x%lx, size: 0x%lx, is_write: %d)\n",
            req, req->get_addr(), req->get_size(), req->get_is_write());
        return;
    }

    int64_t latency = req->get_full_latency();
    if (latency == 0)
    {
        this->burst_done(req);
    }
    else
    {
        // The request was served synchronously with a latency annotation;
        // use a priority queue to model the synchronous response delay.
        VlsuRobEntry *rob_entry = (VlsuRobEntry *)req->initiator;
        uint64_t response_timestamp = this->vu.iss.clock.get_cycles() + latency;
        this->delayed_bursts.push({req, response_timestamp});
        PendingInsn *pending_insn = rob_entry->slot->insn;
        pending_insn->timestamp = std::max<int64_t>(pending_insn->timestamp,
            (int64_t)response_timestamp);
    }
}

void VuLsu::burst_done(vp::IoReq *req, int resp_port)
{
    // The entry the response fills. A burst answers through its own context
    // and not through the entry its request went out with: the beats are
    // allocated by the adapter that expands the window, and the first of them
    // retires that entry long before the last one is back. The context is
    // carried in initiator, the same field an ordinary access uses for its
    // entry, and is_burst_request() tells the two apart without reading it.
    VlsuRobEntry *target;
    if (this->is_burst_request(req))
    {
        // The window's own request cannot come back here: handle_done() has
        // already rejected that, so what is left is a beat.
        target = this->burst_beat((VlsuBurst *)req->initiator, req, resp_port);
        if (target == nullptr)
        {
            return;
        }
    }
    else if (this->is_store_ctx(req))
    {
        // A store owns no buffer entry, so its acknowledgement terminates the
        // request on its own instead of through the per-port head walk.
        this->store_done(req, (VlsuRobEntry *)req->initiator);
        return;
    }
    else
    {
        auto *rob_entry = (VlsuRobEntry *)req->initiator;

        if (rob_entry == nullptr || rob_entry->port < 0 || rob_entry->port >= this->nb_ports ||
            rob_entry->rob_id < 0 || rob_entry->rob_id >= (int)this->rob[rob_entry->port].size())
        {
            this->trace.fatal("Invalid VLSU response context (req: %p, rob_entry: %p)\n",
                req, rob_entry);
        }

        target = rob_entry;
    }

    // We just received the response to one of the requests, set valid=True.
    // A beat has to do this as well, or nothing would ever leave the buffer:
    // the entry it filled is what the retire walk looks for. The walk itself
    // is the FSM's: an entry becomes drainable on the edge after its response,
    // so a response never commits in the cycle it arrives.
    target->valid = true;
    target->ready_cycle = this->vu.iss.clock.get_cycles() + 1;

    this->trace.msg("Received data response (req: %p)\n", req);
}

// Responses fill private ROB storage. A row leaves only when every lane
// that still owes bytes is ready (spatz_vlsu.sv, vrf_req_valid_d). It traverses
// the output spill and coalescing register (coalesce_proc) to update the VRF.
void VuLsu::commit_loads()
{
    int64_t cycle = this->vu.iss.clock.get_cycles();
    if (!this->load_writebacks.empty() &&
        this->load_writebacks.front().ready_cycle <= cycle && this->load_write_cycle != cycle &&
        this->vu.vrf_ready(this->load_writebacks.front().words.front().slot->insn))
    {
        auto writeback = std::move(this->load_writebacks.front());
        this->load_writebacks.pop_front();
        this->load_write_cycle = cycle;
        PendingInsn *pending = writeback.words.front().slot->insn;
        for (auto &word : writeback.words)
        {
            VuLsuPendingInsn &slot = *word.slot;
            for (int b = 0; b < word.size; b++)
                if (!word.masked || word.strb[b]) word.vrf_dest[b] = word.scratch[b];
            this->vu.insn_commit(pending, word.size);
            int start = (word.vstart - slot.base_vstart) * word.elem_size;
            this->commit_range(slot, start, start + word.size);
            pending->nb_bytes_contig = slot.contig_bytes;
            iss_insn_t *insn = this->vu.iss.exec.get_insn(pending->entry);
            int elems = word.size / word.elem_size;
            this->vu.exec_insn_chunk(insn, pending, word.vstart, word.vstart + elems, elems);
            slot.nb_pending_bursts--;
            if (word.req != nullptr) this->req_queues[0]->push_back(word.req);
        }
        this->vu.vrf_write(pending);
    }

    // Dummy ids never wait for a response. They do consume the lane's pop
    // edge, like the real reorder buffer.
    for (int port = 0; port < this->nb_ports; port++)
    {
        auto &head = this->rob[port][this->rob_first[port]];
        if (head.allocated && head.dummy && head.ready_cycle <= cycle &&
            this->rob_pop_cycle[port] != cycle)
        {
            if (head.slot != nullptr) head.slot->nb_pending_bursts--;
            head.allocated = false;
            this->rob_count[port]--;
            this->rob_first[port] = (this->rob_first[port] + 1) % this->rob[port].size();
            this->rob_pop_cycle[port] = cycle;
        }
    }
    if (this->load_writebacks.size() >= 3 || cycle < this->load_counter_ready_cycle)
        return;

    for (int n = 0; n < this->nb_pending_insn.get(); n++)
    {
        auto &slot = this->insns[(this->insn_first + n) % VuLsu::queue_size];
        if (slot.lane_remaining.empty()) return; // Not started yet.
        if (slot.is_store) return; // Commit metadata never passes a store.
        bool needed = false;
        for (int port = 0; port < this->nb_ports; port++)
        {
            if (slot.lane_remaining[port] == 0) continue;
            needed = true;
            auto &head = this->rob[port][this->rob_first[port]];
            if (!head.allocated || !head.valid || head.dummy || head.slot != &slot ||
                head.ready_cycle > cycle || this->rob_pop_cycle[port] == cycle)
                return;
        }
        if (!needed) continue;
        LoadWriteback writeback{cycle + 2, {}};
        bool finished = true;
        for (int port = 0; port < this->nb_ports; port++)
        {
            if (slot.lane_remaining[port] == 0) continue;
            auto &head = this->rob[port][this->rob_first[port]];
            slot.lane_remaining[port] -= head.size;
            finished &= slot.lane_remaining[port] == 0;
            writeback.words.push_back(head);
            head.allocated = false;
            this->rob_count[port]--;
            this->rob_first[port] = (this->rob_first[port] + 1) % this->rob[port].size();
            this->rob_pop_cycle[port] = cycle;
        }
        this->load_writebacks.push_back(std::move(writeback));
        if (finished) this->load_counter_ready_cycle = cycle + 2;
        return; // One row per cycle across all instructions.
    }
}

// Record a committed [start, end) byte range and advance the contiguous
// frontier of a load. Bursts of one instruction retire out of order across
// the ports; done_ranges accumulates the committed ranges (merged, sorted,
// relative to the instruction's first element) and contig_bytes only moves
// over the in-order prefix, so a chained consumer never trails into an
// element whose response is still in flight.
void VuLsu::commit_range(VuLsuPendingInsn &slot, int start, int end)
{
    auto &ranges = slot.done_ranges;

    size_t i = 0;
    while (i < ranges.size() && ranges[i].end < start)
    {
        i++;
    }
    while (i < ranges.size() && ranges[i].start <= end)
    {
        start = std::min(start, ranges[i].start);
        end = std::max(end, ranges[i].end);
        ranges.erase(ranges.begin() + i);
    }
    ranges.insert(ranges.begin() + i, {start, end});

    while (!ranges.empty() && ranges[0].start <= slot.contig_bytes)
    {
        slot.contig_bytes = std::max(slot.contig_bytes, ranges[0].end);
        ranges.erase(ranges.begin());
    }
}

// Room left in one lane's store buffer, counting both the words the row
// capture has read out of the register file and not yet handed over and the
// ids already in the reorder buffer. spatz_vlsu.sv gates vrf_re_o[0] on
// every lane's rob_full. The store rob_pop releases an id on a port handshake,
// so a word waiting for its port occupies the buffer just like an issued one.
int VuLsu::store_room(int port) const
{
    return (int)this->rob[port].size() - this->rob_count[port] -
        (int)this->store_words[port].size();
}

// Read the next row of the on-going buffered store out of the register file
// and put one word into every lane's queue. On RTL one registered access fills
// all of them at once (spatz_vlsu.sv: a single vrf_re_o[0], gated on
// !(|rob_full) and |commit_operation_valid, and never on a memory port being
// ready), after which each lane pops its own word whenever its own port can
// take it. The words become eligible on the next edge, like the registered
// read they model.
void VuLsu::read_store_row(VuLsuPendingInsn &slot)
{
    int64_t cycle = this->vu.iss.clock.get_cycles();
    if (this->store_read_size >= this->store_total_size || this->store_row_cycle == cycle)
    {
        return;
    }

    // A row spans every lane, so it needs room in all of them at once: what
    // stops the VRF reader is a lane's buffer filling up, not its port.
    for (int p = 0; p < this->nb_ports; ++p)
    {
        if (this->store_room(p) <= 0)
        {
            return;
        }
    }

    iss_addr_t end = std::min<iss_addr_t>(this->store_read_size +
        (iss_addr_t)this->nb_ports * this->vu.lane_width, this->store_total_size);

    // The whole row must be readable, and this is the only readiness test a
    // buffered store pays: the per-request one of the ordinary path is skipped
    // for these, since the row already covered the same dependency.
    if (!this->vu.insn_ready(slot.insn, (int)end))
    {
        return;
    }

    for (int p = 0; p < this->nb_ports; ++p)
    {
        iss_addr_t offset = this->store_read_size + (iss_addr_t)p * this->vu.lane_width;
        if (offset >= this->store_total_size)
        {
            // Past the end of the store, so this lane owes nothing and takes no
            // id. RTL pushes and pops one in the same handshake here, which
            // leaves its ring exactly where it was.
            continue;
        }

        StoreWord word;
        word.offset = offset;
        word.ready_cycle = cycle + 1;
        int size = (int)std::min<iss_addr_t>(this->vu.lane_width, this->store_total_size - offset);
        const uint8_t *src = this->pending_velem_base + offset;
        word.data.assign(src, src + size);
        // No buffer id: a store allocates no reorder buffer entry, it occupies
        // its lane's room until the word is handed to the port and no longer.
        this->store_words[p].push_back(std::move(word));
    }

    this->store_read_size += (iss_addr_t)this->nb_ports * this->vu.lane_width;
    this->store_row_cycle = cycle;
}

// Free the padding dummies sitting at the head of a lane's buffer. They carry
// no request and no response, so nothing but this can move the head past one,
// and leaving it there would stop the retire walk from reaching the entries
// behind it. spatz_vlsu.sv's rob_pop discards dummy heads, and
// reorder_buffer.sv sets valid_d for id_dummy_i when allocating a dummy.
// Reserve the ids an ordinary load owes its short lanes. spatz_vlsu.sv's
// pad_fire allocates one per lane per cycle, gated on the lane having no request
// of its own left and on its shortfall, and on TWO free ids -- one more than a
// real request asks for, because the padding only has to keep the buffers
// level and must never claim the last slot it would take to hold one
// (reorder_buffer.sv, full_o and id_valid_o).
void VuLsu::pad_lanes()
{
    // Padding belongs to a live load, so a stale shortfall left by a finished
    // operation never claims ids the next one needs.
    if (this->pending_is_write)
    {
        return;
    }
    for (int p = 0; p < this->nb_ports; ++p)
    {
        if (this->padding_left[p] == 0 || this->lane_issued[p] < this->lane_share[p] ||
            this->rob_available[p] < 2)
        {
            continue;
        }

        int id = this->rob_next[p];
        this->rob_next[p] = (id + 1) % this->rob[p].size();

        VlsuRobEntry &entry = this->rob[p][id];
        entry = VlsuRobEntry();
        entry.port = p;
        entry.rob_id = id;
        entry.allocated = true;
        // No request, no beat and no data: the dummy moves the write pointer
        // and nothing else. Its slot stays null, which is what tells it from
        // the dummies a burst reserves.
        entry.dummy = true;
        entry.valid = true;
        entry.ready_cycle = this->vu.iss.clock.get_cycles() + 1;
        // Not counted in the instruction's pending bursts: the RTL finishes an
        // operation on mem_counter_max, which the padding is not part of, so a
        // dummy must never hold it back.
        this->rob_count[p]++;
        this->rob_available[p]--;
        this->padding_left[p]--;
    }
}

// The burst allocator is registered: decide, reserve, then send. Full
// windows reserve every lane atomically; tails and a started partial allocation
// walk one id per lane per cycle (spatz_vlsu.sv, gen_rob_req_block and
// proc_burst_alloc).
bool VuLsu::issue_burst(VuLsuPendingInsn &slot)
{
    if (this->allocating_burst == nullptr)
    {
        if (this->pending_size < 2 * VLSU_BURST_BEAT_SIZE ||
            (this->pending_addr & (this->burst_align_bytes - 1)) != 0)
            return this->issue_burst_tail(slot);
        if (this->req_queues[0]->empty()) return false;

        VlsuBurst *burst = nullptr;
        for (auto &entry : this->bursts)
            if (!entry.allocated) { burst = &entry; break; }
        if (burst == nullptr) return false;
        burst->allocated = true;
        burst->req = (vp::IoReq *)this->req_queues[0]->pop();
        burst->slot = &slot;
        burst->base_velem = this->pending_velem;
        burst->base_addr = this->pending_addr;
        burst->elem_size = this->elem_size;
        burst->words = std::min<int64_t>(this->pending_size / VLSU_BURST_BEAT_SIZE,
            this->max_burst_words);
        burst->returned = 0;
        burst->base_id = this->rob_next[0];
        for (int p = 0; p < this->nb_ports; p++)
        {
            vp_assert_always(this->rob_next[p] == burst->base_id, &this->trace,
                "Burst starts with misaligned lane ids\n");
            burst->lane_first[p] = this->rob_next[p];
            burst->lane_share[p] = burst->words > p ?
                (burst->words - p + this->nb_ports - 1) / this->nb_ports : 0;
            burst->reserved_rows[p] = 0;
        }
        this->allocating_burst = burst;
        this->trace.msg(vp::Trace::LEVEL_TRACE,
            "Burst decide (id: %d, words: %d, base_id: %d)\n",
            slot.insn->id, burst->words, burst->base_id);
        return false; // The allocation decision is registered.
    }

    VlsuBurst *burst = this->allocating_burst;
    int rows = (burst->words + this->nb_ports - 1) / this->nb_ports;
    bool reserved = true;
    bool block = rows > 1 && burst->words == this->max_burst_words;
    for (int p = 0; p < this->nb_ports; p++)
    {
        reserved &= burst->reserved_rows[p] == rows;
        block &= burst->reserved_rows[p] == 0 && this->rob_available[p] >= rows;
    }
    if (!reserved)
    {
        for (int p = 0; p < this->nb_ports; p++)
        {
            int before = burst->reserved_rows[p];
            int count = block ? rows : 1;
            while (count-- > 0 && burst->reserved_rows[p] < rows && this->rob_available[p] > 0)
            {
                int j = burst->reserved_rows[p]++;
                int id = this->rob_next[p];
                this->rob_next[p] = (id + 1) % this->rob[p].size();
                this->rob_count[p]++;
                this->rob_available[p]--;
                VlsuRobEntry &entry = this->rob[p][id];
                entry = VlsuRobEntry();
                entry.port = p;
                entry.rob_id = id;
                entry.allocated = true;
                entry.dummy = j >= burst->lane_share[p];
                entry.valid = entry.dummy;
                entry.ready_cycle = this->vu.iss.clock.get_cycles() + 1;
                entry.slot = &slot;
                entry.vreg = this->pending_vreg;
                entry.elem_size = this->elem_size;
                entry.size = entry.dummy ? 0 : VLSU_BURST_BEAT_SIZE;
                int offset = (p + j * this->nb_ports) * VLSU_BURST_BEAT_SIZE;
                entry.vrf_dest = entry.dummy ? nullptr : burst->base_velem + offset;
                entry.vstart = this->vstart + offset / this->elem_size;
                slot.nb_pending_bursts++;
            }
            if (burst->reserved_rows[p] != before)
                this->trace.msg(vp::Trace::LEVEL_TRACE,
                    "Burst reserve (id: %d, port: %d, count: %d, block: %d)\n",
                    slot.insn->id, p, burst->reserved_rows[p] - before, block);
        }
        return false; // Reserved counts become visible on the next edge.
    }
    if (this->request_spills[0].size() >= 2 ||
        this->spill_block_cycle[0] == this->vu.iss.clock.get_cycles()) return false;

    vp::IoReq *req = burst->req;
    int size = burst->words * VLSU_BURST_BEAT_SIZE;
    req->prepare();
    req->initiator = burst;
    req->set_addr(burst->base_addr);
    req->set_is_write(false);
    req->set_size(size);
    req->set_data(nullptr); // Beats land in private ROB storage.
    req->burst_id = burst->base_id;
    this->trace.msg(vp::Trace::LEVEL_TRACE,
        "Sending burst (id: %d, addr: 0x%lx, size: %d, words: %d, rows: %d, base_id: %d)\n",
        slot.insn->id, burst->base_addr, size, burst->words, rows, burst->base_id);
    uint64_t trace_size = size;
    this->event_addr[0].event((uint8_t *)&burst->base_addr);
    this->event_size[0].event((uint8_t *)&trace_size);
    this->event_is_write[0].event((uint8_t *)&this->pending_is_write);
    this->request_spills[0].push_back({req, this->vu.iss.clock.get_cycles() + 1});
    this->allocating_burst = nullptr;
    this->finish_burst_issue(slot, size);
    return true;
}

// A single-word remainder has no decide/reserve delay, but consumes an id
// on every lane: lane 0 owns the real word and the other lanes take dummies.
bool VuLsu::issue_burst_tail(VuLsuPendingInsn &slot)
{
    if (this->req_queues[0]->empty() || this->request_spills[0].size() >= 2 ||
        this->spill_block_cycle[0] == this->vu.iss.clock.get_cycles()) return false;
    for (int p = 0; p < this->nb_ports; p++)
        if (this->rob_available[p] == 0) return false;
    vp::IoReq *req = (vp::IoReq *)this->req_queues[0]->pop();
    int size = std::min<iss_addr_t>(VLSU_BURST_BEAT_SIZE, this->pending_size);
    for (int p = 0; p < this->nb_ports; p++)
    {
        int id = this->rob_next[p];
        this->rob_next[p] = (id + 1) % this->rob[p].size();
        this->rob_count[p]++;
        this->rob_available[p]--;
        auto &entry = this->rob[p][id];
        entry = VlsuRobEntry();
        entry.port = p;
        entry.rob_id = id;
        entry.allocated = true;
        entry.dummy = p != 0;
        entry.valid = entry.dummy;
        entry.ready_cycle = this->vu.iss.clock.get_cycles() + 1;
        entry.slot = &slot;
        entry.elem_size = this->elem_size;
        entry.vstart = this->vstart;
        entry.vreg = this->pending_vreg;
        slot.nb_pending_bursts++;
        if (p == 0)
        {
            entry.req = req;
            entry.size = size;
            entry.vrf_dest = this->pending_velem;
            req->prepare();
            req->initiator = &entry;
            req->burst_id = id;
            req->set_addr(this->pending_addr);
            req->set_size(size);
            req->set_is_write(false);
            req->set_data(entry.scratch);
        }
    }
    this->request_spills[0].push_back({req, this->vu.iss.clock.get_cycles() + 1});
    this->finish_burst_issue(slot, size);
    return true;
}

void VuLsu::finish_burst_issue(VuLsuPendingInsn &slot, int size)
{
    this->burst_bytes += size;
    this->pending_addr += size;
    this->pending_size -= size;
    this->pending_velem += size;
    this->vstart += size / this->elem_size;
    if (this->pending_size == 0)
    {
        this->op_timestamp = this->vu.iss.clock.get_cycles() + 1;
        slot.insn->timestamp++;
        slot.done = true;
        this->request_release_cycle = this->vu.iss.clock.get_cycles() + 2;
    }
}

// One beat of a port-zero burst. The adapter returns beat k on lane
// k % nb_ports and stamps it with the id the request carried plus the lane's
// beat index, which is at once the index of its entry in that lane's window
// and its offset in the window (spatz_wide_burst_adapter.sv: "the entry index
// within this lane's ROB is simply the lane's beat count"). Its data lands at
// the word's place in the register file, so the entries retire through the
// ordinary commit path, one per lane entry, and the instruction's chaining
// frontier is fed by the beats that have already landed.
VuLsu::VlsuRobEntry *VuLsu::burst_beat(VlsuBurst *burst, vp::IoReq *req, int lane)
{
    if (burst == nullptr || !burst->allocated)
    {
        this->trace.fatal("Invalid VLSU burst response context (req: %p)\n", req);
        return nullptr;
    }

    if (lane < 0 || lane >= this->nb_ports)
    {
        this->trace.fatal("Invalid VLSU burst response port (port: %d)\n", lane);
        return nullptr;
    }

    // The id wraps within the buffer depth, so this recovers the beat index
    // exactly wherever the window started in the ring.
    int depth = (int)this->rob[lane].size();
    int index = (int)((req->burst_id - burst->base_id) % depth);
    if (index < 0)
    {
        index += depth;
    }
    int k = lane + index * this->nb_ports;

    if (index >= burst->lane_share[lane] || k >= burst->words ||
        req->get_addr() != burst->base_addr + (iss_addr_t)k * VLSU_BURST_BEAT_SIZE)
    {
        this->trace.fatal("Invalid VLSU burst response beat (addr: 0x%lx, burst: 0x%lx, "
            "id: %ld, lane: %d, word: %d, share: %d)\n", req->get_addr(), burst->base_addr,
            (long)req->burst_id, lane, k, burst->lane_share[lane]);
        return nullptr;
    }

    VlsuRobEntry &target = this->rob[lane][(burst->lane_first[lane] + index) % depth];
    vp_assert_always(target.allocated && !target.valid && target.slot == burst->slot,
        &this->trace, "Stale or duplicate VLSU burst response\n");
    memcpy(target.scratch, req->get_data(), VLSU_BURST_BEAT_SIZE);

    burst->returned++;
    if (burst->returned == burst->words)
    {
        // The window is complete: its request goes back to port 0's queue and
        // the slot can take another burst.
        vp::IoReq *parent = burst->req;
        burst->allocated = false;
        burst->req = nullptr;
        parent->burst_id = -1;
        this->req_queues[0]->push_back(parent);

    }

    // The adapter allocated the beat, so releasing it is ours to do.
    req->free();
    return &this->rob[lane][(burst->lane_first[lane] + index) % depth];
}

void VuLsu::fsm_handler(vp::Block *__this, vp::ClockEvent *event)
{
    VuLsu *_this = (VuLsu *)__this;

    // RTL ready/full uses status_cnt_q. A slot popped below becomes an issue
    // credit on the next edge, not later in this same FSM invocation.
    for (int p = 0; p < _this->nb_ports; p++)
        _this->rob_available[p] = (int)_this->rob[p].size() - _this->rob_count[p];

    // Check if any synchronous delayed burst needs to be terminated
    while (!_this->delayed_bursts.empty() &&
            _this->delayed_bursts.top().timestamp <= (uint64_t)_this->vu.iss.clock.get_cycles())
    {
        vp::IoReq *req = _this->delayed_bursts.top().req;
        _this->delayed_bursts.pop();
        _this->burst_done(req);
    }

    // Responses only mark their entries; the buffers drain here, one row per
    // port into the register file.
    _this->commit_loads();

    _this->pad_lanes();

    // A request built on a previous edge reaches its port now, one per port.
    _this->drain_spills();

    // In case nothing is on-going, disable the FSM. A request still in a spill
    // keeps it running: it has left its instruction but not yet its unit, and
    // nothing else would hand it over.
    bool spills_empty = true;
    for (int p = 0; p < _this->nb_ports; ++p)
    {
        spills_empty &= _this->request_spills[p].empty();
    }

    bool buffers_empty = true;
    for (int p = 0; p < _this->nb_ports; p++)
        buffers_empty &= _this->rob_count[p] == 0 && _this->padding_left[p] == 0;
    if (_this->nb_pending_insn.get() == 0 && spills_empty && buffers_empty)
    {
        uint8_t zero = 0;
        _this->event_queue.event_highz();
        _this->event_pc.event_highz();
        _this->event_active.event(&zero);
        for (int i=0; i<_this->nb_ports; i++)
        {
            _this->event_addr[i].event_highz();
            _this->event_size[i].event_highz();
            _this->event_is_write[i].event(&zero);
        }
        _this->event_label.dump_highz();

        _this->fsm_event.disable();
    }

    // Check if the first waiting instruction can be started:
    // - if the current on-going instruction finished issuing all requests i.e. _this->pending_size == 0;
    // - if the first waiting instruction is past its enqueue cycle,
    // - and is ready dependency-wise.
    if (_this->nb_waiting_insn > 0 && _this->request_released())
    {
        VuLsuPendingInsn &slot = _this->insns[_this->insn_first_waiting];
        PendingInsn *pending_insn = slot.insn;
        iss_insn_t *insn = _this->vu.iss.exec.get_insn(pending_insn->entry);

        void *next_handler = insn->decoder_item->u.insn.block_handler;
        bool next_is_load = next_handler == (void *)&VuLsu::handle_insn_load ||
            next_handler == (void *)&VuLsu::handle_insn_load_strided ||
            next_handler == (void *)&VuLsu::handle_insn_load_indexed;
        // The RTL phase is selected by commit_insn_q, not the request queue.
        // A store, and a load following stores, must wait to reach that head.
        bool phase_ready = (next_is_load && !_this->prev_is_write) ||
            _this->insn_first_waiting == _this->insn_first;
        if (phase_ready && pending_insn->timestamp <= _this->vu.iss.clock.get_cycles() &&
            _this->vu.insn_ready(pending_insn))
        {
            // Instruction leaves the waiting queue and its memory op is set up:
            // real execution starts now. The stamp feeds the per-label
            // duration statistics and the observers' view of a dispatched
            // instruction; it has no effect on timing.
            if (pending_insn->exec_start_cycle < 0)
            {
                pending_insn->exec_start_cycle = _this->vu.iss.clock.get_cycles();
            }

            // If so, it becomes the on-going instruction and gets armed with the allowed start of
            // its request issuing phase according to its instruction latency.
            // Only the active on-going instruction may consume instruction latency.
            // A load following a load streams in the RTL: its dispatch
            // (NrParallelInstructions slots) happened while the previous one
            // was still issuing requests, so the cycles already spent waiting
            // in the queue (beyond the enqueue guard) count against the
            // dispatch latency. request_released() already enforces the
            // registered counter/operation handoff, and the request spill
            // enforces its output edge; no additional fixed handover cycle
            // is needed here. Measured on the
            // RTL (e64, LMUL=4, 256 B per access = 8 cycles of data): a load
            // stream costs 9.3-9.8 cycles/insn, i.e. ~1 cycle of
            // per-instruction overhead, flat in LMUL (m8: 16.5 vs 16 of
            // data) and in core count (1 core: 8.6 vs 2 cores: 9.0).
            // Other transitions (stores, load/store switches) keep the full
            // calibrated pacing.
            int64_t lat = insn->latency;
            void *handler = insn->decoder_item->u.insn.block_handler;
            bool is_load = handler == (void *)&VuLsu::handle_insn_load ||
                handler == (void *)&VuLsu::handle_insn_load_strided ||
                handler == (void *)&VuLsu::handle_insn_load_indexed;
            if (_this->op_timestamp != -1 && !_this->prev_is_write && is_load)
            {
                int64_t elapsed = _this->vu.iss.clock.get_cycles() - slot.enqueue_cycle - 1;
                lat = lat - elapsed;
                if (lat < 0)
                {
                    lat = 0;
                }
            }
            // Stores pay one extra dispatch cycle to read their data out of
            // the VRF before the requests can go out. Like the indexed
            // startup, it only shows in back-to-back store streams;
            // interleaved with other work it is hidden.
            if (!is_load && _this->prev_is_write)
            {
                lat += 1;
            }
            // Indexed accesses first fetch the index vector from the VRF
            // before the address generation can start. This only shows in
            // back-to-back indexed streams, where the index fetches compete
            // for the VRF port; interleaved with other work it is hidden.
            // RTL delta over a unit-stride load stream: 12.9 - 9.8 = 3.1
            // cycles (e64, LMUL=4).
            bool is_indexed = handler == (void *)&VuLsu::handle_insn_load_indexed ||
                handler == (void *)&VuLsu::handle_insn_store_indexed;
            if (is_indexed && _this->prev_is_indexed)
            {
                lat += 3;
            }
            _this->prev_is_indexed = is_indexed;
            pending_insn->timestamp = _this->vu.iss.clock.get_cycles() + lat;
            ((void (*)(VuLsu *, iss_insn_t *))insn->decoder_item->u.insn.block_handler)(_this, insn);
            // Buffered stores explicitly model the registered VRF read and
            // request spill. Keep only the commit-metadata startup edge here
            // (spatz_vlsu.sv, commit_insn_push and control_proc). The generic
            // store latency and consecutive-store increment would double count.
            if (_this->buffered_store)
            {
                pending_insn->timestamp = _this->vu.iss.clock.get_cycles() + 1;
            }
            _this->insn_ongoing = _this->insn_first_waiting;
            _this->insn_first_waiting = (_this->insn_first_waiting + 1) % VuLsu::queue_size;
            _this->nb_waiting_insn--;
            }
    }

    if (_this->pending_size && _this->op_timestamp <= _this->vu.iss.clock.get_cycles())
    {
        VuLsuPendingInsn &slot = _this->insns[_this->insn_ongoing];
        PendingInsn *pending_insn = slot.insn;

        // If the on-going instruction is ready and its instruction latency has elapsed,
        // try to send requests to available ports. A store is not checked here: its
        // frontier only advances on responses, which trail the issue stream by the
        // memory round-trip, so it is checked per request below instead.
        if (pending_insn->timestamp <= _this->vu.iss.clock.get_cycles() &&
            (_this->pending_is_write || _this->vu.insn_ready(pending_insn)))
        {
            iss_insn_t *insn = _this->vu.iss.exec.get_insn(pending_insn->entry);

            if (!_this->started)
            {
                _this->started = true;
                _this->event_label.dump(insn->desc->label);
                _this->event_pc.event((uint8_t *)&insn->addr);
            }

            // The store VRF reader runs ahead of the ports: one read fills
            // every lane's buffer, and the lanes then issue from it at their
            // own pace (spatz_vlsu.sv, vrf_re_o[0]).
            if (_this->buffered_store)
            {
                _this->read_store_row(slot);
            }

            for (size_t i=0; i<_this->ports.size(); i++)
            {
                if (_this->pending_size == 0) break;

                // A port-zero burst carries up to max_burst_words of the access
                // in one request, and in that mode no other port issues
                // (spatz_vlsu.sv mem_port_active). A remainder too short to be
                // worth a wide access goes back to the ordinary path for the
                // rest of the access, like the RTL, whose burst test demands
                // more than one word.
                if (_this->burst_load && i == 0)
                {
                    _this->issue_burst(slot);
                    break;
                }

                // Skip a port with a parked denied request — contrary to the
                // v1 model a denied burst only stalls its own port. Also skip
                // it when too many requests are outstanding, and when its
                // output spill cannot take another request.
                //
                // Only a load waits for a free buffer entry: it takes an id on
                // its own handshake and the port's reorder buffer is what
                // bounds how many are in flight (spatz_vlsu.sv, rob_full and
                // rob_req_id). A store allocates no entry there -- its own is released the
                // cycle the request enters the output spill -- so what bounds
                // it is the request pool, not the buffer depth.
                if ((!_this->pending_is_write && _this->req_queues[0]->empty()) ||
                    (!_this->pending_is_write && _this->rob_available[i] == 0) ||
                    _this->request_spills[i].size() >= 2 ||
                    _this->spill_block_cycle[i] == _this->vu.iss.clock.get_cycles())
                {
                    continue;
                }

                uint64_t size;
                uint8_t *velem;

                // Request k of the transfer belongs to port k % nb_ports, for
                // good (spatz_vlsu.sv, gen_mem_req_addr). A blocked port
                // keeps its own words -- it does not let the ports the loop
                // reaches later take them -- so what it carries is its index
                // in the transfer, not its position in the issue order.
                if (!_this->buffered_store && !_this->single_element)
                {
                    iss_addr_t req_idx = _this->burst_bytes / _this->vu.lane_width +
                        (iss_addr_t)_this->lane_issued[i] * _this->nb_ports + i;
                    if (req_idx >= _this->xfer_nreq)
                    {
                        continue;
                    }

                    if (_this->strided || _this->reg_indexed != -1)
                    {
                        _this->pending_velem = _this->xfer_velem + req_idx * _this->elem_size;
                        _this->pending_addr = _this->xfer_addr +
                            (_this->strided ? req_idx * _this->stride : 0);
                        _this->vstart = _this->xfer_vstart + (int)req_idx;
                        _this->pending_elem = _this->xfer_vstart + (int)req_idx;
                    }
                    else
                    {
                        iss_addr_t off = req_idx * (iss_addr_t)_this->vu.lane_width;
                        _this->pending_velem = _this->xfer_velem + off;
                        _this->pending_addr = _this->xfer_addr + off;
                        _this->vstart = _this->xfer_vstart + (int)(off / _this->elem_size);
                        _this->req_size = std::min((iss_addr_t)_this->vu.lane_width,
                            _this->xfer_size - off);
                    }
                }

                // In single-element mode, get the next element owned by
                // this port, and skip the port once it went through all
                // its elements
                int se_elem = -1;

                // Where a buffered store's request reads its data and goes. A
                // buffered store has none of the single-element, strided or
                // indexed shaping below: its word was already read out of the
                // register file by the row capture, so it carries its own
                // offset and its own copy.
                iss_addr_t word_addr = 0;
                int word_vstart = 0;

                if (_this->buffered_store)
                {
                    auto &words = _this->store_words[i];
                    // Nothing to send yet: either the row covering this lane's
                    // word has not been captured, or its registered read has
                    // not come back.
                    if (words.empty() ||
                        words.front().ready_cycle > _this->vu.iss.clock.get_cycles())
                    {
                        continue;
                    }
                    velem = words.front().data.data();
                    size = words.front().data.size();
                    // The word's offset is its place in the address stream, so
                    // lanes that drifted apart still address the bytes they own
                    // instead of whatever the shared pointer happens to point at.
                    word_addr = _this->store_base_addr + words.front().offset;
                    word_vstart = (int)(words.front().offset / _this->elem_size);
                }
                else
                {
                    if (_this->single_element)
                    {
                        int elems_per_word = _this->vu.lane_width / _this->elem_size;
                        int count = _this->se_port_count[i];
                        se_elem = (count / elems_per_word) * elems_per_word * _this->nb_ports +
                            i * elems_per_word + (count % elems_per_word);
                        if (se_elem >= _this->se_nb_elems)
                        {
                            continue;
                        }
                    }

                    if (_this->strided || _this->reg_indexed != -1 || _this->single_element)
                    {
                        size = _this->elem_size;
                    }
                    else
                    {
                        // Its own place in the transfer, not what is left of a
                        // cursor the other ports have also been consuming.
                        size = _this->req_size;
                    }

                    velem = _this->single_element ?
                        _this->se_base_velem + se_elem * _this->elem_size : _this->pending_velem;

                    // A store reads the register file when its request is built, so gate it on
                    // the elements that request reads. Several requests go out per cycle and the
                    // per-cycle frontier only moves on responses, so the issue stream would
                    // otherwise run ahead of its producer and copy elements not yet written.
                    // A buffered store has no such gate: the row capture already paid it once,
                    // for the whole row, and testing the elements again here would charge the
                    // same dependency twice.
                    if (_this->pending_is_write && !_this->vu.insn_ready(pending_insn,
                            (int)(velem - _this->pending_velem_base + size)))
                    {
                        continue;
                    }
                }

                _this->trace.msg(vp::Trace::LEVEL_TRACE,
                    "Sending request (id: %d, port: %zd, addr: 0x%lx, size: 0x%lx, pending_size: 0x%lx, is_write: %d)\n",
                    pending_insn->id, i, _this->pending_addr, size, _this->pending_size, _this->pending_is_write);

                _this->event_addr[i].event((uint8_t *)&_this->pending_addr);
                _this->event_size[i].event((uint8_t *)&size);
                _this->event_is_write[i].event((uint8_t *)&_this->pending_is_write);

                vp::IoReq *req;
                if (_this->pending_is_write)
                {
                    if (_this->free_store_requests.empty())
                    {
                        _this->store_requests.emplace_back();
                        _this->store_ctxs.emplace_back();
                        req = &_this->store_requests.back();
                        req->initiator = &_this->store_ctxs.back();
                    }
                    else
                    {
                        req = _this->free_store_requests.back();
                        _this->free_store_requests.pop_back();
                    }
                }
                else
                {
                    req = (vp::IoReq *)_this->req_queues[0]->pop();
                }

                // io_v2 reset of per-send fields (latency/duration). Status starts OK; the
                // slave will downgrade it to IO_RESP_INVALID on error.
                req->prepare();
                req->set_resp_status(vp::IO_RESP_OK);

                iss_reg_t addr = _this->buffered_store ? word_addr : _this->pending_addr;

                if (_this->single_element)
                {
                    addr = _this->se_base_addr + se_elem * _this->elem_size;
                }

                if (_this->reg_indexed != -1)
                {
                    uint64_t offset = velem_get_value(&_this->vu.iss, _this->reg_indexed, _this->pending_elem,
                        _this->inst_elem_size, _this->vu.iss.vector.lmul);
                    addr += offset;
                }

                // One more of this lane's own words has gone out, which is
                // what the padding below waits for (the RTL reads the same
                // counter off mem_operation_valid).
                _this->lane_issued[i]++;

                // Only a load takes an id from its port's buffer. A store keeps
                // its state in the context its own request carries instead, so
                // neither the write pointer nor the occupancy moves and the
                // entry is free for the next load the cycle this store hands
                // its word over (spatz_vlsu.sv, store rob_pop on
                // the output spill handshake).
                VlsuRobEntry *ctx = nullptr;
                int rob_id = -1;
                if (_this->pending_is_write)
                {
                    ctx = (VlsuRobEntry *)req->initiator;
                }
                else
                {
                    rob_id = _this->rob_next[i];
                    _this->rob_next[i] = (rob_id + 1) % _this->rob[i].size();
                    _this->rob_count[i]++;
                    _this->rob_available[i]--;
                }

                VlsuRobEntry &rob_entry = ctx != nullptr ? *ctx : _this->rob[i][rob_id];
                rob_entry.port = i;
                rob_entry.rob_id = rob_id;
                rob_entry.allocated = true;
                rob_entry.valid = false;
                // The slot may have been reserved by a burst before, and the
                // retire walk would take it for an id without a beat.
                rob_entry.dummy = false;
                rob_entry.req = req;
                rob_entry.slot = &slot;
                rob_entry.vreg = _this->pending_vreg;
                rob_entry.vrf_dest = nullptr;
                rob_entry.vstart = _this->buffered_store ? word_vstart :
                    (_this->single_element ? _this->se_base_vstart + se_elem : _this->vstart);
                rob_entry.elem_size = _this->elem_size;
                rob_entry.size = size;

                // io_v2 has no argument stack; the back-link to the ROB entry
                // travels in the initiator field.
                req->initiator = (void *)&rob_entry;

                req->set_addr(addr);
                req->set_is_write(_this->pending_is_write);
                req->set_size(size);

                slot.nb_pending_bursts++;
                // The RTL counts every store that has been issued but not yet
                // acknowledged, across all instructions, and a store
                // instruction may only retire once that count has drained.
                if (_this->pending_is_write)
                {
                    _this->nb_pending_stores++;
                }
                _this->vstart += size / _this->elem_size;

                rob_entry.masked = _this->masked;

                // An io_v2 request is only applied once it reaches the target, by
                // which time a younger instruction may have overwritten the register,
                // so a store carries its own copy of the elements instead of a pointer
                // into the VRF. The per-entry scratch buffer owns them until the entry
                // retires. Loads also land in private storage, and only the
                // clocked writeback stage updates the VRF.
                uint8_t *data = velem;
                if (_this->pending_is_write)
                {
                    memcpy(rob_entry.scratch, velem, size);
                    data = rob_entry.scratch;
                }

                if (!_this->masked)
                {
                    if (!_this->pending_is_write)
                    {
                        rob_entry.vrf_dest = velem;
                        data = rob_entry.scratch;
                    }
                    req->set_data(data);
                }
                else
                {
                    // Expand v0 into a per-byte enable covering the elements
                    // this request carries. A store hands it to the target as
                    // the request's strobe; a load lands in the entry's
                    // scratch buffer and only the enabled bytes are merged
                    // into the register file when the entry retires, so the
                    // inactive elements keep their value (mask-undisturbed).
                    int nb_elem = size / _this->elem_size;
                    for (int e = 0; e < nb_elem; e++)
                    {
                        bool active = velem_is_active(&_this->vu.iss,
                            rob_entry.vstart + e, 0);
                        memset(&rob_entry.strb[e * _this->elem_size],
                            active ? 0xff : 0, _this->elem_size);
                    }

                    if (_this->pending_is_write)
                    {
                        req->set_data(data);
                        req->set_strb(rob_entry.strb);
                    }
                    else
                    {
                        rob_entry.vrf_dest = velem;
                        req->set_data(rob_entry.scratch);
                    }
                }

                // The burst is dispatched to this port whatever the downstream
                // answers: a DENIED burst is parked on the port and re-issued
                // on retry, so the sequencing state advances now in all cases.
                if (_this->single_element)
                {
                    _this->se_port_count[i]++;
                }
                // The ordinary paths take their cursor from the base and the
                // port's own count on every request, so there is nothing to
                // advance here. A buffered store already addresses its words
                // by their own offset too. Only pending_size keeps moving: it
                // is what says the transfer has been fully dispatched, and it
                // counts every port's requests, not one port's.
                if (_this->buffered_store)
                {
                    // The operand is in the buffer now: the lane's queue is one
                    // word shorter and the id it reserved is live.
                    _this->store_words[i].pop_front();
                }
                _this->pending_size -= size;

                // A store request has entered its port's output spill; the
                // operation is not released before it has left it
                // (spatz_vlsu.sv, write_pending).
                if (_this->pending_is_write)
                {
                    _this->last_store_issue_cycle = _this->vu.iss.clock.get_cycles();
                }

                // Switch to the next instruction once all bursts have been dispatched
                if (_this->pending_size == 0)
                {
                    // Keep the last bus operation time to model the gap before the next one.
                    _this->op_timestamp = _this->vu.iss.clock.get_cycles() + 1;

                    // Keep one extra cycle before retirement after the last burst is issued.
                    pending_insn->timestamp = pending_insn->timestamp + 1;

                    // Mark the instruction done once all bursts have been issued.
                    slot.done = true;

                    // The last port counter reaching its maximum is registered,
                    // and the operation spill is released the edge after that
                    // (spatz_vlsu.sv, queue_control). Two edges, then.
                    _this->request_release_cycle = _this->vu.iss.clock.get_cycles() + 2;
                }

                // The request leaves the instruction here -- its sequencing
                // state has advanced whatever the downstream answers -- but
                // not yet the unit: it goes into the port's output spill and
                // the registered output hands it over on a later edge.
                _this->request_spills[i].push_back(
                    {req, _this->vu.iss.clock.get_cycles() + 1});
            }
        }
    }

    // Check if the first enqueued instruction must be removed.
    if (_this->nb_pending_insn.get() > 0)
    {
        VuLsuPendingInsn &slot = _this->insns[_this->insn_first];
        PendingInsn *pending_insn = slot.insn;
        // A load retires on itself; a store waits for the global store count to
        // drain, and one more edge past its last acknowledgement
        // (spatz_vlsu.sv: stores_drained gates the completion of a store and
        // goes low on the cycle after the final ack).
        bool store_drained = true;
        if (slot.is_store)
        {
            store_drained = _this->nb_pending_stores == 0 &&
                _this->vu.iss.clock.get_cycles() > _this->last_store_response_cycle;
        }
        if (slot.done && slot.nb_pending_bursts == 0 && store_drained &&
            pending_insn->timestamp <= _this->vu.iss.clock.get_cycles())
        {
            _this->event_label.dump_highz_next();
            _this->insn_first = (_this->insn_first + 1) % VuLsu::queue_size;
            _this->nb_pending_insn.dec(1);
            slot.done = false;
            pending_insn->timestamp = _this->vu.iss.clock.get_cycles() + 1;
            _this->vu.insn_end(pending_insn);
        }
    }
}

// Hand the head of a port's request spill to the port. RTL puts a spill
// register between the request logic and port (spatz_vlsu.sv,
// i_spatz_mem_req_register). A request reaches the interconnect one edge
// after it was built, at most one per port and per edge. A port that denied
// its last one keeps the
// request where it is until the downstream retries it.
void VuLsu::drain_spills()
{
    int64_t cycle = this->vu.iss.clock.get_cycles();

    for (int p = 0; p < this->nb_ports; p++)
    {
        auto &spill = this->request_spills[p];

        if (this->denied_reqs[p] != nullptr || spill.empty() ||
            spill.front().ready_cycle > cycle || this->port_issue_cycle[p] == cycle)
        {
            continue;
        }

        vp::IoReq *req = spill.front().request;
        if (this->vu.observer)
        {
            this->vu.observer->vu_mem_request(cycle, p);
        }
        vp::IoReqStatus err = this->ports[p].req(req);

        if (err == vp::IO_REQ_DENIED)
        {
            // Park it on its port and keep it at the head of the spill: the
            // retry re-issues it from there.
            this->denied_reqs[p] = req;
            continue;
        }

        // A spill that was full cannot accept again on the edge it drains
        // from that state (spill_register: ready stays low through the cycle
        // it drops from two entries to one).
        if (spill.size() == 2)
        {
            this->spill_block_cycle[p] = cycle;
        }
        spill.pop_front();
        this->port_issue_cycle[p] = cycle;
        if (req->get_is_write()) this->last_store_issue_cycle = cycle;

        if (err == vp::IO_REQ_DONE)
        {
            this->handle_done(req);
        }
        // GRANTED: completion arrives through port_resp_muxed.
    }
}
