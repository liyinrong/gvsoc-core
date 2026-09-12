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
 * io_v2 Spatz vector LSU, synchronized with TeraNoC's upstream VLSU.
 * It models both narrow requests and eligible port-0 load bursts. IO ownership
 * and callbacks follow io_v2 semantics:
 *
 *   - master ports are vp::IoMaster from <vp/itf/io_v2.hpp>, retry/resp
 *     callbacks passed at construction (muxed variant so one pair of callbacks
 *     dispatches by port id)
 *   - statuses are IO_REQ_DONE / IO_REQ_GRANTED / IO_REQ_DENIED; errors travel
 *     on the response status (IO_RESP_OK / IO_RESP_INVALID)
 *   - io_v2 has no argument stack, so a request carries the back-link to its
 *     VlsuReq (store) or VlsuRobEntry (load) in req->initiator
 *   - io_v2 has no grant callback. A burst denied at issue is parked on its
 *     port and re-issued synchronously inside retry(), as deny/retry arbiters
 *     such as interco.log_ico_v2 require; the issue bookkeeping the v1 grant
 *     callback performed happens at submission instead (see burst_issued).
 */

#include <algorithm>
#include <cpu/iss_v2/include/cores/vector_unit/vector_unit.hpp>
#include <cstring>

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

    int nb_ports = iss.get_js_config()->get_child_int("vu/nb_ports");
    this->nb_ports = nb_ports;
    this->spatz_burst = iss.get_js_config()->get_child_int("vu/spatz_burst") != 0;
    this->spatz_max_burst_words =
        std::max(1, iss.get_js_config()->get_child_int("vu/spatz_max_burst_words"));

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

    // io_v2 IoMaster has no default constructor: every port is built with its
    // retry/resp callbacks, muxed so one pair demuxes by port id.
    this->ports.reserve(nb_ports);
    for (int i=0; i<nb_ports; i++)
    {
        this->ports.emplace_back(i, &VuLsu::port_retry_muxed, &VuLsu::port_resp_muxed);
        iss.new_master_port("vlsu_" + std::to_string(i), &this->ports[i], this);
    }

    int nb_outstanding_reqs = iss.get_js_config()->get_child_int("vu/nb_outstanding_reqs");

    this->rob.resize(nb_ports);
    this->rob_next.resize(nb_ports);
    this->rob_first.resize(nb_ports);
    this->rob_count.resize(nb_ports);
    this->port_burst.resize(nb_ports);
    this->port_stalled.resize(nb_ports);
    this->denied_reqs.resize(nb_ports);
    this->request_spills.resize(nb_ports);
    this->spill_block_cycle.resize(nb_ports, -1);
    this->port_issue_cycle.resize(nb_ports, -1);
    this->reserved_rows.resize(nb_ports);
    this->padding_left.resize(nb_ports);
    this->rob_pop_cycle.resize(nb_ports, -1);
    this->rob_allocation_cycle.resize(nb_ports, -1);
    this->rob_available.resize(nb_ports, nb_outstanding_reqs);
    this->store_words.resize(nb_ports);
    this->store_available.resize(nb_ports, nb_outstanding_reqs);
    for (int i=0; i<nb_ports; i++)
    {
        this->rob[i].resize(nb_outstanding_reqs);
    }
}

void VuLsu::start()
{
}

bool VuLsu::request_released()
{
    auto cycle = vu.iss.clock.get_cycles();
    if (remaining_size != 0 || cycle < request_release_cycle || last_store_issue_cycle == cycle)
        return false;
    for (int n : padding_left)
        if (n)
            return false;
    for (const auto &spill : request_spills)
        for (const auto &entry : spill)
            if (entry.request->get_is_write())
                return false;
    return true;
}

bool VuLsu::is_full()
{
    // Four architectural/commit entries, but only two operation-spill
    // entries. The active request-side instruction occupies one of those two.
    int request_entries = nb_waiting_insn + (request_released() ? 0 : 1);
    return nb_pending_insn.get() == queue_size || request_entries >= 2;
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
        this->remaining_size = 0;
        this->insn_ongoing = 0;
        this->allocating_burst = nullptr;
        this->use_port0_burst = false;
        this->last_commit_cycle = -1;
        this->load_counter_ready_cycle = 0;
        this->last_store_issue_cycle = -1;
        this->request_release_cycle = -1;
        this->load_commits.clear();
        for (auto &words : this->store_words)
            words.clear();
        this->buffered_store = false;
        this->next_store_row = 0;
        this->last_store_read_cycle = -1;
        this->started = false;
        this->prev_is_write = false;

        for (VuLsuPendingInsn &slot : this->insns)
        {
            slot.done = false;
            slot.nb_remaining_bursts = 0;
        }

        int nb_ports = this->vu.iss.get_js_config()->get_child_int("vu/nb_ports");
        int nb_outstanding_reqs = this->vu.iss.get_js_config()->get_child_int("vu/nb_outstanding_reqs");

        for (int i=0; i<nb_ports; i++)
        {
            this->rob_next[i] = 0;
            this->rob_first[i] = 0;
            this->rob_count[i] = 0;
            this->port_burst[i] = 0;
            this->port_stalled[i] = false;
            this->denied_reqs[i] = nullptr;
            this->request_spills[i].clear();
            this->spill_block_cycle[i] = -1;
            this->port_issue_cycle[i] = -1;
            this->reserved_rows[i] = 0;
            this->padding_left[i] = 0;
            this->rob_pop_cycle[i] = -1;
            this->rob_allocation_cycle[i] = -1;
            this->rob_available[i] = nb_outstanding_reqs;

            for (int j=0; j<nb_outstanding_reqs; j++)
            {
                this->rob[i][j] = VlsuRobEntry();
            }
        }

        // Put back all the requests, including the ones which were in flight
        this->reqs_free.clear();
        for (VlsuReq &req : this->reqs)
        {
            this->reqs_free.push_back(&req);
        }
        this->nb_pending_stores = 0;

        while (!this->delayed_bursts.empty())
        {
            this->delayed_bursts.pop();
        }

        this->op_timestamp = -1;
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
    this->insn_last = (this->insn_last + 1) % VuLsu::queue_size;
    slot.insn = pending_insn;
    slot.enqueue_cycle = this->vu.iss.clock.get_cycles();
    slot.nb_pending_bursts = 0;
    slot.done = false;
    slot.nb_remaining_bursts = 0;
    slot.last_store_response_cycle = -1;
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
    this->pending_addr = this->insns[this->insn_first_waiting].insn->reg;
    this->pending_is_write = is_write;
    int inst_elem_size = insn->uim[1] >= 5 ? 1 << (insn->uim[1] - 4) : 1 << 0;
    int elem_size = reg_indexed != -1 ? sewb : inst_elem_size;
    this->pending_size = (this->vu.iss.csr.vl.value - this->vu.iss.csr.vstart.value) * elem_size;
    this->stride = stride;
    this->strided = do_stride;
    this->elem_size = elem_size;
    this->inst_elem_size = inst_elem_size;
    this->reg_indexed = reg_indexed;
    this->burst_size = do_stride || reg_indexed != -1 ? elem_size : this->vu.lane_width;
    this->remaining_size = this->pending_size;
    this->buffered_store = is_write && !do_stride && reg_indexed == -1 && this->vstart == 0 &&
                           (insn->opcode & (1u << 25)) &&
                           this->pending_addr % this->vu.lane_width == 0;
    this->next_store_row = 0;
    // Pinned upstream spatz_vlsu.sv:203-220: the port-0 path is load-only.
    // vm is instruction bit 25. Eligibility uses the complete byte VL, not
    // just the next window, and requires an aligned base and zero vstart.
    uint64_t burst_alignment = 1;
    while (burst_alignment < uint64_t(this->spatz_max_burst_words) * 4)
        burst_alignment <<= 1;
    this->use_port0_burst = this->spatz_burst && !is_write && !do_stride && reg_indexed == -1 &&
                            (insn->opcode & (1u << 25)) && this->vstart == 0 &&
                            this->pending_size >= 8 &&
                            this->pending_size <= this->rob[0].size() * 4 * this->nb_ports &&
                            this->pending_addr % burst_alignment == 0;
    this->allocating_burst = nullptr;
    int words = (this->pending_size + this->burst_size - 1) / this->burst_size;
    int rows = (words + this->nb_ports - 1) / this->nb_ports;
    for (int p = 0; p < this->nb_ports; p++)
    {
        this->port_burst[p] = 0;
        int share = words > p ? (words - p + this->nb_ports - 1) / this->nb_ports : 0;
        this->padding_left[p] = this->use_port0_burst || this->buffered_store ? 0 : rows - share;
        this->reserved_rows[p] = 0;
    }

    VuLsuPendingInsn &slot = this->insns[this->insn_first_waiting];
    // Store bursts commit one by one on their response: they are not tracked in the
    // ROB and so not committed by group.
    slot.nb_remaining_bursts = is_write ?
        0 : (this->pending_size + this->burst_size - 1) / this->burst_size;

    this->load_state_switch = this->prev_is_write && !is_write;
    this->load_state_ready_cycle = -1;
    // The request-counter/operation-queue handoff separates consecutive
    // loads by one edge. Load/store mode changes are modeled at the commit
    // head below, rather than as absolute 7/3-cycle offsets from old issue.
    if (this->op_timestamp != -1)
    {
        this->op_timestamp += !this->prev_is_write && !is_write ? 1 : 0;
    }

    this->prev_is_write = is_write;
    this->started = false;
    this->store_data_armed = false;

}

void VuLsu::handle_insn_load(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, false, insn->out_regs[0]);
}

void VuLsu::handle_insn_store(VuLsu *_this, iss_insn_t *insn)
{
    _this->handle_access(insn, true, insn->in_regs[1]);
}

// Advance the sequencing state for a burst just submitted to its port. The RTL
// output spill retains a back-pressured request, so a burst leaves the
// instruction when it is sent, whatever the downstream answers. Issue loop
// only: a burst parked in denied_reqs already entered that spill.
void VuLsu::burst_issued(vp::IoReq *req, int port)
{
    uint64_t size = req->get_size();
    // A store is described by its request, a load by the ROB entry tracking it
    VlsuReq *vlsu_req = (req->get_is_write() || req->parent == req)
                            ? (VlsuReq *)req->initiator
                            : ((VlsuRobEntry *)req->initiator)->req;
    VuLsuPendingInsn *slot = vlsu_req->slot;

    this->port_burst[port]++;
    this->remaining_size -= size;

    if (this->remaining_size == 0)
    {
        PendingInsn *pending_insn = slot->insn;

        // Keep the last bus operation time to model the gap before the next one.
        this->op_timestamp = this->vu.iss.clock.get_cycles() + 1;

        // Keep one extra cycle before retirement after the last burst is issued.
        pending_insn->timestamp = pending_insn->timestamp + 1;

        // Mark the instruction done once all bursts have been issued.
        slot->done = true;
        // The final counter value is registered, then the operation spill
        // advances. This is independent of load response/VRF completion.
        this->request_release_cycle = this->vu.iss.clock.get_cycles() + 2;
    }
}

// A denied request's port is ready again. io_v2 requires the re-issue to happen
// synchronously here: deny/retry arbiters only forward inline during the retry.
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

    vp::IoReqStatus err = _this->ports[id].req(req);

    if (err == vp::IO_REQ_DENIED)
    {
        // Lost the election again; keep holding for the next retry.
        return;
    }

    // Accepted: release the port. The sequencing state advanced at submission
    // and may already belong to the next instruction.
    _this->denied_reqs[id] = nullptr;
    _this->port_stalled[id] = false;
    if (_this->request_spills[id].size() == 2)
        _this->spill_block_cycle[id] = _this->vu.iss.clock.get_cycles();
    _this->request_spills[id].pop_front();
    _this->port_issue_cycle[id] = _this->vu.iss.clock.get_cycles();
    if (req->get_is_write())
        _this->last_store_issue_cycle = _this->vu.iss.clock.get_cycles();

    if (err == vp::IO_REQ_DONE)
    {
        _this->handle_done(req);
    }
    // GRANTED: the response callback will complete the burst.

    _this->fsm_event.enable();
}

// io_v2 response — fires when an async (GRANTED) request completes.
vp::IoRespAck VuLsu::port_resp_muxed(vp::Block *__this, vp::IoReq *req, int id)
{
    VuLsu *_this = (VuLsu *)__this;

    if (req->allocator != nullptr)
    {
        auto *parent = static_cast<VlsuReq *>(req->initiator);
        int word = (req->get_addr() - parent->address) / 4;
        vp_assert_always(word >= 0 && word < (int)parent->words.size() &&
                             word % _this->nb_ports == id &&
                             req->get_resp_status() == vp::IO_RESP_OK,
                         &_this->trace, "Invalid Spatz burst response beat\n");
        auto *child = parent->words[word];
        std::memcpy(child->req.get_data(), req->get_data(), child->req.get_size());
        _this->burst_done(&child->req);
        if (req->is_last)
            _this->reqs_free.push_back(parent);
        req->free();
        _this->fsm_event.enable();
        return vp::IO_RESP_ACCEPTED;
    }
    _this->burst_done(req);
    _this->fsm_event.enable();

    return vp::IO_RESP_ACCEPTED;
}

// A request accepted with DONE: complete it now, or after its annotated latency.
void VuLsu::handle_done(vp::IoReq *req)
{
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
        // Served synchronously with a latency annotation: the priority queue models
        // that response delay.
        VlsuReq *vlsu_req = req->get_is_write() ?
            (VlsuReq *)req->initiator : ((VlsuRobEntry *)req->initiator)->req;
        uint64_t response_timestamp = this->vu.iss.clock.get_cycles() + latency;
        this->delayed_bursts.push({req, response_timestamp});
        PendingInsn *pending_insn = vlsu_req->slot->insn;
        pending_insn->timestamp = std::max<int64_t>(pending_insn->timestamp,
            (int64_t)response_timestamp);
    }
}

void VuLsu::burst_done(vp::IoReq *req)
{
    VuLsu *_this = this;

    if (req->get_is_write())
    {
        // Stores allocate no ROB entry: on RTL the store ROB entry is already
        // freed once the request enters the memory-request spill register. The
        // burst is committed and accounted here, at the write response, matching
        // the RTL store_count which drains when the store response comes back.
        VlsuReq *store_req = (VlsuReq *)req->initiator;
        VuLsuPendingInsn *slot = store_req->slot;
        PendingInsn *pending_insn = slot->insn;
        iss_insn_t *insn = _this->vu.iss.exec.get_insn(pending_insn->entry);

        _this->vu.insn_commit(pending_insn, (int)req->get_size());
        _this->vu.exec_insn_chunk(insn, pending_insn, store_req->vstart,
            store_req->vstart + store_req->nb_elem, store_req->nb_elem);
        slot->nb_pending_bursts--;
        slot->last_store_response_cycle = this->vu.iss.clock.get_cycles();
        _this->nb_pending_stores--;

        _this->trace.msg("Retiring store request (req: %p, pending insn bursts: %d)\n",
            req, slot->nb_pending_bursts);

        _this->reqs_free.push_back(store_req);
        return;
    }

    auto *rob_entry = (VlsuRobEntry *)req->initiator;

    if (rob_entry == nullptr || rob_entry->port < 0 || rob_entry->port >= _this->nb_ports ||
        rob_entry->rob_id < 0 || rob_entry->rob_id >= (int)_this->rob[rob_entry->port].size())
    {
        _this->trace.fatal("Invalid VLSU response context (req: %p, rob_entry: %p)\n",
            req, rob_entry);
    }

    // We just received the response to one of the requests, set valid=True
    _this->rob[rob_entry->port][rob_entry->rob_id].valid = true;
    _this->rob[rob_entry->port][rob_entry->rob_id].ready_cycle =
        this->vu.iss.clock.get_cycles() + 1;

    _this->trace.msg("Received data response (req: %p)\n", req);

    // ROB heads are consumed by the clocked FSM, never opportunistically
    // from a response callback. Admission must observe pre-edge occupancy.
}

void VuLsu::commit_loads()
{
    auto *_this = this;
    auto cycle = this->vu.iss.clock.get_cycles();
    // Dummies advance an ordered head without a memory response or VRF write.
    for (int p = 0; p < nb_ports; ++p)
    {
        auto &head = rob[p][rob_first[p]];
        if (head.allocated && head.dummy && head.ready_cycle <= cycle && rob_pop_cycle[p] != cycle)
        {
            head.allocated = false;
            rob_first[p] = (rob_first[p] + 1) % rob[p].size();
            rob_count[p]--;
            rob_pop_cycle[p] = cycle;

        }
    }
    // Two entries in the VRF output spill plus one coalescing register. A
    // scoreboard-blocked write must eventually backpressure the ROBs.
    if (last_commit_cycle == cycle || cycle < load_counter_ready_cycle || load_commits.size() >= 3)
        return;

    // This response may have completed a group the register file is waiting for, on
    // this instruction or on a younger one. An instruction reaches the ROB heads only
    // once the older ones committed everything, so walk from the oldest.
    for (int i = 0; i < _this->nb_pending_insn.get(); i++)
    {
        VuLsuPendingInsn &slot = _this->insns[(_this->insn_first + i) % VuLsu::queue_size];

        while (slot.nb_remaining_bursts > 0)
        {
            // Burst k goes on port k % nb_ports and each port retires in order, so the
            // next group sits at the head of the first ports. Like RTL, it is committed
            // only once every burst it contains has its response.
            int group_size = std::min(slot.nb_remaining_bursts, _this->nb_ports);
            int nb_ready = 0;
            while (nb_ready < group_size)
            {
                VlsuRobEntry &entry = _this->rob[nb_ready][_this->rob_first[nb_ready]];
                if (!entry.allocated || !entry.valid || entry.dummy || entry.ready_cycle > cycle ||
                    rob_pop_cycle[nb_ready] == cycle || entry.req->slot != &slot)
                {
                    break;
                }
                nb_ready++;
            }

            if (nb_ready != group_size)
            {
                break;
            }

            PendingInsn *pending_insn = slot.insn;
            iss_insn_t *insn = _this->vu.iss.exec.get_insn(pending_insn->entry);
            int committed_size = 0;
            LoadCommit commit{uint64_t(cycle + 2), {}};

            for (int j = 0; j < group_size; j++)
            {
                VlsuRobEntry &entry = _this->rob[j][_this->rob_first[j]];
                VlsuReq *load_req = entry.req;

                committed_size += load_req->req.get_size();
                commit.words.push_back(load_req);

                entry.allocated = false;
                _this->rob_count[j]--;
                _this->rob_first[j] = (_this->rob_first[j] + 1) % _this->rob[j].size();
                _this->rob_pop_cycle[j] = cycle;
            }

            slot.nb_remaining_bursts -= group_size;
            if (slot.nb_remaining_bursts == 0)
            {
                // The final pop updates commit_finished_q. On the next
                // edge the RTL pops the commit metadata and reloads the
                // counters; the following instruction can pop after that
                // edge (spatz_vlsu.sv:614,734,1102).
                this->load_counter_ready_cycle = cycle + 2;
            }

            // Notify the committed elements, which may start a chained instruction.
            // Only the group's own elements are reported, so a consumer never reads
            // elements still in flight on another port.
            // RTL has a VRF spill register followed by the coalescing register
            // (spatz_vlsu.sv:918,939); chaining observes their output.
            this->load_commits.push_back(std::move(commit));
            this->last_commit_cycle = cycle;

            _this->trace.msg("Committing load bursts (id: %d, nb_bursts: %d, pending insn bursts: %d)\n",
                pending_insn->id, group_size, slot.nb_pending_bursts);
            return; // One VRF input row per cycle across all instructions.
        }

        // A younger instruction owns the ROB heads only once this one is fully done.
        if (slot.nb_remaining_bursts != 0)
        {
            break;
        }
    }
}

void VuLsu::fsm_handler(vp::Block *__this, vp::ClockEvent *event)
{
    VuLsu *_this = (VuLsu *)__this;
    for (int p = 0; p < _this->nb_ports; ++p)
    {
        _this->rob_available[p] = _this->rob[p].size() - _this->rob_count[p];
        auto &words = _this->store_words[p];
        _this->store_available[p] = _this->rob[p].size() - words.size();
        if (!words.empty() && words.front().data.empty() &&
            words.front().ready_cycle <= _this->vu.iss.clock.get_cycles())
        {
            _this->rob_first[p] = (words.front().id + 1) % _this->rob[p].size();
            words.pop_front();
        }
    }

    while (!_this->load_commits.empty() &&
           _this->load_commits.front().cycle <= _this->vu.iss.clock.get_cycles())
    {
        auto *pending_head = _this->load_commits.front().words.front()->slot->insn;
        if (!_this->vu.vrf_ready(pending_head))
            break;
        auto commit = std::move(_this->load_commits.front());
        _this->load_commits.pop_front();
        int bytes = 0;
        PendingInsn *pending = commit.words.front()->slot->insn;
        for (auto *word : commit.words)
        {
            auto *insn = _this->vu.iss.exec.get_insn(pending->entry);
            if (insn->opcode & (1u << 25))
            {
                std::memcpy(word->destination, word->data.data(), word->req.get_size());
            }
            else
            {
                int elem_bytes = word->req.get_size() / word->nb_elem;
                for (int elem = 0; elem < word->nb_elem; ++elem)
                {
                    int index = word->vstart + elem;
                    if ((_this->vu.iss.vector.vregs[0][index / 8] >> (index % 8)) & 1)
                        std::memcpy(word->destination + elem * elem_bytes,
                                    word->data.data() + elem * elem_bytes, elem_bytes);
                }
            }
            _this->vu.exec_insn_chunk(insn, pending, word->vstart, word->vstart + word->nb_elem,
                                      word->nb_elem);
            bytes += word->req.get_size();
            word->slot->nb_pending_bursts--;
            _this->reqs_free.push_back(word);
        }
        _this->vu.insn_commit(pending, bytes);
        _this->vu.vrf_write(pending);
        break; // The VRF accepts one row per cycle, including after a stall.
    }

    // Check if any synchronous delayed burst need to be terminated
    while (!_this->delayed_bursts.empty() &&
            _this->delayed_bursts.top().timestamp <= _this->vu.iss.clock.get_cycles())
    {
        vp::IoReq *req = _this->delayed_bursts.top().req;
        _this->delayed_bursts.pop();
        _this->burst_done(req);
    }
    _this->commit_loads();
    _this->pad_lanes();
    _this->drain_spills();

    // In case nothing is on-going, disable the FSM
    if (_this->nb_pending_insn.get() == 0)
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
    // - if the current on-going instruction finished issuing all requests i.e. _this->remaining_size == 0;
    // - if the first waiting instruction past its enqueue cycle,
    // - and is ready dependency-wise.
    bool padding_done = std::all_of(_this->padding_left.begin(), _this->padding_left.end(),
                                    [](int count) { return count == 0; });
    bool store_spill_empty = _this->last_store_issue_cycle != _this->vu.iss.clock.get_cycles();
    for (const auto &spill : _this->request_spills)
        for (const auto &entry : spill)
            store_spill_empty &= !entry.request->get_is_write();
    if (_this->nb_waiting_insn > 0 && _this->remaining_size == 0 && padding_done &&
        store_spill_empty && _this->request_released())
    {
        VuLsuPendingInsn &slot = _this->insns[_this->insn_first_waiting];
        PendingInsn *pending_insn = slot.insn;
        iss_insn_t *insn = _this->vu.iss.exec.get_insn(pending_insn->entry);

        // The RTL can fetch a load into its ROB while an older instruction
        // still reads/writes the destination register (spatz_vlsu.sv:212).
        // Only actual VRF writes wait for those output dependencies.
        bool load = insn->decoder_item->u.insn.tags[ISA_TAG_VLOAD_ID];
        bool unit_store =
            insn->decoder_item->u.insn.block_handler == (void *)&VuLsu::handle_insn_store;
        bool operands_ready =
            unit_store || _this->vu.insn_ready(pending_insn,
                                               pending_insn->nb_bytes_done +
                                                   _this->vu.nb_lanes * _this->vu.lane_width,
                                               !load);
        if (pending_insn->timestamp <= _this->vu.iss.clock.get_cycles() && operands_ready)
        {

#ifdef CONFIG_GVSOC_STATS_ACTIVE
        // Instruction leaves the waiting queue and its memory op is set up:
        // real execution starts now, stamped for the per-label duration
        // accounted at Vu::insn_end.
            if (_this->vu.stats_enabled && pending_insn->exec_start_cycle < 0)
            {
                pending_insn->exec_start_cycle = _this->vu.iss.clock.get_cycles();
            }
#endif

            // If so, it becomes the on-going instruction and gets armed with the allowed start of
            // its request issuing phase according to its instruction latency. Only the active
            // on-going instruction may consume instruction latency. The operation-queue edge is
            // already paid at enqueue, and the output-request edge is now an explicit spill. Loads
            // have no additional fixed startup stage between them.
            ((void (*)(VuLsu *, iss_insn_t *))insn->decoder_item->u.insn.block_handler)(_this, insn);
            // Buffered unit stores already model the VRF read response and
            // output spill separately. Only commit metadata/busy startup is
            // left here (spatz_vlsu.sv:565,756); charging the old three-cycle
            // store latency again delays an idle store by two cycles and
            // inserts an extra cycle between consecutive local stores.
            pending_insn->timestamp =
                _this->vu.iss.clock.get_cycles() + (load                    ? 0
                                                    : _this->buffered_store ? 1
                                                                            : insn->latency);
            _this->insn_ongoing = _this->insn_first_waiting;
            _this->insn_first_waiting = (_this->insn_first_waiting + 1) % VuLsu::queue_size;
            _this->nb_waiting_insn--;
        }
    }

    if (_this->remaining_size && _this->op_timestamp <= _this->vu.iss.clock.get_cycles())
    {
        VuLsuPendingInsn &slot = _this->insns[_this->insn_ongoing];
        PendingInsn *pending_insn = slot.insn;

        // Once an instruction started issuing, it owns the ports until it is done:
        // only its first burst waits for the previous instruction.
        bool phase_ready = true;
        if (!_this->started)
        {
            // On RTL the load/store phase only switches once the previous instruction
            // completed its accesses: a store completes when its responses are back, so
            // anything waits for the outstanding stores to drain; a load completes when
            // its elements reached the register file, which an empty ROB guarantees.
            // Loads do not wait for each other, their bursts being issued independently
            // of the commit queue.
            phase_ready = _this->nb_pending_stores == 0;
            phase_ready &= _this->store_buffers_empty();

            if (_this->load_state_switch)
            {
                phase_ready &= _this->insn_first == _this->insn_ongoing;
                if (phase_ready && _this->load_state_ready_cycle < 0)
                    _this->load_state_ready_cycle = _this->vu.iss.clock.get_cycles() + 1;
                phase_ready &= _this->load_state_ready_cycle >= 0 &&
                               _this->load_state_ready_cycle <= _this->vu.iss.clock.get_cycles();
            }

            if (_this->pending_is_write)
            {
                // The store VRF reader belongs to the head of the commit
                // queue. Capture its first row before issuing it from the ROB.
                phase_ready &= _this->insn_first == _this->insn_ongoing;
                for (int i = 0; i < _this->nb_ports; i++)
                {
                    phase_ready &= _this->rob_count[i] == 0;
                }
                if (!_this->buffered_store && phase_ready && !_this->store_data_armed)
                {
                    _this->store_data_armed = true;
                    _this->store_data_ready_cycle = _this->vu.iss.clock.get_cycles() + 1;
                }
                if (!_this->buffered_store)
                    phase_ready &= _this->store_data_armed && _this->store_data_ready_cycle <=
                                                                  _this->vu.iss.clock.get_cycles();
            }
        }

        // If the on-going instruction is ready and its instruction latency has elapsed,
        // try to send requests to available ports. A store reads the register file once
        // per burst, so it is checked burst by burst, at the elements that burst reads.
        if (phase_ready && pending_insn->timestamp <= _this->vu.iss.clock.get_cycles() &&
            (_this->pending_is_write ||
             _this->vu.insn_ready(
                 pending_insn,
                 pending_insn->nb_bytes_done + _this->vu.nb_lanes * _this->vu.lane_width, false)))
        {
            iss_insn_t *insn = _this->vu.iss.exec.get_insn(pending_insn->entry);

            if (!_this->started)
            {
                _this->started = true;
                _this->event_label.dump(insn->desc->label);
                _this->event_pc.event((uint8_t *)&insn->addr);
            }

            if (_this->buffered_store)
                _this->read_store_row(slot);

            if (_this->use_port0_burst)
            {
                _this->issue_burst(slot);
            }
            else
                for (int i = 0; i < _this->nb_ports; i++)
                {
                    if (_this->remaining_size == 0)
                        break;

                    // The RTL output spill has two entries and registered output.
                    // A full spill cannot accept on the cycle it first drains.
                    if (_this->request_spills[i].size() < 2 &&
                        _this->spill_block_cycle[i] != _this->vu.iss.clock.get_cycles() &&
                        (_this->buffered_store ||
                         _this->rob_allocation_cycle[i] != _this->vu.iss.clock.get_cycles()))
                    {
                        // Narrow loads may allocate every ROB entry. The separate
                        // two-free-ID condition applies to padding, not real loads
                        // (reorder_buffer.sv:112,121; spatz_vlsu.sv:1549,1587).
                        if (!_this->pending_is_write && _this->rob_available[i] == 0)
                        {
                            continue;
                        }

                        uint32_t req_idx = _this->port_burst[i] * _this->nb_ports + i;
                        uint64_t req_offset = req_idx * _this->burst_size;
                        if (req_offset >= _this->pending_size)
                        {
                            continue;
                        }
                        uint64_t size =
                            std::min((uint64_t)_this->burst_size, _this->pending_size - req_offset);

                        if (_this->buffered_store)
                        {
                            const auto &words = _this->store_words[i];
                            if (words.empty() ||
                                words.front().ready_cycle > _this->vu.iss.clock.get_cycles())
                                continue;
                            vp_assert(words.front().offset == req_offset, &_this->trace,
                                      "Store data read out of order\n");
                        }

                        // The producer must have committed the elements this burst reads
                        if (_this->pending_is_write && !_this->buffered_store &&
                            !_this->vu.insn_ready(pending_insn, req_offset + size))
                        {
                            continue;
                        }

                        uint8_t *velem = _this->pending_velem + req_offset;
                        int elem_idx = _this->vstart + req_offset / _this->elem_size;
                        iss_reg_t addr;
                        if (_this->strided)
                        {
                            uint64_t offset = req_idx * _this->stride;
                            addr = _this->pending_addr + offset;
                        }
                        else if (_this->reg_indexed != -1)
                        {
                            uint64_t offset =
                                velem_get_value(&_this->vu.iss, _this->reg_indexed, req_idx,
                                                _this->inst_elem_size, _this->vu.iss.vector.lmul);
                            addr = _this->pending_addr + offset;
                        }
                        else
                        {
                            addr = _this->pending_addr + req_offset;
                        }

                        _this->trace.msg(vp::Trace::LEVEL_TRACE,
                                         "Sending request (id: %d, port: %d, addr: 0x%lx, size: "
                                         "0x%lx, remaining_size: 0x%lx, is_write: %d)\n",
                                         pending_insn->id, i, addr, size, _this->remaining_size,
                                         _this->pending_is_write);
                        _this->event_addr[i].event((uint8_t *)&addr);
                        _this->event_size[i].event((uint8_t *)&size);
                        _this->event_is_write[i].event((uint8_t *)&_this->pending_is_write);

                        // Take a request from the pool, growing it when all the requests are
                        // in flight
                        if (_this->reqs_free.empty())
                        {
                            _this->reqs.emplace_back();
                            _this->reqs_free.push_back(&_this->reqs.back());
                        }

                        VlsuReq *vlsu_req = _this->reqs_free.back();
                        _this->reqs_free.pop_back();

                        vlsu_req->slot = &slot;
                        vlsu_req->port = i;
                        vlsu_req->vreg = _this->pending_vreg;
                        vlsu_req->vstart = elem_idx;
                        vlsu_req->nb_elem = size / _this->elem_size;

                        vp::IoReq *req = &vlsu_req->req;
                        uint8_t *req_data = velem;
                        // io_v2 reset of the per-send fields. Status starts OK; the slave
                        // downgrades it to IO_RESP_INVALID on error.
                        req->prepare();
                        req->parent = nullptr;
                        req->set_resp_status(vp::IO_RESP_OK);

                        if (_this->pending_is_write)
                        {
                            // The vector register file is read now. Send a copy of the
                            // elements since the request is only applied when it reaches
                            // the target, when the register may have been overwritten.
                            if (_this->buffered_store)
                                vlsu_req->data = _this->store_words[i].front().data;
                            else
                                vlsu_req->data.assign(velem, velem + size);
                            req_data = vlsu_req->data.data();

                            _this->nb_pending_stores++;
                            // No argument stack in io_v2: the back-link travels in
                            // the initiator field.
                            req->initiator = (void *)vlsu_req;
                            if (_this->buffered_store)
                            {
                                req->burst_id = _this->store_words[i].front().id;
                                _this->rob_first[i] = (req->burst_id + 1) % _this->rob[i].size();
                                _this->store_words[i].pop_front();
                            }
                            else
                            {
                                req->burst_id = _this->rob_next[i];
                                _this->rob_next[i] =
                                    (_this->rob_next[i] + 1) % _this->rob[i].size();
                                _this->rob_first[i] = _this->rob_next[i];
                                _this->rob_allocation_cycle[i] = _this->vu.iss.clock.get_cycles();
                            }
                        }
                        else
                        {
                            vlsu_req->destination = velem;
                            vlsu_req->data.assign(size, 0);
                            req_data = vlsu_req->data.data();
                            int rob_id = _this->rob_next[i];
                            _this->rob_next[i] = (rob_id + 1) % _this->rob[i].size();
                            _this->rob_count[i]++;
                            _this->rob_available[i]--;
                            _this->rob_allocation_cycle[i] = _this->vu.iss.clock.get_cycles();

                            VlsuRobEntry &rob_entry = _this->rob[i][rob_id];
                            rob_entry.port = i;
                            rob_entry.rob_id = rob_id;
                            rob_entry.allocated = true;
                            rob_entry.valid = false;
                            rob_entry.dummy = false;
                            rob_entry.req = vlsu_req;

                            req->initiator = (void *)&rob_entry;
                            req->burst_id = rob_id;
                        }

                        req->set_addr(addr);
                        req->set_is_write(_this->pending_is_write);
                        req->set_size(size);
                        req->set_data(req_data);
                        slot.nb_pending_bursts++;

                        _this->request_spills[i].push_back(
                            {req, _this->vu.iss.clock.get_cycles() + 1});
                        // Issue release is acceptance into the output spill. The
                        // downstream handshake is a separate event on a later edge.
                        _this->burst_issued(req, i);
                    }
                }
            _this->pad_lanes();
        }
    }

    // Check if the first enqueued instruction must be removed. A store is done once
    // its bursts got their response, which also drains the block's stores, the next
    // instruction being unable to issue before that.
    if (_this->nb_pending_insn.get() > 0)
    {
        VuLsuPendingInsn &slot = _this->insns[_this->insn_first];
        PendingInsn *pending_insn = slot.insn;
        auto *retiring_insn = _this->vu.iss.exec.get_insn(pending_insn->entry);
        bool retiring_store = retiring_insn->decoder_item->u.insn.block_handler ==
                                  (void *)&VuLsu::handle_insn_store ||
                              retiring_insn->decoder_item->u.insn.block_handler ==
                                  (void *)&VuLsu::handle_insn_store_strided ||
                              retiring_insn->decoder_item->u.insn.block_handler ==
                                  (void *)&VuLsu::handle_insn_store_indexed;
        if (slot.done && slot.nb_pending_bursts == 0 &&
            (!retiring_store || _this->nb_pending_stores == 0) &&
            (!retiring_store ||
             slot.last_store_response_cycle < _this->vu.iss.clock.get_cycles()) &&
            pending_insn->timestamp <= _this->vu.iss.clock.get_cycles())
        {
            _this->event_label.dump_highz_next();
            _this->insn_first = (_this->insn_first + 1) % VuLsu::queue_size;
            _this->nb_pending_insn.dec(1);
            slot.done = false;
            pending_insn->timestamp = _this->vu.iss.clock.get_cycles() + 1;
            _this->vu.insn_end(pending_insn);
            _this->trace.msg(vp::Trace::LEVEL_TRACE, "R %ld %d\n",
                             (long)_this->vu.iss.clock.get_cycles(), pending_insn->id);
        }
    }
}

VuLsu::VlsuReq *VuLsu::allocate_word(VuLsuPendingInsn &slot, int port, uint64_t offset, int size)
{
    if (reqs_free.empty())
    {
        reqs.emplace_back();
        reqs_free.push_back(&reqs.back());
    }
    auto *word = reqs_free.back();
    reqs_free.pop_back();
    word->slot = &slot;
    word->port = port;
    word->vreg = pending_vreg;
    word->vstart = vstart + offset / elem_size;
    word->nb_elem = size / elem_size;
    word->req.prepare();
    word->req.parent = nullptr;
    word->req.set_addr(pending_addr + offset);
    word->req.set_size(size);
    word->req.set_is_write(false);
    word->destination = pending_velem + offset;
    word->data.assign(size, 0);
    word->req.set_data(word->data.data());
    int id = rob_next[port];
    rob_next[port] = (id + 1) % rob[port].size();
    rob_count[port]++;
    rob_available[port]--;
    rob_allocation_cycle[port] = vu.iss.clock.get_cycles();
    auto &entry = rob[port][id];
    entry = VlsuRobEntry();
    entry.port = port;
    entry.rob_id = id;
    entry.allocated = true;
    entry.req = word;
    word->req.initiator = &entry;
    word->req.burst_id = id;
    slot.nb_pending_bursts++;
    return word;
}

void VuLsu::pad_lanes()
{
    if (!started || use_port0_burst || pending_size == 0 || nb_pending_insn.get() == 0)
        return;
    int words = (pending_size + burst_size - 1) / burst_size;
    for (int p = 0; p < nb_ports; ++p)
    {
        int share = words > p ? (words - p + nb_ports - 1) / nb_ports : 0;
        // The ordinary padding arm uses id_valid_o (two free IDs), unlike
        // a real single-word request, which only checks full_o.
        if (padding_left[p] && port_burst[p] >= share && rob_available[p] >= 2 &&
            rob_allocation_cycle[p] != vu.iss.clock.get_cycles())
        {
            int id = rob_next[p];
            auto &entry = rob[p][id];
            entry = VlsuRobEntry();
            entry.port = p;
            entry.rob_id = id;
            entry.allocated = entry.valid = entry.dummy = true;
            entry.ready_cycle = vu.iss.clock.get_cycles() + 1;
            rob_next[p] = (id + 1) % rob[p].size();
            rob_count[p]++;
            rob_available[p]--;
            rob_allocation_cycle[p] = vu.iss.clock.get_cycles();
            padding_left[p]--;

        }
    }
}

bool VuLsu::store_buffers_empty() const
{
    return std::all_of(store_words.begin(), store_words.end(),
                       [](const auto &q) { return q.empty(); });
}

void VuLsu::read_store_row(VuLsuPendingInsn &slot)
{
    auto cycle = vu.iss.clock.get_cycles();
    int row_bytes = nb_ports * vu.lane_width;
    uint64_t offset = uint64_t(next_store_row) * row_bytes;
    if (offset >= pending_size || last_store_read_cycle == cycle ||
        !std::all_of(store_available.begin(), store_available.end(), [](int n) { return n > 0; }) ||
        !vu.insn_ready(slot.insn, std::min<uint64_t>(pending_size, offset + row_bytes), false) ||
        !vu.vrf_ready(slot.insn))
        return;

    // spatz_vlsu.sv:1605: one VRF read fills all lane ROBs together. The
    // registered words may issue from the next edge, independently per lane.
    for (int p = 0; p < nb_ports; ++p)
    {
        uint64_t word_offset = offset + p * vu.lane_width;
        int id = rob_next[p];
        StoreWord word{word_offset, id, cycle + 1, {}};
        if (word_offset < pending_size)
        {
            int size = std::min<uint64_t>(vu.lane_width, pending_size - word_offset);
            word.data.assign(pending_velem + word_offset, pending_velem + word_offset + size);
        }
        store_words[p].push_back(std::move(word));
        store_available[p]--;
        rob_next[p] = (id + 1) % rob[p].size();
        rob_allocation_cycle[p] = cycle;
    }

    next_store_row++;
    last_store_read_cycle = cycle;
}

void VuLsu::issue_burst(VuLsuPendingInsn &slot)
{
    uint64_t alignment = 1;
    while (alignment < uint64_t(spatz_max_burst_words) * 4)
        alignment <<= 1;
    uint64_t offset = pending_size - remaining_size;
    if (allocating_burst == nullptr &&
        (remaining_size < 8 || (pending_addr + offset) % alignment != 0))
    {
        // spatz_vlsu.sv:1556,1587: a one-word remainder (or a window not
        // aligned for another burst) issues directly through the narrow arm.
        // It must not pay the multi-ID decide/reserve/send sequence.
        if (request_spills[0].size() == 2 || spill_block_cycle[0] == vu.iss.clock.get_cycles())
            return;
        for (int p = 0; p < nb_ports; ++p)
            if (rob_available[p] == 0 || rob_allocation_cycle[p] == vu.iss.clock.get_cycles())
                return;
        auto *word = allocate_word(slot, 0, offset, std::min<uint64_t>(4, remaining_size));
        for (int p = 1; p < nb_ports; ++p)
        {
            int id = rob_next[p];
            auto &entry = rob[p][id];
            entry = VlsuRobEntry();
            entry.port = p;
            entry.rob_id = id;
            entry.allocated = entry.valid = entry.dummy = true;
            entry.ready_cycle = vu.iss.clock.get_cycles() + 1;
            rob_next[p] = (id + 1) % rob[p].size();
            rob_count[p]++;
            rob_available[p]--;
            rob_allocation_cycle[p] = vu.iss.clock.get_cycles();

        }
        request_spills[0].push_back({&word->req, vu.iss.clock.get_cycles() + 1});
        burst_issued(&word->req, 0);
        return;
    }
    if (allocating_burst == nullptr)
    {
        // Decide first; reservation starts on the following clock edge.
        if (reqs_free.empty())
        {
            reqs.emplace_back();
            reqs_free.push_back(&reqs.back());
        }
        auto *parent = reqs_free.back();
        reqs_free.pop_back();
        parent->slot = &slot;
        parent->offset = pending_size - remaining_size;
        parent->address = pending_addr + parent->offset;
        int count = std::max(1, std::min(spatz_max_burst_words, int(remaining_size / 4)));
        parent->words.assign(count, nullptr);
        parent->req.prepare();
        parent->req.parent = &parent->req;
        parent->req.initiator = parent;
        parent->req.set_is_write(false);
        parent->req.set_addr(parent->address);
        parent->req.set_size(std::min<uint64_t>(count * 4, remaining_size));
        parent->req.set_data(nullptr);
        parent->req.burst_id = rob_next[0];
        allocating_burst = parent;
        std::fill(reserved_rows.begin(), reserved_rows.end(), 0);

        return;
    }

    auto *parent = allocating_burst;
    int count = parent->words.size();
    int rows = (count + nb_ports - 1) / nb_ports;
    bool reserved = std::all_of(reserved_rows.begin(), reserved_rows.end(),
                                [rows](int n) { return n == rows; });
    if (!reserved)
    {
        bool block = rows > 1 && count == spatz_max_burst_words;
        for (int p = 0; p < nb_ports; ++p)
            block &= reserved_rows[p] == 0 && rob_available[p] >= rows;
        for (int p = 0; p < nb_ports; ++p)
        {
            int n = block ? rows : 1;
            while (n-- && reserved_rows[p] < rows && rob_available[p] > 0)
            {
                int k = reserved_rows[p] * nb_ports + p;
                if (k < count)
                {
                    uint64_t offset = parent->offset + 4 * k;
                    parent->words[k] = allocate_word(slot, p, offset,
                                                     std::min<uint64_t>(4, pending_size - offset));
                }
                else
                {
                    int id = rob_next[p];
                    auto &entry = rob[p][id];
                    entry = VlsuRobEntry();
                    entry.port = p;
                    entry.rob_id = id;
                    entry.allocated = entry.valid = entry.dummy = true;
                    entry.ready_cycle = vu.iss.clock.get_cycles() + 1;
                    rob_next[p] = (id + 1) % rob[p].size();
                    rob_count[p]++;
                    rob_available[p]--;
                    rob_allocation_cycle[p] = vu.iss.clock.get_cycles();

                }
                reserved_rows[p]++;
            }
        }

        return;
    }
    if (request_spills[0].size() == 2 || spill_block_cycle[0] == vu.iss.clock.get_cycles())
        return;
    // A one-word remainder uses the narrow path but still advances every lane.
    vp::IoReq *request = count == 1 ? &parent->words[0]->req : &parent->req;
    request_spills[0].push_back({request, vu.iss.clock.get_cycles() + 1});
    burst_issued(request, 0);
    allocating_burst = nullptr;
    if (count == 1)
        reqs_free.push_back(parent);
}

void VuLsu::drain_spills()
{
    auto cycle = vu.iss.clock.get_cycles();
    for (int p = 0; p < nb_ports; ++p)
    {
        auto &spill = request_spills[p];
        if (port_stalled[p] || spill.empty() || spill.front().ready_cycle > cycle ||
            port_issue_cycle[p] == cycle)
            continue;
        auto *req = spill.front().request;
        auto status = ports[p].req(req);
        if (status == vp::IO_REQ_DENIED)
        {
            port_stalled[p] = true;
            denied_reqs[p] = req;
            continue;
        }
        if (spill.size() == 2)
            spill_block_cycle[p] = cycle;
        spill.pop_front();
        port_issue_cycle[p] = cycle;
        if (req->get_is_write())
            last_store_issue_cycle = cycle;
        if (status == vp::IO_REQ_DONE)
            handle_done(req);
    }
}
