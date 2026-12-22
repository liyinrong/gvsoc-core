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
 * Authors: Germain Haugou (germain.haugou@gmail.com)
 */

#pragma once

#include <deque>
#include <functional>
#include <queue>
#include <cpu/iss_v2/include/types.hpp>
#include <cpu/iss_v2/include/stats/insn_duration.hpp>
#include <vp/clock/clock_event.hpp>
#include <vp/register.hpp>

class Vu;
class IssWrapper;
class PendingInsn;

#define ISS_INSN_FLAGS_VECTOR (1<< 0)

class PendingInsn
{
public:
    InsnEntry *entry;
    uint64_t timestamp;
    uint64_t reg;
    uint64_t reg_2;
    uint64_t reg_3;
    bool valid;
    bool done;
    int id;
    bool in_can_be_chained;
    bool out_can_be_chained;
    int nb_bytes_done;
    // In-order prefix of nb_bytes_done: the largest byte count whose elements
    // are all already committed. Compute chunks commit in order so it tracks
    // nb_bytes_done there; a VLSU producer overwrites it with the frontier
    // over its out-of-order bursts, so a chained consumer never trails into an
    // element whose response is still in flight.
    int nb_bytes_contig;
    float chaining_factor;
    float out_chaining_factor;
    int8_t inreg0_index;
    int8_t inreg1_index;
    int8_t inreg2_index;
    // Cycle at which the owning block really started executing this
    // instruction (not when it was enqueued/queued). -1 until then. Used to
    // measure per-label execution duration up to Vu::insn_end.
    int64_t exec_start_cycle;
    // FPU pipeline depth of this instruction (cycles between an operand
    // word entering the unit and its result word being written), derived
    // at issue time from the fpu_lat_class and the effective element
    // width. Dependent instructions trail this many extra cycles behind
    // (chaining gate) and the scoreboard entry is released this many
    // cycles after the last chunk, without blocking the issue of the
    // next instruction in the block.
    int pipeline_latency;
    // Cycle at which the last chunk of this instruction was executed
    // (all bytes committed), -1 while still executing. Used by the
    // chaining gate to time the consumer's trailing chunks against the
    // producer's pipeline drain instead of its scoreboard release.
    int64_t commit_done_cycle;
    // Earliest cycle at which this instruction may execute its next chunk,
    // accumulated from the pipeline drain of its (possibly already
    // released) input dependencies. Carried on the consumer because the
    // scoreboard entry of the producer is released before its pipeline has
    // drained (the release also gates WAW/WAR, which the RTL frees
    // per-word).
    int64_t chain_release_cycle;
    // Handler executing the instruction, the full or fast one depending on
    // the variant of the stub which enqueued it
    iss_reg_t (*handler)(Iss *, iss_insn_t *, iss_reg_t);
#if defined(CONFIG_GVSOC_ISS_USE_SPATZ)
    // Result words this instruction still owes the VRF. The RTL keeps an
    // instruction's ID in running_insn_q while its write-back is still in
    // flight (spatz_controller.sv, vfu_rsp_pending_q), so the slot must
    // stay allocated until this reaches zero. A VLSU response releases its ID directly
    // (vlsu_rsp_valid_i): a load occupies no write pipeline of its own.
    int vrf_writes_pending = 0;
    // Words this instruction has already written, used for the narrowing and
    // widening cadence: their credit only fires every second word
    // (spatz_controller.sv, wrote_result_d and wrote_result_narrowing_q).
    int vrf_words_written = 0;
#if defined(CONFIG_GVSOC_ISS_VLSU_V2)
    // Keep the registered dependency view through the retirement edge.
    int64_t vrf_release_cycle = -1;
    uint64_t vrf_released_deps = 0;
#endif
#endif
};

// Observes the vector unit's activity, e.g. for a performance trace. Each call
// is made in the cycle of the event, and observing never changes the timing.
class VuObserver
{
public:
    virtual ~VuObserver() {}
    // Once per cycle while the unit has an instruction in flight.
    virtual void vu_cycle(int64_t cycle) {}
    // An instruction accepted from the scalar core.
    virtual void vu_offload(int64_t cycle, PendingInsn *insn) {}
    // An instruction handed to a block (Vu::blocks_e), or to none (-1) when the
    // unit executes it itself, like vsetvl.
    virtual void vu_dispatch(int64_t cycle, PendingInsn *insn, int block) {}
    // An instruction finished by its block (-1 as for vu_dispatch).
    virtual void vu_retire(int64_t cycle, PendingInsn *insn, int block) {}
    // A compute block fed one operand word: the elements it holds and the
    // elements a full word holds at the current element width.
    virtual void vu_word(int64_t cycle, int block, int nb_elems, int nb_elems_word) {}
    // A VLSU memory port presented a request.
    virtual void vu_mem_request(int64_t cycle, int port) {}
};

// This represents a generic HW block where vector instructions can be forwarded
class VuBlock : public vp::Block
{
public:
    VuBlock(Block *parent, std::string name) : vp::Block(parent, name) {}
    // False if the block can accept a new instruction
    virtual bool is_full() = 0;
    // Read-only status for observers: whether the block holds an instruction,
    // and the kind of the current one (compute: 0 integer, 1 float; memory:
    // 0 load, 1 store).
    virtual bool busy() { return false; }
    virtual int substate() { return 0; }
    // Enqueue a new instruction to the block
    virtual void enqueue_insn(PendingInsn *pending_insn) = 0;
    // Initialize ISA decoding tree. Used to attach special handlers to instructions
    virtual void isa_init() {}
};

// Generic block for computation. Used for FPU and sliding to dispatch instructions in parallel
// and assign cost based on vector length, number of lanes and lmul
class VuCompute : public VuBlock
{
public:
    VuCompute(Vu &vu, std::string name);
    void reset(bool active) override;
    bool is_full() override;
    void enqueue_insn(PendingInsn *pending_insn) override;
    bool busy() override { return !this->insns.empty() || !this->draining.empty() ||
        !this->offloads.empty(); }
    int substate() override { return this->last_unit_class == 0 ? 1 : 0; }
    // The instruction waiting to start or executing, NULL if none.
    PendingInsn *head() { return this->insns.empty() ? nullptr : this->insns.front(); }

    // Scalar operations a core offloads to this block (Snitch-Spatz M and F
    // instructions, one element each) issue in order with the vector
    // instructions: after those accepted before them have issued all their
    // elements, at the earliest the cycle after their own accept, and on a
    // datapath switch once the other unit has drained, as a vector
    // instruction does. `started` gets the issue cycle; `drain` is how long
    // the unit then counts as busy for a later switch.
    void offload_push(int unit_class, int drain, std::function<void(int64_t)> started);

private:
    // Handler for internal FSM
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);

    Vu &vu;
    // Used for this block system traces
    vp::Trace trace;
    // Event for active state
    vp::Trace event_active;
    // Event for PC of instruction being processed
    vp::Trace event_pc;
    // Event for label of instruction being processed
    vp::Trace event_label;
    // Clock event used for scheduling FSM handler when at least one instruction has to be processed
    vp::ClockEvent fsm_event;
    // Queue of pending instructions to be processed by this block
    // The block process them in-order
    std::queue<PendingInsn *> insns;
    // Instructions whose chunks have all been executed but which are still
    // draining through the FPU pipeline (plus their completion latency).
    // They do not block the issue of the next instruction; their
    // scoreboard entry is released once their timestamp has passed.
    std::vector<PendingInsn *> draining;
#ifdef CONFIG_GVSOC_ISS_USE_SPATZ
    // Cycle at which the operation queue last held a full two entries. A full
    // spill_register keeps its ready low through the cycle it drains
    // (spill_register_flushable.sv: b_fill = a_drain && !ready_i), so the
    // credit only comes back the cycle after.
    int64_t operation_full_cycle = -1;
    // Upstream spatz_vfu.sv: a reduction starts only once the FPU is idle
    // (Reduction_Wait on is_fpu_busy), and the VFU pops it, so the next
    // instruction can start, only on reduction_done at its writeback.
    PendingInsn *reduction_running = nullptr;
    int64_t reduction_done_cycle = -1;
    bool reduction_blocks(PendingInsn *pending_insn, iss_insn_t *insn);
    // Result words already executed but not yet presented to the VRF. The VFU
    // has one write port writing one word per cycle, and releases a result
    // only once that port can take it (spatz_vfu.sv, normal_result_ready
    // requires vrf_wvalid_i), so the queue drains strictly in order and
    // at most once per cycle. This is the existing result pipeline seen by the
    // scoreboard, not a hardware FIFO added by TeraNoC: it only delays the
    // per-cycle write credit the consumers of the instruction read.
    struct Writeback
    {
        PendingInsn *insn;
        int64_t ready_cycle;
    };
    std::deque<Writeback> writebacks;
#endif
    // When the instruction is chained, this indicates the minimum cyclestamp where the instruction
    // can finished, based on operation duration.
    int64_t end_cyclestamp;
    int total_size;
    int vstart;
    int vend;
    // Which unit class (0: FPU, 1: IPU) executed the previous instruction,
    // used to model the datapath switch drain. -1 until the first one.
    int last_unit_class;
    // Cycle until which each unit class drains the pipeline of its last
    // instruction. A datapath switch must wait for the departing unit to
    // drain before the incoming instruction can start.
    int64_t unit_busy_until[2];
    // Cycle at which the unit can take the next chunk, after a chunk which
    // needed several passes
    int64_t next_chunk_cycle;
    // Instruction already charged with the switch drain, so that it is
    // applied only once
    PendingInsn *switch_charged;
    struct OffloadOp
    {
        uint64_t ticket;    // Vu::vfu_accepted at accept: the instructions ahead
        int unit_class;
        int drain;
        int64_t accept;
        std::function<void(int64_t)> started;
    };
    std::deque<OffloadOp> offloads;
    // Instructions which issued all their elements (compared to the tickets)
    uint64_t nb_issued;
    // Issues the head offload if it is due; true if it took or holds this
    // cycle's issue slot.
    bool offload_issue(int64_t now);
};

class VuLsuPendingInsn
{
public:
    // Cycle at which the instruction entered the block queue. Used to
    // discount the dispatch latency already absorbed while waiting
    // behind the previous instruction's request stream.
    int64_t enqueue_cycle = 0;
public:
    PendingInsn *insn;
    // Number of pending bursts. This is used to detect when the instruction is fully done.
    int nb_pending_bursts;
    // Used by some blocks to flag the termination
    bool done;

    // Contiguous-frontier bookkeeping for chaining. A load's bursts retire out
    // of order across the ports, so the byte counter can run past bytes whose
    // neighbours are still in flight. done_ranges holds the committed
    // [start, end) byte ranges relative to base_vstart; contig_bytes is the
    // in-order prefix that is actually present in the register file.
    int base_vstart = 0;
    int contig_bytes = 0;
    struct DoneRange { int start; int end; };
    std::vector<DoneRange> done_ranges;
    // A store instruction does not retire on its own last acknowledgement: the
    // RTL makes it wait for every store in flight to drain, and one edge past
    // the final one (spatz_vlsu.sv: stores_drained gates commit_insn_complete
    // for stores and deasserts the cycle after the last ack).
    bool is_store = false;
    // Bytes each lane must still pass to the VRF spill for this instruction.
    std::vector<int> lane_remaining;
};

#if defined(CONFIG_GVSOC_ISS_USE_SPATZ)

#if defined(CONFIG_GVSOC_ISS_VLSU_V2)

// Largest number of bytes a single VLSU request can carry. A request never
// spans more than one lane word, and the widest lane the model supports is
// 8 bytes; the per-request masking buffers are sized from this.
#define VLSU_MAX_REQ_SIZE 8


// Block processing load/store vector instructions, io_v2 variant.
//
// Functionally mirrors the v1 ``VuLsu`` (same FSM, same instruction handling)
// but talks to the TCDM through master ports built on ``vp/itf/io_v2.hpp``:
// status codes are ``IO_REQ_DONE``/``GRANTED``/``DENIED``, error reporting
// rides on the response status (``IO_RESP_OK``/``IO_RESP_INVALID``), and the
// retry/resp callbacks are mandatory (passed at port construction time).
//
// All three downstream forms are supported, so the VLSU ports can face a
// deny/retry arbiter such as ``interco.log_ico_v2``:
//   - DONE: completion is scheduled ``get_full_latency()`` cycles later
//     through the delayed-bursts priority queue.
//   - GRANTED: completion arrives through the resp() callback.
//   - DENIED: the request is parked on its port and re-issued synchronously
//     inside the retry() callback (mandatory io_v2 contract — the log ico
//     keeps its accept window open only for the duration of the retry call).
//     Only the denied port stalls; the other ports keep streaming.
class VuLsu : public VuBlock
{
public:

    void reset(bool active) override;
    void start() override;
    VuLsu(Vu &vu, Iss &iss);
    bool is_full() override;
    void enqueue_insn(PendingInsn *pending_insn) override;
    void isa_init() override;
    bool busy() override { return this->nb_pending_insn.get() != 0; }
    int substate() override { return this->pending_is_write; }
    // Reorder-buffer view per memory port: entries allocated, and capacity.
    int nb_mem_ports() const { return this->nb_ports; }
    int rob_occupancy(int port) const { return this->rob_count[port]; }
    int rob_capacity(int port) const { return (int)this->rob[port].size(); }

private:
    // Whether the request side of the VLSU has handed the on-going operation
    // over. The RTL releases it when the memory side has finished every port
    // and no write is pending (spatz_vlsu.sv, queue_control). This allows
    // the next instruction in while the current one is being committed.
    bool request_released();
    // Handler for internal FSM
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);
    static void handle_insn_load(VuLsu *vlsu, iss_insn_t *insn);
    static void handle_insn_store(VuLsu *vlsu, iss_insn_t *insn);
    static void handle_insn_load_strided(VuLsu *vlsu, iss_insn_t *insn);
    static void handle_insn_store_strided(VuLsu *vlsu, iss_insn_t *insn);
    static void handle_insn_load_indexed(VuLsu *vlsu, iss_insn_t *insn);
    static void handle_insn_store_indexed(VuLsu *vlsu, iss_insn_t *insn);

    void handle_access(iss_insn_t *insn, bool is_write, int reg, bool do_stride=false, iss_reg_t stride=0, int reg_indexed=-1);

    // io_v2 master callbacks — pure ready/valid signal (no request) on retry,
    // and response notification on resp.
    static void port_retry_muxed(vp::Block *__this, int id, vp::IoRetryChannel);
    static vp::IoRespAck port_resp_muxed(vp::Block *__this, vp::IoReq *req, int id);

    // Called when a request has been accepted with DONE: either complete it
    // now or push it to the delayed-bursts queue for get_full_latency()
    // cycles.
    void handle_done(vp::IoReq *req);
    // Record a response in its private ROB buffer. Commit is clocked separately. ``resp_port`` is the port the
    // response came in on, which for a burst beat is the lane it belongs to.
    void burst_done(vp::IoReq *req, int resp_port = -1);
    // Record a committed [start, end) byte range and advance the instruction's
    // contiguous frontier over the in-order prefix.
    void commit_range(VuLsuPendingInsn &slot, int start, int end);

    // Number of instruction that can be enqueued at the same time
    static constexpr int queue_size = 4;

    Vu &vu;
    vp::Trace trace;
    vp::Trace event_active;
    std::vector<vp::Trace> event_addr;
    std::vector<vp::Trace> event_size;
    std::vector<vp::Trace> event_is_write;
    vp::Trace event_queue;
    vp::Trace event_pc;
    vp::Event event_label;
    vp::ClockEvent fsm_event;
    std::vector<VuLsuPendingInsn> insns;
    iss_addr_t pending_addr;
    iss_addr_t pending_size;
    bool pending_is_write;
    uint8_t *pending_velem;
    // pending_velem at the first request of the on-going access, i.e. the base of the
    // vector register group. Tells how far into the group a request reads.
    uint8_t *pending_velem_base;
    // Stores in flight, across every instruction: the RTL counts them globally
    // and a store instruction only retires once the count has drained.
    int nb_pending_stores = 0;
    // Cycle of the last store acknowledgement, so retirement can wait the extra
    // edge the RTL takes to see the count reach zero.
    int64_t last_store_response_cycle = -1;
    int pending_vreg;
    int insn_first;
    int insn_first_waiting;
    int insn_last;
    vp::Register<uint8_t> nb_pending_insn;
    int nb_waiting_insn;
    // Ports to the TCDM, used by VLSU for vector load and store operations.
    // io_v2 master ports require retry/resp callbacks at construction time;
    // we use the muxed variants so a single pair of callbacks dispatches by
    // port id.
    std::vector<vp::IoMaster> ports;
    // Shared load request carriers. Per-lane ROB occupancy limits outstanding
    // loads; an idle lane must not strand transport storage another lane needs.
    std::vector<vp::Queue *> req_queues;
    // Whole list of requests for all ports
    std::vector<vp::IoReq> requests;
    // Per-port request denied by the downstream and waiting for its retry()
    // signal. A port with a parked request issues nothing else.
    std::vector<vp::IoReq *> denied_reqs;

    // A request built by the issue loop but not handed to its port yet. RTL
    // puts one spill register between the two (spatz_vlsu.sv,
    // i_spatz_mem_req_register). The port's registered output issues the
    // request on the next edge. Two entries deep,
    // and a full spill keeps its ready low through the cycle it drains.
    struct SpillRequest
    {
        vp::IoReq *request;
        // Cycle the registered output makes it eligible, one edge after the
        // request was built.
        int64_t ready_cycle;
    };
    std::vector<std::deque<SpillRequest>> request_spills;
    // Cycle a port's spill last held two entries, so it cannot accept on the
    // edge it drains from that state.
    std::vector<int64_t> spill_block_cycle;
    // Cycle a port's registered output last issued, so it hands over at most
    // one request per edge like the RTL handshake.
    std::vector<int64_t> port_issue_cycle;
    // Hand the head of every port's spill to its port, if the port is free and
    // the request's registered edge has come.
    void drain_spills();
    int nb_ports;
    iss_reg_t stride;
    bool strided;
    // Whether a unit-stride access is issued one element per request because
    // its base address is not aligned on the lane width
    bool single_element;
    // Single-element mode request sequencing. Like on RTL, each port owns
    // full lane-width words of the vector so that two elements sharing a
    // word are issued on the same port on consecutive cycles, instead of
    // conflicting on the same memory bank in the same cycle.
    iss_addr_t se_base_addr;
    uint8_t *se_base_velem;
    int se_base_vstart;
    int se_nb_elems;
    std::vector<int> se_port_count;
    int elem_size;
    int reg_indexed;
    int pending_elem;
    int inst_elem_size;
    // Base of the on-going transfer, fixed for its whole duration: request k
    // of it belongs to port k % nb_ports and carries the k-th word (or the
    // k-th element of a strided or indexed access) counted from this base
    // (spatz_vlsu.sv, gen_mem_req_addr and mem_operation_valid against the
    // port's own counter). Each port derives its requests from the base
    // and its own count, so a blocked port keeps its own words.
    iss_addr_t xfer_addr;
    uint8_t *xfer_velem;
    int xfer_vstart;
    iss_addr_t xfer_size;
    // Number of requests the transfer is cut into
    iss_addr_t xfer_nreq;
    iss_addr_t burst_bytes = 0;
    // Size of the request the port is currently building, taken from its own
    // place in the transfer and not from what is left of a shared cursor
    iss_addr_t req_size;
    int64_t op_timestamp;
    bool prev_is_write;
    // Cycle the on-going operation's last request was built, plus the two
    // edges the RTL takes to register the port counters reaching their maximum
    // and then release the operation spill (spatz_vlsu.sv, queue_control).
    // Until then the request side remains occupied.
    int64_t request_release_cycle = -1;
    // Cycle a store request was last handed to a port. A store still in the
    // output spill keeps the operation from being released, so the release
    // only comes one edge after the last one has left it
    // (spatz_vlsu.sv, write_pending).
    int64_t last_store_issue_cycle = -1;
    // Whether the previous VLSU instruction was an indexed access, used to
    // model the index-fetch startup of back-to-back indexed streams
    bool prev_is_indexed;
    bool started;
    int vstart;
    // The on-going access is masked by v0 (its vm bit is clear). On RTL the
    // mask never suppresses a memory request -- it is applied as a byte
    // strobe on stores (mem_req_strb) and as a write byte enable on the VRF
    // write-back of loads (vrf_req_d.wbe), see spatz_vlsu.sv. The model does
    // the same, so masking costs no cycles and the request stream is
    // identical to the unmasked one.
    bool masked;


    // Ongoing instruction
    int insn_ongoing;

    // Bursts which have been handled synchronously with a delay. They are
    // held here until their delay has elapsed.
    struct DelayedBurst
    {
        vp::IoReq *req;
        uint64_t timestamp;
    };

    struct DelayedBurstCompare
    {
        bool operator()(const DelayedBurst &a, const DelayedBurst &b) const
        {
            return a.timestamp > b.timestamp;
        }
    };

    std::priority_queue<DelayedBurst, std::vector<DelayedBurst>, DelayedBurstCompare> delayed_bursts;

    // One port-zero load burst in flight. A burst is a single request whose
    // window the burst adapter stripes back over the lanes, so it holds a
    // window of entries in every lane's buffer and the beats carry the context
    // that says which entry they belong to. The parent request reaches this
    // slot through its ``initiator``, which the adapter returns on every beat.
    struct VlsuBurst
    {
        // Set while the burst is in flight
        bool allocated = false;
        // Its single request, held out of its port queue until the last beat
        vp::IoReq *req = nullptr;
        // Instruction the burst belongs to
        VuLsuPendingInsn *slot = nullptr;
        // Register file and address the window starts at
        uint8_t *base_velem = nullptr;
        iss_addr_t base_addr = 0;
        int elem_size = 0;
        // Words (the adapter's 32-bit beat) in the window and how many have
        // come back
        int words = 0;
        int returned = 0;
        // Id the adapter echoes back on every beat:
        // (base_id + the lane's beat index) % (the lane's buffer depth)
        int base_id = 0;
        // First reorder buffer id reserved on each lane, and how many of those
        // reserved ids that lane really receives a beat for; the rest are
        // dummies it never fills
        std::vector<int> lane_first;
        std::vector<int> lane_share;
        std::vector<int> reserved_rows;
    };

    // Per-port in-order reorder buffer entry. The request keeps a pointer to
    // its entry in ``initiator`` (io_v2 has no arg stack).
    struct VlsuRobEntry
    {
        // Port and id
        int port = 0;
        int rob_id = 0;

        // If the entry is allocated to a request
        bool allocated = false;

        // If the response is valid
        bool valid = false;

        // Cycle the entry may leave its buffer. A response only marks an
        // entry; the drain is the clocked FSM's, so the data reaches the
        // register file on the edge after the response, and a port pushes one
        // row per edge.
        int64_t ready_cycle = 0;

        // Request itself
        vp::IoReq *req = nullptr;

        // Instruction slot which issued the request
        VuLsuPendingInsn *slot = nullptr;

        // Vector register
        int vreg = 0;

        int elem_size = 0;
        int vstart = 0;
        int size = 0;

        // Loads land in scratch until clocked VRF commit. For masked loads,
        // strb selects which bytes update vrf_dest. Stores snapshot their
        // operand here and pass strb to memory when masked.
        bool masked = false;
        uint8_t *vrf_dest = nullptr;
        // Sized for one request, which never exceeds the lane width.
        uint8_t scratch[VLSU_MAX_REQ_SIZE];
        uint8_t strb[VLSU_MAX_REQ_SIZE];

        // Reserved id a burst never reaches: it carries no request, no beat
        // and no data, it only keeps the lanes' buffers level, like the dummy
        // ids of the RTL reorder buffer (reorder_buffer.sv id_dummy_cnt_i).
        bool dummy = false;
    };

    struct LoadWriteback
    {
        int64_t ready_cycle;
        std::vector<VlsuRobEntry> words;
    };
    // Two spill entries and the coalescing register, owning copies of the
    // response data after the ROB slots are freed.
    std::deque<LoadWriteback> load_writebacks;
    int64_t load_counter_ready_cycle = -1;
    int64_t load_write_cycle = -1;

    // One store operand a lane's buffer holds. The row capture below reads a
    // whole row out of the register file in ONE registered access and slices
    // it across the lanes (spatz_vlsu.sv, rob_wdata[port] =
    // vrf_rdata_i[0][ELEN*port +: ELEN]), so the word a lane carries is its
    // position in the row and not something its own port read.
    struct StoreWord
    {
        // Byte offset in the instruction's data. It is also the word's offset
        // in the address stream, which is what lets the lanes drift apart
        // without a shared pointer going stale.
        iss_addr_t offset;
        // Cycle the registered read makes it available
        int64_t ready_cycle;
        std::vector<uint8_t> data;
    };

    // Reorder buffer
    std::vector<std::vector<VlsuRobEntry>> rob;
    // Stable contexts for stores in flight. Carriers grow on demand: memory
    // latency must not turn the load ROB depth into a store outstanding limit. A store holds no
    // reorder buffer entry across the memory round trip -- the RTL pops it the
    // cycle the request enters the output spill (spatz_vlsu.sv, store
    // rob_pop), so its acknowledgement needs its own carrier. It is also why a store
    // never waits for a free entry: on RTL stores are not allocated in the
    // load reorder buffer at all, they count in a separate, much wider
    // counter (spatz_vlsu.sv, MaxStoreRequestsPerPort and StoreCountWidth).
    std::deque<VlsuRobEntry> store_ctxs;
    std::deque<vp::IoReq> store_requests;
    std::vector<vp::IoReq *> free_store_requests;
    // Next available entry in the ROB for each port
    std::vector<int> rob_next;
    // The first entry in the ROB which is waiting for response for each port
    std::vector<int> rob_first;
    // Number of allocated entries in the ROB for each port
    std::vector<int> rob_count;
    // Credits sampled before this cycle's ROB pops. full_o/id_valid_o in
    // reorder_buffer.sv depend on registered occupancy, not a same-edge pop.
    std::vector<int> rob_available;
    // Store operands read out of the register file but not yet handed to a
    // port, one queue per lane (spatz_vlsu.sv, vrf_re_o[0]).
    std::vector<std::deque<StoreWord>> store_words;
    // Whether the on-going access takes the row-captured store path
    bool buffered_store = false;
    // Its size, how much of it the capture has read, and the address its
    // first byte sits at
    iss_addr_t store_total_size = 0;
    iss_addr_t store_read_size = 0;
    iss_addr_t store_base_addr = 0;
    // Cycle of the last capture, so a row is read at most once per edge, like
    // the single vrf_re_o[0] of the spatz_vlsu store branch
    int64_t store_row_cycle = -1;
    // Read one row of the on-going buffered store into every lane's queue, if
    // all of them have room and the producer committed what it reads
    void read_store_row(VuLsuPendingInsn &slot);
    // Words each lane owns of the on-going ordinary access, how many of them
    // its port has issued, and how many padding ids it still owes
    // (spatz_vlsu.sv, pad_init keeps every lane level with lane 0 that way).
    std::vector<int> lane_share;
    std::vector<int> lane_issued;
    std::vector<int> padding_left;
    // Reserve the ids an ordinary load owes its short lanes
    void pad_lanes();
    // Free the padding dummies sitting at the head of a lane's buffer
    // Drain the reorder buffers from a clocked edge: every entry a response
    // has marked and that is at the head of its port retires, at most one per
    // port and per edge, which is the single row the register file takes.
    void commit_loads();
    // Cycle each port's buffer last moved its head, so the drain stops at one
    // row per edge and per port.
    std::vector<int64_t> rob_pop_cycle;
    // Free ids of one lane's buffer, counting both the words waiting to be
    // issued and the ones already handed over
    int store_room(int port) const;
    // Number of outstanding loads one port's buffer holds (NrOutstandingLoads),
    // which bounds how much of a transfer one burst may cover.
    int nb_outstanding_reqs;

    // Port-zero load bursts (vu/spatz_burst). Everything below is inert while
    // burst_enabled is false: burst_load stays false and no access ever takes
    // the burst path.
    bool burst_enabled;
    // Words (32-bit, the adapter's beat) in one burst window
    int max_burst_words;
    // Alignment a burst base requires: MaxBurstWords*MemDataWidthB of
    // spatz_vlsu.sv, one wide access the burst must not straddle
    iss_addr_t burst_align_bytes;
    // Whether the on-going access takes the port-zero burst path
    bool burst_load;
    // In-flight bursts
    std::vector<VlsuBurst> bursts;
    VlsuBurst *allocating_burst = nullptr;
    bool issue_burst_tail(VuLsuPendingInsn &slot);
    void finish_burst_issue(VuLsuPendingInsn &slot, int size);

    // Issue one port-zero burst covering up to max_burst_words of the on-going
    // access: reserve a whole window in every lane's buffer, then send the
    // single request that carries it. Returns false when the lanes cannot take
    // the window yet.
    bool issue_burst(VuLsuPendingInsn &slot);
    // Deliver one beat of a burst: recover the word and the lane entry it
    // belongs to from the id the adapter stamped on it, and land its data in
    // the register file. Returns the entry the retire walk must start from.
    VlsuRobEntry *burst_beat(VlsuBurst *burst, vp::IoReq *req, int lane);
    // Whether a request carries a burst in initiator rather than the reorder
    // buffer entry of an ordinary access. The bursts live in an array of this
    // block and the entries in the buffers', so the value tells which it is --
    // without reading it, since one of the two is not an entry at all.
    bool is_burst_request(vp::IoReq *req);
    // Store requests carry their own context, independent of the load ROB.
    bool is_store_ctx(vp::IoReq *req);
    // Complete one store request. The store released its reorder buffer entry
    // when the request entered the output spill, so no lane's buffer waits for
    // this response: it only carries the instruction's burst count and the
    // global store count, and returns the request to its port pool.
    void store_done(vp::IoReq *req, VlsuRobEntry *ctx);
};

#else

// Block processing load/store vector instructions
class VuLsu : public VuBlock
{
public:

    void reset(bool active) override;
    void start() override;
    VuLsu(Vu &vu, Iss &iss);
    bool is_full() override { return this->nb_pending_insn.get() == VuLsu::queue_size; }
    void enqueue_insn(PendingInsn *pending_insn) override;
    void isa_init() override;

private:
    // Handler for internal FSM
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);
    // Handler called when a load instruction starts to be processed, in order to initialize the FSM
    // for a read burst
    static void handle_insn_load(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when a write instruction starts to be processed, in order to initialize the FSM
    // for a write burst
    static void handle_insn_store(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when a stride load instruction starts to be processed, in order to initialize
    // the FSM for a read burst
    static void handle_insn_load_strided(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when a strided write instruction starts to be processed, in order to
    // initialize the FSM for a write burst
    static void handle_insn_store_strided(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when an indexed load instruction starts to be processed, in order to initialize
    // the FSM for a read burst
    static void handle_insn_load_indexed(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when an indexed write instruction starts to be processed, in order to
    // initialize the FSM for a write burst
    static void handle_insn_store_indexed(VuLsu *vlsu, iss_insn_t *insn);

    void handle_access(iss_insn_t *insn, bool is_write, int reg, bool do_stride=false, iss_reg_t stride=0, int reg_indexed=-1);

    // Handler for asynchronous burst grants
    static void data_grant(vp::Block *__this, vp::IoReq *req);
    // Handler for asynchronous burst responses
    static void data_response(vp::Block *__this, vp::IoReq *req);

    // Number of instruction that can be enqueued at the same time
    static constexpr int queue_size = 4;

    Vu &vu;
    vp::Trace trace;
    // Event for active state
    vp::Trace event_active;
    // Event for address of current AXI burst
    std::vector<vp::Trace> event_addr;
    // Event for size of current AXI burst
    std::vector<vp::Trace> event_size;
    // Event for write or read opcode of current AXI burst
    std::vector<vp::Trace> event_is_write;
    // Event for PC of enqueued instructions
    vp::Trace event_queue;
    // Event for PC of instruction being processed
    vp::Trace event_pc;
    // Event for label of instruction being processed
    vp::Event event_label;
    // Clock event used for scheduling FSM handler when at least one instruction has to be processed
    vp::ClockEvent fsm_event;
    // Queue of pending instructions to be processed by this block
    // The block process them in-order
    std::vector<VuLsuPendingInsn> insns;
    // Address of the next burst to be sent
    iss_addr_t pending_addr;
    // Remaining size of the current load/store operation
    iss_addr_t pending_size;
    // Write or read of the current load/store operation
    bool pending_is_write;
    // Pointer to vector register file where next burst should read or written
    uint8_t *pending_velem;
    // Thsi indicates the vector register involved in the load/sotre operation.
    // Used for vector chaining to commit elements to correct register.
    int pending_vreg;
    // First valid instruction in the queue.
    int insn_first;
    // First valid instruction in the queue waiting to be started
    int insn_first_waiting;
    // Index in the queue where the next instruction should be pushed.
    int insn_last;
    // Number of enqueued instructions
    vp::Register<uint8_t> nb_pending_insn;
    // Number of instructions waiting to be started
    int nb_waiting_insn;
    // Ports to the TCDM, used by VLSU for vector load and store operations
    std::vector<vp::IoMaster> ports;
    // Queues of requests. Each port has its own queue to model limited oustanding requests
    std::vector<vp::Queue *> req_queues;
    // Whole list of requests for all ports
    std::vector<vp::IoReq> requests;
    // Number of TCDM ports
    int nb_ports;
    iss_reg_t stride;
    bool strided;
    // Whether a unit-stride access is issued one element per request because
    // its base address is not aligned on the lane width
    bool single_element;
    // Single-element mode request sequencing. Like on RTL, each port owns
    // full lane-width words of the vector so that two elements sharing a
    // word are issued on the same port on consecutive cycles, instead of
    // conflicting on the same memory bank in the same cycle.
    iss_addr_t se_base_addr;
    uint8_t *se_base_velem;
    int se_base_vstart;
    int se_nb_elems;
    std::vector<int> se_port_count;
    int elem_size;
    int reg_indexed;
    int pending_elem;
    int inst_elem_size;
    int64_t op_timestamp;
    bool prev_is_write;
    // Whether the previous VLSU instruction was an indexed access, used to
    // model the index-fetch startup of back-to-back indexed streams
    bool prev_is_indexed;
    bool started;
    int vstart;
    // Instruction currently active in the VLSU. pending_insn->timestamp is reused across phases:
    // 1. as an enqueue-cycle guard, 2. as the request issuing start time after instruction latency, 
    // and 3. for memory-response/retirement timing. Keeping this index separate from insn_first_waiting 
    // makes the phase explicit and prevents queued instructions from consuming their instruction latency 
    // before they become active.
    int insn_ongoing;
    
    // True if one burst was not granted. Once it is true, the block can not send any burst
    // anymore until the last one is granted
    bool stalled;

    // Bursts which have been handled synchronously with a delay. There are hold here until their
    // delay has elapsed
    struct DelayedBurst
    {
        vp::IoReq *req;
        uint64_t timestamp;
    };

    struct DelayedBurstCompare
    {
        bool operator()(const DelayedBurst &a, const DelayedBurst &b) const
        {
            return a.timestamp > b.timestamp;
        }
    };

    std::priority_queue<DelayedBurst, std::vector<DelayedBurst>, DelayedBurstCompare> delayed_bursts;

    // Reorder Buffer for mempool configuration
    struct VlsuRobEntry
    {
        // Port and id
        int port = 0;
        int rob_id = 0;

        // If the entry is allocated to a request
        bool allocated = false;

        // If the response is valid
        bool valid = false;

        // Request itself
        vp::IoReq *req = nullptr;

        // Instruction slot issued the request
        VuLsuPendingInsn *slot = nullptr;

        // Vector register
        int vreg = 0;

        int elem_size = 0;
        int vstart = 0;
        int size = 0;
    };

    // Reorder buffer
    std::vector<std::vector<VlsuRobEntry>> rob;
    // Next available entry in the ROB for each port
    std::vector<int> rob_next;
    // The first entry in the ROB which is waiting for response for each port
    std::vector<int> rob_first;
    // Number of allocated entries in the ROB for each port
    std::vector<int> rob_count;
};

#endif // CONFIG_GVSOC_ISS_VLSU_V2

#else

#if defined(CONFIG_GVSOC_ISS_VLSU_V2)

// One memory burst of the Ara VLSU, io_v2 variant. The request is the first field so that the
// request coming back in the response callback can be cast to its burst.
struct VuLsuBurst
{
    vp::IoReq req;
    // Instruction slot the burst belongs to, to account its end
    VuLsuPendingInsn *slot;
};

// Block processing load/store vector instructions, io_v2 variant.
//
// Same FSM and instruction handling as the v1 ``VuLsu``, but the bursts go through the VLSU
// own io_v2 master port (``vlsu``) instead of the scalar LSU port:
//   - DONE: the burst ends ``get_full_latency()`` cycles later, through the delayed bursts queue.
//   - GRANTED: the burst ends when its response comes back.
//   - DENIED: the burst is kept and the block stops sending bursts. The burst is sent again
//     inside the retry() callback, as the io_v2 protocol requires.
class VuLsu : public VuBlock
{
public:

    void reset(bool active) override;
    VuLsu(Vu &vu, Iss &iss);
    bool is_full() override { return this->nb_pending_insn.get() == VuLsu::queue_size; }
    void enqueue_insn(PendingInsn *pending_insn) override;
    void isa_init() override;

private:
    // Handler for internal FSM
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);
    // Handler called when a load instruction starts to be processed, in order to initialize the FSM
    // for a read burst
    static void handle_insn_load(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when a write instruction starts to be processed, in order to initialize the FSM
    // for a write burst
    static void handle_insn_store(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when the port can accept the denied burst again
    static void data_retry(vp::Block *__this, vp::IoRetryChannel channel);
    // Handler for asynchronous burst responses
    static vp::IoRespAck data_response(vp::Block *__this, vp::IoReq *req);
    // Handles the status returned when a burst is sent
    void handle_burst_status(vp::IoReq *req, vp::IoReqStatus status);
    void handle_burst_end(vp::IoReq *req);

    // Number of bursts which can be sent at the same time
    static constexpr int nb_burst = 8;
    // Number of instruction that can be enqueued at the same time
    static constexpr int queue_size = 4;

    Vu &vu;
    vp::Trace trace;
    // Event for active state
    vp::Trace event_active;
    // Event for address of current AXI burst
    vp::Trace event_addr;
    // Event for size of current AXI burst
    vp::Trace event_size;
    // Event for write or read opcode of current AXI burst
    vp::Trace event_is_write;
    // Event for PC of enqueued instructions
    vp::Trace event_queue;
    // Event for PC of instruction being processed
    vp::Trace event_pc;
    // Event for label of instruction being processed
    vp::Event event_label;
    // Clock event used for scheduling FSM handler when at least one instruction has to be processed
    vp::ClockEvent fsm_event;
    // Queue of pending instructions to be processed by this block
    // The block process them in-order
    std::vector<VuLsuPendingInsn> insns;
    // Address of the next burst to be sent
    iss_addr_t pending_addr;
    // Remaining size of the current load/store operation
    iss_addr_t pending_size;
    // Write or read of the current load/store operation
    bool pending_is_write;
    // Pointer to vector register file where next burst should read or written
    uint8_t *pending_velem;
    // Bursts, and the queue of the available ones
    VuLsuBurst bursts[VuLsu::nb_burst];
    std::queue<vp::IoReq *> free_bursts;
    // Memory interface for load/store bursts
    vp::IoMaster io_itf{&VuLsu::data_retry, &VuLsu::data_response};
    // Burst which was denied, sent again when the port fires retry(). No other burst is sent
    // while it is set.
    vp::IoReq *denied_burst;
    // Bursts which have been handled synchronously with a delay. There are hold here until their
    // delay has elapsed
    std::queue<vp::IoReq *> delayed_bursts;
    // Timestamps where burst in delayed_bursts can be released
    std::queue<int64_t> delayed_bursts_timestamps;
    // First valid instruction in the queue.
    int insn_first;
    // First valid instruction in the queue waiting to be started
    int insn_first_waiting;
    // Index in the queue where the next instruction should be pushed.
    int insn_last;
    // Number of enqueued instructions
    vp::Register<uint8_t> nb_pending_insn;
    // Number of instructions waiting to be started
    int nb_waiting_insn;
    int elem_size;
    int vstart;
};

#else

// Block processing load/store vector instructions
class VuLsu : public VuBlock
{
public:

    void reset(bool active) override;
    VuLsu(Vu &vu, Iss &iss);
    bool is_full() override { return this->nb_pending_insn.get() == VuLsu::queue_size; }
    void enqueue_insn(PendingInsn *pending_insn) override;
    void isa_init() override;

private:
    // Handler for internal FSM
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);
    // Handler called when a load instruction starts to be processed, in order to initialize the FSM
    // for a read burst
    static void handle_insn_load(VuLsu *vlsu, iss_insn_t *insn);
    // Handler called when a write instruction starts to be processed, in order to initialize the FSM
    // for a write burst
    static void handle_insn_store(VuLsu *vlsu, iss_insn_t *insn);
    // Handler for asynchronous burst grants
    static void data_grant(vp::Block *__this, vp::IoReq *req);
    // Handler for asynchronous burst responses
    static void data_response(vp::Block *__this, vp::IoReq *req);
    void handle_burst_end(vp::IoReq *req);

    // Number of bursts which can be sent at the same time
    static constexpr int nb_burst = 8;
    // Number of instruction that can be enqueued at the same time
    static constexpr int queue_size = 4;

    Vu &vu;
    vp::Trace trace;
    // Event for active state
    vp::Trace event_active;
    // Event for address of current AXI burst
    vp::Trace event_addr;
    // Event for size of current AXI burst
    vp::Trace event_size;
    // Event for write or read opcode of current AXI burst
    vp::Trace event_is_write;
    // Event for PC of enqueued instructions
    vp::Trace event_queue;
    // Event for PC of instruction being processed
    vp::Trace event_pc;
    // Event for label of instruction being processed
    vp::Event event_label;
    // Clock event used for scheduling FSM handler when at least one instruction has to be processed
    vp::ClockEvent fsm_event;
    // Queue of pending instructions to be processed by this block
    // The block process them in-order
    std::vector<VuLsuPendingInsn> insns;
    // Address of the next burst to be sent
    iss_addr_t pending_addr;
    // Remaining size of the current load/store operation
    iss_addr_t pending_size;
    // Write or read of the current load/store operation
    bool pending_is_write;
    // Pointer to vector register file where next burst should read or written
    uint8_t *pending_velem;
    // Queue of available bursts for load/store
    std::queue<vp::IoReq *> free_bursts;
    // Memory interface for load/store bursts
    vp::IoMaster io_itf;
    // True if one burst was not granted. Once it is true, the block can not send any burst
    // anymore until the last one is granted
    bool stalled;
    // Bursts which have been handled synchronously with a delay. There are hold here until their
    // delay has elapsed
    std::queue<vp::IoReq *> delayed_bursts;
    // Timestamps where burst in delayed_bursts can be released
    std::queue<int64_t> delayed_bursts_timestamps;
    // First valid instruction in the queue.
    int insn_first;
    // First valid instruction in the queue waiting to be started
    int insn_first_waiting;
    // Index in the queue where the next instruction should be pushed.
    int insn_last;
    // Number of enqueued instructions
    vp::Register<uint8_t> nb_pending_insn;
    // Number of instructions waiting to be started
    int nb_waiting_insn;
    int elem_size;
    int vstart;

    // Instruction currently active in the VLSU. It is either waiting for its instruction latency to elapse 
    // or already actively issuing memory requests. This is kept separate from insn_first_waiting for the following reason. 
    // pending_insn->timestamp has multiple purposes:
    // 1. At the instruction enqueue time, it is set to (enqueue cycle + 1) to avoid starting to execute the instruction immediately in the same cycle;
    // 2. At the instruction execution start, it is set to (current cycle + instruction latency), to prevent the instruction from issuing memory requests before its instruction latency elapses;
    // 3. During the instruction execution, it is used to track the synchronous memory access latency (current cycle + request latency) and instruction retirement time.
    // In order to distinguish between the first two cases in the FSM, and ensure that instruction latency is only modeled once,
    // we seperate index insn_ongoing (with timestamp of purpose 2 or 3) from insn_first_waiting (with timestamp of purpose 1).
    // This also prevents the younger instructions waiting in the queue from consuming its latency while the older instruction is still active.
    int insn_ongoing;
};

#endif // CONFIG_GVSOC_ISS_VLSU_V2

#endif

// Vu top block
class Vu : public vp::Block
{
    friend class VuCompute;
    friend class VuLsu;

public:
    // List of sub-blocks processing instructions
    typedef enum
    {
        vlsu_id,
        vfpu_id,
        vslide_id,
        nb_blocks
    } blocks_e;

    Vu(Iss &iss);

    void reset(bool reset);
    // Called by ISS to initialize vector instructions in the ISA decoding tree to attach needed
    // handlers
    void isa_init();
    // Called by sub-blocks to notify the end of processing of an instruction. The instruction
    // The instruction handler is called, the instruction is removed ffrom the sequencer, and the
    // registers involved is updated
    void insn_end(PendingInsn *insn);
    void insn_commit(PendingInsn *pending_insn, int nb_elems);
    bool insn_ready(PendingInsn *insn);
    // Same, but for an instruction about to read the elements up to next_read, rather
    // than the chunk after the ones it already processed. A store reads the register
    // file once per request, so it is checked request by request.
    bool insn_ready(PendingInsn *insn, int next_read, bool check_output = true);
#if defined(CONFIG_GVSOC_ISS_USE_SPATZ)
    // Roll the per-cycle VRF write credit over to a new cycle. Called by every
    // accessor so that a cycle in which nothing touches the VRF still decays
    // the credit to zero.
    void vrf_tick();
#if defined(CONFIG_GVSOC_ISS_VLSU_V2)
    bool vrf_ready(PendingInsn *insn);
#endif
    // Register that an instruction presents a result word to the VRF this
    // cycle. The RTL registers the pulse, so it is what its consumers see on
    // the next cycle (spatz_controller.sv, wrote_result_q).
    void vrf_write(PendingInsn *insn, bool pulse = true);
#endif
    // Called by the ISS to offload an instruction to vu. The instruction is pushed to the queue
    // of pending instruction, analyzed, and push to a processing block for executing once
    // dependencies are resolved. Can be called only when queue is not full.
    void insn_enqueue(InsnEntry *insn, iss_reg_t (*handler)(Iss *, iss_insn_t *, iss_reg_t));
    // Return true when queue if full and vu can not accept new instructions
    bool queue_is_full() { return this->queue_full.get(); }
    // Spatz's controller holds an instruction its unit cannot take yet (its
    // one-entry input buffer): it then refuses every offload behind it.
    bool dispatch_buffer_held() { return !this->stalled_insns.empty(); }
    // Vector instructions accepted for the VFU so far (offload tickets).
    uint64_t vfu_accepted = 0;
    bool queue_is_empty() { return this->nb_pending_insn == 0; }

    // Activity observer (see VuObserver), NULL when nobody observes.
    VuObserver *observer = nullptr;
    // Read-only views for observers.
    int pending_count() { return this->nb_pending_insn.get(); }
    VuBlock *get_block(int id) { return this->blocks[id]; }
    // Offloads a scalar operation to the VFU (see VuCompute::offload_push).
    void offload_push(int unit_class, int drain, std::function<void(int64_t)> started);
    // The block the oldest undispatched instruction waits for, -1 if none waits.
    int stalled_block();
    // Whether an instruction still waits for an older one's result.
    bool has_input_deps(PendingInsn *insn) { return this->insns_in_deps[insn->id] != 0; }
    // Whether a dispatched instruction is unfinished.
    bool executing();
    // Return the CVA6 register value associated to the instruction being executed
    inline uint64_t current_insn_reg_get() { return current_insn_reg; }
    inline uint64_t current_insn_reg_2_get() { return current_insn_reg_2; }

    void dump_regs_to_trace(iss_insn_t *insn, PendingInsn *pending_insn, int nb_elem, bool is_out);
    inline void exec_insn_chunk(iss_insn_t *insn, PendingInsn *pending_insn, int vstart,
        int vend, int nb_elem);

    // Access to upper ISS
    Iss &iss;
    // Number of <lane_width> bits lanes in vu.
    int nb_lanes;
    // Number of <lane_width> bits integer units in vu. Integer computational
    // instructions are processed at this rate instead of the lane one.
    int nb_ipus;
    // Width in bits of one lane
    int lane_width;
    // Spatz VFU reduction rule (vu/reduction_exclusive), see
    // VuCompute::reduction_blocks.
    bool reduction_exclusive;

    // Number of pending vector loads and stores in spatz. Use to synchronize with snitch memory
    // accesses
    int nb_pending_vaccess;
    // Number of pending vector stores in spatz. Use to synchronize with snitch memory accesses
    int nb_pending_vstore;

    int vstart;
    int vend;
    vp::Trace trace;
    uint64_t saved_value;
    void insn_handle_reduction();
    // Set by the handler of a computational instruction for the chunk it
    // executes, reset before each chunk: the number of passes through the
    // unit the chunk needs (1 by default, n makes the chunk take n cycles),
    // and the cycles the instruction adds to its latency, seen by its
    // dependent instructions. For an instruction whose cost depends on
    // a mode of the core.
    int insn_passes;
    int insn_extra_latency;

private:
    void insn_commit(PendingInsn *pending_insn);
    template<bool fast>
    static iss_reg_t vector_insn_stub_handler(Iss *iss, iss_insn_t *insn, iss_reg_t pc);

    template<bool fast>
    static iss_reg_t load_store_handler(Iss *iss, iss_insn_t *insn, iss_reg_t pc);
#if defined(CONFIG_GVSOC_ISS_USE_SPATZ)
    static iss_reg_t fence_handler(Iss *iss, iss_insn_t *insn, iss_reg_t pc);
#endif
    // Handler for internal FSM
    static void fsm_handler(vp::Block *__this, vp::ClockEvent *event);
    // Allocate a slot for an instruction being enqueued. This is used to duplicate the cva6
    // pending instruction to commit it early so that cva6 can use the slot for another instruction.
    PendingInsn *pending_insn_alloc(InsnEntry *entry);
    inline int alloc_id();
    inline void free_id(int id);

    // Size of the queue holding pending instructions. Once full, vu can not accept instructions
    // from CVA6 anymore. Spatz can handle 4 instructions at a time.
    static constexpr int queue_size = 4;

    // Event for active state
    vp::Trace event_active;
    // Event for PC of instruction being enqueued
    vp::Trace event_pc;
    // Event for PC of enqueued instructions
    vp::Trace event_queue;
    // Event for label of instruction being enqueued
    vp::Trace event_label;
    // Clock event used for scheduling FSM handler when at least one instruction has to be processed
    vp::ClockEvent fsm_event;
    // Number of instructions currently being processed by vu. This is increased when an
    // instruction is enqueued, and decreased when it ends
    vp::Register<uint8_t> nb_pending_insn;
    // List of instructions currently being processed by vu. This contains both the instructions
    // waiting for the resolution of their dependencies, and the instructions already dispatched
    // to the processing blocks.
    std::vector<PendingInsn> pending_insns;
    // True if the queue is full and vu can not accept any other instruction
    vp::Register<bool> queue_full;

    // List of processing blocks
    std::vector<VuBlock *> blocks;
    // CVA6 register associated to the instruction being executed. This is used by instruction
    // handlers when they are executed. This needs to be buffered because CVA6 might have executed
    // following instructions overriding the register
    uint64_t current_insn_reg;
    uint64_t current_insn_reg_2;
    uint64_t insn_id_table;

    std::queue<PendingInsn *> stalled_insns;
    std::vector<uint64_t> insns_in_deps;
    // Writers AND readers of this instruction's destination registers: both
    // write-after-write and write-after-read block until the dependency
    // retires, through the same gate in Vu::insn_ready. See the note there
    // about the RTL chaining this does not model.
    std::vector<uint64_t> insns_out_deps;
    uint64_t writing_insns[32];
    uint64_t reading_insns[32];
#if defined(CONFIG_GVSOC_ISS_USE_SPATZ)
    // Per-cycle VRF write credit, one bit per instruction: the RTL's
    // wrote_result_q. Set on the cycle a unit writes that instruction's result
    // word, and read by its consumers on the next one.
    uint64_t vrf_writes;
    uint64_t vrf_previous_writes;
    int64_t vrf_cycle;
#endif
    int insn_latency;

#ifdef CONFIG_GVSOC_STATS_ACTIVE
    // Per-label execution-duration statistics for vector instructions, dumped
    // under the "vinsn_duration" group. A vector instruction waits in the Vu
    // queue and in its block before really executing, so duration is measured
    // from the block's real start (exec_start_cycle) to Vu::insn_end.
    bool stats_enabled = false;
    InsnDurationStats insn_durations;
#endif
};

inline int Vu::alloc_id()
{
    int id = __builtin_ctzll(this->insn_id_table);
    this->insn_id_table &= ~(1ULL << id);
    return id;
}

inline void Vu::free_id(int id)
{
    this->insn_id_table |= (1ULL << id);
}

inline void Vu::exec_insn_chunk(iss_insn_t *insn, PendingInsn *pending_insn, int vstart,
    int vend, int nb_elem)
{
    this->vstart = vstart;
    this->vend = vend;

#ifdef VP_TRACE_ACTIVE
    this->dump_regs_to_trace(insn, pending_insn, nb_elem, false);
#endif

    pending_insn->handler(&this->iss, insn, insn->addr);

#ifdef VP_TRACE_ACTIVE
    this->dump_regs_to_trace(insn, pending_insn, nb_elem, true);
#endif
}

inline void Vu::insn_handle_reduction()
{
    this->insn_latency = 3;
}
