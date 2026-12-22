// SPDX-FileCopyrightText: 2026 ETH Zurich and University of Bologna
// SPDX-License-Identifier: Apache-2.0

// Native GVSoC test target: hold denied request metadata until synchronous retry.
#include <vp/vp.hpp>

#include <algorithm>
#include <cstdio>
#include <deque>
#include <vp/itf/io_v2.hpp>

class StrictTarget : public vp::Component
{
  public:
    StrictTarget(vp::ComponentConf &config)
        : vp::Component(config), in(&StrictTarget::request),
          retry_event(this, &StrictTarget::retry), watchdog(this, &StrictTarget::check),
          responses(this, &StrictTarget::respond), bound_check(this, &StrictTarget::check_bound)
    {
        this->traces.new_trace("trace", &trace, vp::DEBUG);
        this->new_slave_port("input", &in);
        deny_write = this->get_js_config()->get_child_bool("deny_write");
        no_denial = this->get_js_config()->get_child_bool("no_denial");
        channel_specific = this->get_js_config()->get_child_bool("channel_specific");
        repeats = this->get_js_config()->get_child_int("repeats");
        expected_reads = this->get_js_config()->get_child_int("expected_reads");
        expected_writes = this->get_js_config()->get_child_int("expected_writes");
        deny_index = this->get_js_config()->get_child_int("deny_index");
        async_resp = this->get_js_config()->get_child_bool("async_resp");
        reorder = this->get_js_config()->get_child_bool("reorder");
    }
    void reset(bool active) override
    {
        if (!active)
        {
            watchdog.enqueue(300);
            if (expected_reads == 64)
                bound_check.enqueue(50);
        }
    }

  private:
    vp::IoSlave in;
    vp::ClockEvent retry_event, watchdog, responses, bound_check;
    vp::Trace trace;
    bool deny_write = false, channel_specific = false, no_denial = false;
    bool denied_once = false, pending = false, accepting = false;
    uint64_t held_addr = 0;
    bool held_write = false;
    int reads = 0, writes = 0;
    int repeats = 1, expected_reads = 4, expected_writes = 1, deny_index = 0;
    bool retry_offered = false, async_resp = false, reorder = false;
    vp::IoReq *held_request = nullptr;
    struct Completion
    {
        vp::IoReq *req;
        int64_t ready;
    };
    std::deque<Completion> completions;

    static vp::IoReqStatus request(vp::Block *block, vp::IoReq *req)
    {
        auto *self = static_cast<StrictTarget *>(block);
        printf("TARGET cycle=%ld addr=%lx write=%d pending=%d accepting=%d\n",
               self->clock.get_cycles(), req->get_addr(), req->get_is_write(), self->pending,
               self->accepting);
        if (self->pending && req->get_is_write() != self->held_write)
        {
            // The other channel keeps flowing while one holds a denied request
            // (io_v2 IoRetryChannel); it is served below as usual.
        }
        else if (self->pending)
        {
            if (req->get_addr() != self->held_addr)
                self->trace.fatal("Different request presented while denied request owns output\n");
            if (!self->accepting)
                return vp::IO_REQ_DENIED;
            self->retry_offered = true;
            if (req != self->held_request)
                self->trace.fatal("Retry changed the denied request object\n");
            if (--self->repeats > 0)
            {
                self->retry_event.enqueue(3);
                return vp::IO_REQ_DENIED;
            }
            self->pending = false;
        }
        else if (!self->no_denial && !self->denied_once &&
                 req->get_is_write() == self->deny_write &&
                 (self->deny_write ? self->writes : self->reads) == self->deny_index)
        {
            self->denied_once = self->pending = true;
            self->held_addr = req->get_addr();
            self->held_write = req->get_is_write();
            self->held_request = req;
            self->retry_event.enqueue(3);
            return vp::IO_REQ_DENIED;
        }
        if (req->get_is_write())
        {
            for (uint64_t i = 0; i < req->get_size(); ++i)
                if (req->get_data()[i] != (uint8_t)((req->get_addr() + i) & 0xff))
                    self->trace.fatal("Write payload changed while request was held\n");
            ++self->writes;
        }
        else
        {
            ++self->reads;
            for (uint64_t i = 0; i < req->get_size(); ++i)
                req->get_data()[i] = (uint8_t)((req->get_addr() + i) & 0xff);
        }
        req->set_resp_status(vp::IO_RESP_OK);
        req->inc_latency(1);
        if (self->async_resp)
        {
            int64_t delay = self->reorder && req->get_addr() == 0x10000000 ? 15 : 5;
            self->completions.push_back({req, self->clock.get_cycles() + delay});
            if (!self->responses.is_enqueued())
                self->responses.enqueue(1);
            return vp::IO_REQ_GRANTED;
        }
        return vp::IO_REQ_DONE;
    }
    static void retry(vp::Block *block, vp::ClockEvent *)
    {
        auto *self = static_cast<StrictTarget *>(block);
        self->accepting = true;
        self->retry_offered = false;
        self->in.retry(self->channel_specific
                           ? (self->held_write ? vp::IO_RETRY_WRITE : vp::IO_RETRY_READ)
                           : vp::IO_RETRY_ANY);
        self->accepting = false;
        if (!self->retry_offered)
            self->trace.fatal("Denied request not synchronously resent\n");
    }
    static void check(vp::Block *block, vp::ClockEvent *)
    {
        auto *self = static_cast<StrictTarget *>(block);
        if (self->reads != self->expected_reads || self->writes != self->expected_writes)
            self->trace.fatal("No forward progress: reads=%d/%d writes=%d/%d\n", self->reads,
                              self->expected_reads, self->writes, self->expected_writes);
        printf("TARGET_COMPLETE reads=%d writes=%d\n", self->reads, self->writes);
    }
    static void respond(vp::Block *block, vp::ClockEvent *)
    {
        auto *self = static_cast<StrictTarget *>(block);
        for (auto it = self->completions.begin(); it != self->completions.end();)
        {
            if (it->ready > self->clock.get_cycles())
            {
                ++it;
                continue;
            }
            vp::IoReq *req = it->req;
            it = self->completions.erase(it);
            if (self->in.resp(req) != vp::IO_RESP_ACCEPTED)
                self->trace.fatal("Adapter rejected a reserved downstream response\n");
        }
        if (!self->completions.empty())
            self->responses.enqueue(1);
    }
    static void check_bound(vp::Block *block, vp::ClockEvent *)
    {
        auto *self = static_cast<StrictTarget *>(block);
        if (self->reads > 32)
            self->trace.fatal("Read response reservation exceeded: reads=%d\n", self->reads);
        printf("RESERVATION_BOUND reads=%d <= 32\n", self->reads);
    }
};
extern "C" vp::Component *gv_new(vp::ComponentConf &config) { return new StrictTarget(config); }
