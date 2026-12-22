// SPDX-FileCopyrightText: 2026 ETH Zurich and University of Bologna
// SPDX-License-Identifier: Apache-2.0

// Issues nb_reqs reads back to back, one per cycle, and re-sends a denied one when retried.
// Prints "PASS" and quits with 0 once every read is answered, or "FAIL" and quits with 1 after
// `timeout` cycles.

#include <cstdio>
#include <memory>
#include <vector>

#include <vp/vp.hpp>
#include <vp/itf/io_v2.hpp>

class ChainMaster : public vp::Component
{
public:
    ChainMaster(vp::ComponentConf &config);
    void reset(bool active) override;

private:
    static void retry_handler(vp::Block *__this, vp::IoRetryChannel channel);
    static vp::IoRespAck resp_handler(vp::Block *__this, vp::IoReq *req);
    static void issue_handler(vp::Block *__this, vp::ClockEvent *event);
    static void timeout_handler(vp::Block *__this, vp::ClockEvent *event);
    void send();
    void answered();

    vp::IoMaster out;
    vp::ClockEvent issue_event;
    vp::ClockEvent timeout_event;
    std::vector<std::unique_ptr<vp::IoReq>> reqs;
    std::vector<uint8_t> data;
    uint64_t base, size;
    int nb_reqs, timeout;
    int sent, done;
    bool denied;
};

ChainMaster::ChainMaster(vp::ComponentConf &config)
    : vp::Component(config),
      out(&ChainMaster::retry_handler, &ChainMaster::resp_handler),
      issue_event(this, &ChainMaster::issue_handler),
      timeout_event(this, &ChainMaster::timeout_handler)
{
    this->new_master_port("output", &this->out);
    this->base = this->get_js_config()->get_uint("base");
    this->size = this->get_js_config()->get_int("size");
    this->nb_reqs = this->get_js_config()->get_int("nb_reqs");
    this->timeout = this->get_js_config()->get_int("timeout");
    this->data.resize(this->size * this->nb_reqs);
    for (int i = 0; i < this->nb_reqs; i++)
    {
        this->reqs.push_back(std::make_unique<vp::IoReq>(this->base + i * this->size,
            &this->data[i * this->size], this->size, false));
    }
}

void ChainMaster::reset(bool active)
{
    if (active)
    {
        this->sent = this->done = 0;
        this->denied = false;
    }
    else
    {
        this->issue_event.enqueue(10);
        this->timeout_event.enqueue(this->timeout);
    }
}

void ChainMaster::send()
{
    vp::IoReq *req = this->reqs[this->sent].get();
    req->prepare();
    req->set_addr(this->base + this->sent * this->size);
    vp::IoReqStatus status = this->out.req(req);
    if (status == vp::IO_REQ_DENIED)
    {
        this->denied = true;
        return;
    }
    this->sent++;
    if (status == vp::IO_REQ_DONE)
    {
        this->answered();
    }
}

void ChainMaster::answered()
{
    if (++this->done == this->nb_reqs)
    {
        printf("[%ld] master PASS: %d reads answered\n", this->clock.get_cycles(), this->done);
        this->time.get_engine()->quit(0);
    }
}

void ChainMaster::issue_handler(vp::Block *__this, vp::ClockEvent *)
{
    ChainMaster *_this = (ChainMaster *)__this;
    _this->send();
    if (!_this->denied && _this->sent < _this->nb_reqs)
    {
        _this->issue_event.enqueue(1);
    }
}

void ChainMaster::retry_handler(vp::Block *__this, vp::IoRetryChannel)
{
    ChainMaster *_this = (ChainMaster *)__this;
    if (!_this->denied) return;
    _this->denied = false;
    _this->send();
    if (!_this->denied && _this->sent < _this->nb_reqs && !_this->issue_event.is_enqueued())
    {
        _this->issue_event.enqueue(1);
    }
}

vp::IoRespAck ChainMaster::resp_handler(vp::Block *__this, vp::IoReq *)
{
    ((ChainMaster *)__this)->answered();
    return vp::IO_RESP_ACCEPTED;
}

void ChainMaster::timeout_handler(vp::Block *__this, vp::ClockEvent *)
{
    ChainMaster *_this = (ChainMaster *)__this;
    printf("[%ld] master FAIL: %d of %d reads answered (%d sent, %s)\n",
        _this->clock.get_cycles(), _this->done, _this->nb_reqs, _this->sent,
        _this->denied ? "one denied, never retried" : "none denied");
    _this->time.get_engine()->quit(1);
}

extern "C" vp::Component *gv_new(vp::ComponentConf &config)
{
    return new ChainMaster(config);
}
