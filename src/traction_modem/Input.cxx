/** @copyright
 * Copyright (c) 2026, Stuart Baker
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are  permitted provided that the following conditions are met:
 *
 *  - Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 *  - Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 * @file Input.cxx
 *
 * Logic for the modem inputs: reporting them to the decoder, and answering
 * the decoder's input state queries and input configure requests.
 *
 * @author Stuart Baker
 * @date 16 December 2026
 */

#include "traction_modem/Input.hxx"

#include "traction_modem/ModemTrainHwInterface.hxx"
#include "traction_modem/RxFlow.hxx"
#include "traction_modem/TxFlow.hxx"

namespace traction_modem
{

//
// Input::Input()
//
Input::Input(TxInterface *tx_flow, RxInterface *rx_flow,
    ModemTrainHwInterface *hw_interface)
    : txFlow_(tx_flow)
    , rxFlow_(rx_flow)
    , hwIf_(hw_interface)
{
    rxFlow_->register_handler(this, Defs::RESP_INPUT_STATE);
    rxFlow_->register_handler(this, Defs::CMD_INPUT_STATE_QUERY);
    rxFlow_->register_handler(this, Defs::CMD_INPUT_CONFIGURE);
}

//
// Input::~Input()
//
Input::~Input()
{
    rxFlow_->unregister_handler_all(this);
}

//
// Input::report_state()
//
void Input::report_state(uint16_t input, Defs::InputValue value)
{
    txFlow_->send_packet(Defs::get_input_state_payload(input, value));
}

//
// Input::send()
//
void Input::send(Buffer<Message> *buf, unsigned prio)
{
    auto b = get_buffer_deleter(buf);
    const Defs::Payload &p = b->data()->payload;
    switch (b->data()->command())
    {
        case Defs::CMD_INPUT_STATE_QUERY:
        {
            if (p.size() < Defs::LEN_BASE + Defs::LEN_INPUT_STATE_QUERY)
            {
                LOG(WARNING, "[ModemInput] Short input state query.");
                break;
            }
            const Defs::InputStateQuery *isq =
                (const Defs::InputStateQuery *)p.data();
            uint16_t input = be16toh(isq->input_);
            Defs::InputValue value = {0};
            Defs::InputError err = hwIf_->input_query(input, &value);
            if (err != Defs::INPUT_SUCCESS)
            {
                value.value = 0;
            }
            txFlow_->send_packet(
                Defs::get_input_state_query_resp_payload(err, input, value));
            break;
        }
        case Defs::CMD_INPUT_CONFIGURE:
        {
            if (p.size() < Defs::LEN_BASE + Defs::LEN_INPUT_CONFIGURE)
            {
                LOG(WARNING, "[ModemInput] Short input configure.");
                break;
            }
            const Defs::InputConfigure *ic =
                (const Defs::InputConfigure *)p.data();
            uint16_t input = be16toh(ic->input_);
            Defs::InputError err = hwIf_->input_configure(input, ic->config_);
            txFlow_->send_packet(
                Defs::get_input_configure_resp_payload(err, input));
            break;
        }
        case Defs::RESP_INPUT_STATE:
        {
            if (p.size() < Defs::LEN_BASE + Defs::LEN_INPUT_STATE_RESP)
            {
                LOG(WARNING, "[ModemInput] Short input state response.");
                break;
            }
            const Defs::InputStateResponse *isr =
                (const Defs::InputStateResponse *)p.data();
            uint16_t input = be16toh(isr->input_);
            uint16_t err = be16toh(isr->error_);
            if (err == Defs::INPUT_SUCCESS)
            {
                success(input);
            }
            else
            {
                error(input, err);
            }
            break;
        }
    }
}

//
// Input::error()
//
void Input::error(uint16_t input, uint16_t err)
{
    for (unsigned i = 0; i < warnedCount_; ++i)
    {
        if (warned_[i] == input)
        {
            LOG(VERBOSE,
                "[ModemInput] Input %u state error 0x%04x, repeated.", input,
                err);
            hwIf_->input_state_error(input, err);
            return;
        }
    }
    if (warnedCount_ < WARNED_MAX)
    {
        warned_[warnedCount_++] = input;
    }
    else
    {
        warned_[warnedNext_] = input;
        warnedNext_ = (warnedNext_ + 1) % WARNED_MAX;
    }
    LOG(WARNING, "[ModemInput] Input %u state error 0x%04x.", input, err);
    hwIf_->input_state_error(input, err);
}

} // namespace traction_modem
