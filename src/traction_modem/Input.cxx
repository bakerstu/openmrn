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
 * Logic for reporting, querying and configuring inputs.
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
    rxFlow_->register_handler(this, Defs::RESP_INPUT_STATE_QUERY);
    rxFlow_->register_handler(this, Defs::RESP_INPUT_CONFIGURE);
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
// Input::state()
//
void Input::state(uint8_t input, uint8_t value)
{
    txFlow_->send_packet(Defs::get_input_state_payload(input, value));
}

//
// Input::query()
//
void Input::query(uint8_t input)
{
    txFlow_->send_packet(Defs::get_input_state_query_payload(input));
}

//
// Input::configure()
//
void Input::configure(uint8_t input, uint8_t config)
{
    txFlow_->send_packet(Defs::get_input_configure_payload(input, config));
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
            uint8_t value = 0;
            Defs::InputError err = hwIf_->input_query(isq->input_, &value);
            if (err != Defs::INPUT_SUCCESS)
            {
                value = 0;
            }
            txFlow_->send_packet(Defs::get_input_state_query_resp_payload(
                err, isq->input_, value));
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
            Defs::InputError err =
                hwIf_->input_configure(ic->input_, ic->config_);
            txFlow_->send_packet(
                Defs::get_input_configure_resp_payload(err, ic->input_));
            break;
        }
        case Defs::RESP_INPUT_STATE:
        case Defs::RESP_INPUT_CONFIGURE:
        {
            if (p.size() < Defs::LEN_BASE + Defs::LEN_INPUT_STATE_RESP)
            {
                LOG(WARNING, "[ModemInput] Short response 0x%04x.",
                    b->data()->command());
                break;
            }
            const Defs::InputErrorResponse *ier =
                (const Defs::InputErrorResponse *)p.data();
            uint16_t err = be16toh(ier->error_);
            // The command is the response with the response bit cleared.
            uint16_t command = b->data()->command() & ~Defs::RESPONSE;
            if (err == Defs::INPUT_SUCCESS)
            {
                success(command, ier->input_);
            }
            else
            {
                error(command, ier->input_, err);
            }
            break;
        }
        case Defs::RESP_INPUT_STATE_QUERY:
        {
            if (p.size() < Defs::LEN_BASE + Defs::LEN_INPUT_STATE_QUERY_RESP)
            {
                LOG(WARNING, "[ModemInput] Short input state query response.");
                break;
            }
            const Defs::InputStateQueryResponse *isqr =
                (const Defs::InputStateQueryResponse *)p.data();
            uint16_t err = be16toh(isqr->error_);
            if (err == Defs::INPUT_SUCCESS)
            {
                success(Defs::CMD_INPUT_STATE_QUERY, isqr->input_);
                hwIf_->input_state(isqr->input_, isqr->value_);
            }
            else
            {
                error(Defs::CMD_INPUT_STATE_QUERY, isqr->input_, err);
            }
            break;
        }
    }
}

//
// Input::error()
//
void Input::error(uint16_t command, uint8_t input, uint16_t err)
{
    uint32_t &word = warned_[warned_index(command)][input / 32];
    uint32_t mask = UINT32_C(1) << (input % 32);
    if (word & mask)
    {
        LOG(VERBOSE,
            "[ModemInput] Input %u command 0x%04x error 0x%04x, repeated.",
            input, command, err);
    }
    else
    {
        word |= mask;
        LOG(WARNING, "[ModemInput] Input %u command 0x%04x error 0x%04x.",
            input, command, err);
    }
    hwIf_->input_error(command, input, err);
}

} // namespace traction_modem
