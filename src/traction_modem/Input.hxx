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
 * @file Input.hxx
 *
 * Logic for reporting, querying and configuring inputs.
 *
 * @author Stuart Baker
 * @date 16 December 2026
 */

#ifndef _TRACTION_MODEM_INPUT_HXX_
#define _TRACTION_MODEM_INPUT_HXX_

#include <cstring>

#include "traction_modem/Message.hxx"

namespace traction_modem
{

// Forward declarations.
class ModemTrainHwInterface;
class TxInterface;
class RxInterface;

/// Object for input messages in both directions. Sends input commands to the
/// decoder and handles the responses. Also answers input state query and input
/// configure commands from the decoder, using ModemTrainHwInterface.
///
/// Input State (CMD_INPUT_STATE) only ever goes from the modem to the decoder.
/// The decoder never sends it, so it is not handled here.
class Input : public PacketFlowInterface
{
public:
    /// Constructor.
    /// @param tx_flow reference to the transmit flow
    /// @param rx_flow reference to the receive flow
    /// @param hw_interface hardware specific interface to the modem train
    Input(TxInterface *tx_flow, RxInterface *rx_flow,
        ModemTrainHwInterface *hw_interface);

    /// Destructor.
    ~Input();

    /// Report an input state to the decoder. An error response is reported
    /// through ModemTrainHwInterface::input_error().
    /// @param input input number
    /// @param value 0 = off, non-zero = on, or an analog value (0 to 255)
    void state(uint8_t input, uint8_t value);

    /// Query an input state from the decoder. A successful result is reported
    /// through ModemTrainHwInterface::input_state() and an error response
    /// through ModemTrainHwInterface::input_error(). This is fire-and-forget:
    /// there is no timeout, so if the decoder does not answer, or answers with
    /// a malformed response, neither is called.
    /// @param input input number
    void query(uint8_t input);

    /// Configure an input of the decoder. An error response is reported
    /// through ModemTrainHwInterface::input_error().
    /// @param input input number
    /// @param config configuration, see Defs::InputConfig
    void configure(uint8_t input, uint8_t config);

    /// Forget which errors have been logged as warnings, so the next error for
    /// each input and command is a warning again. Called on link up, since the
    /// decoder may have changed.
    void reset_warnings()
    {
        std::memset(warned_, 0, sizeof(warned_));
    }

private:
    /// Receive handler for input commands and responses.
    /// @param buf incoming message
    /// @param prio message priority
    void send(Buffer<Message> *buf, unsigned prio) override;

    /// Log and report an error response to an input command. The first error
    /// for each input and command is logged as a warning, later ones only at
    /// VERBOSE, so a periodic report of an input the decoder does not support
    /// does not flood the log. A success response for that input and command,
    /// or reset_warnings(), makes the next error a warning again.
    /// @param command command the decoder rejected
    /// @param input input number
    /// @param err error code, see Defs::InputError
    void error(uint16_t command, uint8_t input, uint16_t err);

    /// Handle a success response to an input command: the next error for this
    /// input and command is logged as a warning again.
    /// @param command command the decoder accepted
    /// @param input input number
    void success(uint16_t command, uint8_t input)
    {
        warned_[warned_index(command)][input / 32] &=
            ~(UINT32_C(1) << (input % 32));
    }

    /// Index into warned_ for a command.
    /// @param command CMD_INPUT_STATE, CMD_INPUT_STATE_QUERY or
    ///        CMD_INPUT_CONFIGURE
    /// @return index, 0 to WARNED_COMMANDS - 1
    static unsigned warned_index(uint16_t command)
    {
        return command - Defs::CMD_INPUT_STATE;
    }

    /// Number of commands that warned_ tracks: Input State, Input State Query
    /// and Input Configure.
    static constexpr unsigned WARNED_COMMANDS =
        Defs::CMD_INPUT_CONFIGURE - Defs::CMD_INPUT_STATE + 1;

    TxInterface *txFlow_; ///< reference to the transmit flow
    RxInterface *rxFlow_; ///< reference to the receive flow
    ModemTrainHwInterface *hwIf_; ///< hardware specific interface
    /// one bit per command and input, set once an error for that command and
    /// input has been logged as a warning
    uint32_t warned_[WARNED_COMMANDS][256 / 32] = {};
};

} // namespace traction_modem

#endif // _TRACTION_MODEM_INPUT_HXX_
