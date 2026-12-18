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
 * Logic for the modem inputs: reporting them to the decoder, and answering
 * the decoder's input state queries and input configure requests.
 *
 * @author Stuart Baker
 * @date 16 December 2026
 */

#ifndef _TRACTION_MODEM_INPUT_HXX_
#define _TRACTION_MODEM_INPUT_HXX_

#include "traction_modem/Message.hxx"

namespace traction_modem
{

// Forward declarations.
class ModemTrainHwInterface;
class TxInterface;
class RxInterface;

/// Object for the modem inputs. Inputs are all on the modem, and their numbers
/// are fixed by the board design. Input state only ever goes from the modem to
/// the decoder, where the logic that consumes it lives:
/// - report_state() sends an Input State command, and an error response is
///   reported through ModemTrainHwInterface::input_state_error().
/// - Input State Query and Input Configure commands from the decoder are
///   answered through ModemTrainHwInterface::input_query() and
///   ModemTrainHwInterface::input_configure().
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

    /// Report the state of a modem input to the decoder.
    /// @param input modem input number
    /// @param value 0 = off, non-zero = on, or an analog value: uint16_t, or
    ///        int16_t cast to uint16_t for a signed analog input
    void report_state(uint16_t input, uint16_t value);

    /// Forget which inputs have logged an error as a warning, so the next
    /// error for each input is a warning again. Called on link up, since the
    /// decoder may have changed.
    void reset_warnings()
    {
        warnedCount_ = 0;
        warnedNext_ = 0;
    }

private:
    /// Most inputs remembered as having logged an error as a warning.
    static constexpr unsigned WARNED_MAX = 8;

    /// Receive handler for input commands and responses.
    /// @param buf incoming message
    /// @param prio message priority
    void send(Buffer<Message> *buf, unsigned prio) override;

    /// Log and report an error response to an input state report. The first
    /// error for an input is logged as a warning, later ones only at VERBOSE,
    /// so a periodic report of an input the decoder does not support does not
    /// flood the log. A success response for that input, or reset_warnings(),
    /// makes the next error a warning again. Up to WARNED_MAX inputs are
    /// remembered; beyond that, the oldest is forgotten.
    /// @param input modem input number
    /// @param err error code, see Defs::InputError
    void error(uint16_t input, uint16_t err);

    /// Handle a success response to an input state report: the next error for
    /// this input is logged as a warning again.
    /// @param input modem input number
    void success(uint16_t input)
    {
        for (unsigned i = 0; i < warnedCount_; ++i)
        {
            if (warned_[i] == input)
            {
                warned_[i] = warned_[--warnedCount_];
                warnedNext_ = 0;
                return;
            }
        }
    }

    TxInterface *txFlow_; ///< reference to the transmit flow
    RxInterface *rxFlow_; ///< reference to the receive flow
    ModemTrainHwInterface *hwIf_; ///< hardware specific interface
    /// inputs that have logged an error as a warning
    uint16_t warned_[WARNED_MAX];
    /// number of valid entries in warned_
    uint8_t warnedCount_{0};
    /// entry of warned_ to replace next once it is full
    uint8_t warnedNext_{0};
};

} // namespace traction_modem

#endif // _TRACTION_MODEM_INPUT_HXX_
