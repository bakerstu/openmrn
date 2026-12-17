/** @copyright
 * Copyright (c) 2025, Stuart Baker
 * All rights reserved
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
 * @file ModemTrainHwInterface.hxx
 *
 * Provides an abstract modem train interface for hardware specific logic
 *
 * @author Stuart Baker
 * @date 22 May 2025
 */

#ifndef _TRACTION_MODEMTRAINHWINTERFACE_HXX_
#define _TRACTION_MODEMTRAINHWINTERFACE_HXX_

#include "dcc/Defs.hxx"
#include "openlcb/MemoryConfig.hxx"
#include "traction_modem/Defs.hxx"

namespace traction_modem
{

/// Virtual interface for hardware access needed for a ModemTrain.
class ModemTrainHwInterface
{
public:
    /// Output state.
    enum class OutputState : uint16_t
    {
        OFF = 0x0000, ///< output is off
        ON  = 0xFFFF, ///< output is on
    };

    /// Memory write errors.
    enum class MemoryWriteError : uint16_t
    {
        /// no error occurred
        SUCCESS           = openlcb::Defs::ErrorCodes::ERROR_CODE_OK,
        /// unsupported address space
        UNSUPPORTED_SPACE = openlcb::MemoryConfigDefs::ERROR_SPACE_NOT_KNOWN,
        /// address out of bounds
        OUT_OF_BOUNDS     = openlcb::MemoryConfigDefs::ERROR_OUT_OF_BOUNDS,
        /// write to a read only address space
        READ_ONLY         = openlcb::MemoryConfigDefs::ERROR_WRITE_TO_RO,
    };

    /// Memory read errors.
    enum class MemoryReadError : uint16_t
    {
        /// no error occurred
        SUCCESS           = openlcb::Defs::ErrorCodes::ERROR_CODE_OK,
        /// unsupported address space
        UNSUPPORTED_SPACE = openlcb::MemoryConfigDefs::ERROR_SPACE_NOT_KNOWN,
        /// address out of bounds
        OUT_OF_BOUNDS     = openlcb::MemoryConfigDefs::ERROR_OUT_OF_BOUNDS,
    };

    /// Called when link transitions to "up" state.
    virtual void on_link_up()
    {
    }

    /// Report the current velocity in response to a query. May also come
    /// unsolicited.
    /// @param target commanded (target) velocity (as understood by the decoder,
    ///        not the modem)
    /// @param current current velocity (as understood by the decoder, not the
    ///        modem)
    virtual void velocity_status(
        Defs::DCCVelocity target, Defs::DCCVelocity current)
    {
    }

    /// Report the status of a function in response to a query. May also come
    /// unsolicited.
    /// @param fn function number
    /// @param value function value (as understood by the decoder, not the
    ///        modem); for binary functions, 0 is off, 1 is on
    virtual void function_status(uint32_t fn, uint16_t value)
    {
    }

    /// Get the current value of a function.
    /// @param address function number
    /// @return current function value
    virtual uint16_t get_fn(uint32_t address)
    {
        return 0;
    }

    /// Get the legacy (DCC) address of the decoder.
    /// @return legacy address
    virtual uint32_t legacy_address()
    {
        return 0;
    }

    /// Get the type of legacy protocol in use.
    /// @return legacy address type
    virtual dcc::TrainAddressType legacy_address_type()
    {
        return dcc::TrainAddressType::DCC_LONG_ADDRESS;
    }

    /// Set an output state.
    /// @param output output number
    /// @param state 0 = off, 0xFFFF = on
    virtual void output_state(uint16_t output, uint16_t state)
    {
    }

    /// Restart an output (synchronize lighting effect).
    /// @param output output number
    virtual void output_restart(uint16_t output)
    {
    }

    /// Report the state of a decoder input, in response to an input state
    /// query.
    /// @param input input number
    /// @param value 0 = off, non-zero = on, or an analog value (0 to 255)
    virtual void input_state(uint8_t input, uint8_t value)
    {
    }

    /// Report an error response from the decoder to an input command sent by
    /// the modem.
    /// @param command command the decoder rejected: Defs::CMD_INPUT_STATE,
    ///        Defs::CMD_INPUT_STATE_QUERY or Defs::CMD_INPUT_CONFIGURE
    /// @param input input number, from the response
    /// @param error error code, see Defs::InputError
    virtual void input_error(uint16_t command, uint8_t input, uint16_t error)
    {
    }

    /// Handle an input state query from the decoder to the modem.
    /// @param input input number
    /// @param value location to store the input value: 0 = off, non-zero =
    ///        on, or an analog value (0 to 255); only valid on success
    /// @return Defs::INPUT_SUCCESS, or the error to report to the decoder
    virtual Defs::InputError input_query(uint8_t input, uint8_t *value)
    {
        return Defs::INPUT_UNSUPPORTED;
    }

    /// Handle an input configure request from the decoder to the modem.
    /// @param input input number
    /// @param config configuration, see Defs::InputConfig
    /// @return Defs::INPUT_SUCCESS, or the error to report to the decoder
    virtual Defs::InputError input_configure(uint8_t input, uint8_t config)
    {
        return Defs::INPUT_UNSUPPORTED;
    }

    /// Handle a memory write request from the decoder to the modem.
    /// @param space address space
    /// @param address address offset within the address space
    /// @param data data to write
    /// @param size size of the data to write, caller sets to size of the data
    ///        actually written
    virtual MemoryWriteError memory_write(
        uint8_t space, uint32_t address, Defs::Payload data, size_t *size)
    {
        *size = 0;
        return MemoryWriteError::UNSUPPORTED_SPACE;
    }

    /// Handle a memory read request from the decoder to the modem.
    /// @param space address space
    /// @param address address offset within the address space
    /// @param data location to copy the data to, requested size reserved
    /// @param size size of the data to read
    virtual MemoryReadError memory_read(
        uint8_t space, uint32_t address, Defs::Payload *data, size_t size)
    {
        return MemoryReadError::UNSUPPORTED_SPACE;
    }
};

/// == operator for the comparing the OutputState enum value to a uint16_t.
/// @param lhs uint16_t value
/// @param rhs OutputState value
/// @return true if equal, else false
inline bool operator==(
    const uint16_t &lhs, const ModemTrainHwInterface::OutputState &rhs)
{
    return lhs == static_cast<uint16_t>(rhs);
}

} // namespace traction_modem

#endif // _TRACTION_MODEMTRAINHWINTERFACE_HXX_