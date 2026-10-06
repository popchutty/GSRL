/**
 ******************************************************************************
 * @file           : mid_byte_stream.hpp
 * @brief          : transport-independent byte stream interface
 ******************************************************************************
 */
#pragma once

#include <cstddef>
#include <cstdint>

/**
 * @brief Bidirectional byte-stream boundary used by middleware.
 * @details Implementations own all framing and hardware-specific conversion.
 *          A read timeout returns zero bytes without setting error.
 */
class ByteStream
{
public:
    virtual ~ByteStream() = default;

    virtual bool init() = 0;
    virtual bool open() = 0;
    virtual bool close() = 0;
    virtual size_t write(
        const uint8_t *buffer,
        size_t length,
        bool &error) = 0;
    virtual size_t read(
        uint8_t *buffer,
        size_t length,
        uint32_t timeoutMs,
        bool &error) = 0;
};
