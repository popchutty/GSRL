/**
 ******************************************************************************
 * @file           : mid_byte_stream.hpp
 * @brief          : 与传输方式无关的字节流接口
 ******************************************************************************
 */
#pragma once

#include <cstddef>
#include <cstdint>

/** 中间件双向字节流接口。具体驱动负责分帧及硬件格式转换。读取超时返回零字节，不设置错误标志。 */
class ByteStream
{
public:
    virtual ~ByteStream() = default;

    virtual bool init()  = 0;
    virtual bool open()  = 0;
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
